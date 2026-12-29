/* SPDX-License-Identifier: MIT */
/*
 * The V200 series' CNN accelerator (/dev/nn, open_nn.ko or nn.ko) running a
 * compiled network, a .dpu file ("XMV1").
 *
 * The file is the accelerator's program as the vendor's compiler left it:
 * per layer a register image (176 bytes, then the int16 biases and, for a
 * sigmoid, its 4096-entry int16 table) and the int8 weights, with every
 * tensor's place in one shared work area ("pool") already decided. Running
 * it takes no compiler: the file goes into MMZ as it is, each layer's
 * input, output and weight addresses are written into its register image,
 * and each run of consecutive accelerator layers (a segment) is one command
 * to the accelerator, which walks the segment's register images itself.
 * The few layers between segments that the accelerator has no operation
 * for (a grouped transposed convolution, a crop) and the input's
 * conversion to int8 run here.
 *
 * Tensors are int8, planar (NCHW), each row padded to 16 bytes; a value is
 * q * 2^-fl.
 *
 * The XM535's accelerator takes "XMV3" files: the same layout with uint8
 * tensors of a zero point and a scale, register images of 336 bytes (then
 * int32 biases, int16 PReLU slopes and a sigmoid's table), and a command of
 * 9 words. Its first layer reads an NV12 picture itself, so there is no
 * input conversion. Worked out from the X6E-WEQ's vendor library and the
 * register images it left in memory for pd_s_d1_xmdpu1_1.dpu.
 */
#include <errno.h>
#include <math.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "xmv200.h"

#define NN_SUBMIT 0x80186300 /* 6 words: XM530V200's nn.ko */
#define NN_SUBMIT9 0x80246300 /* 9 words: the XM535's */
#define NN_QUERY 0xc0046301  /* {wait, handle, done} */
#define NN_DROP 0xc0046302   /* every queued command */

/* lpr-world-v2-rec.dpu (OpenIPC/xmdpu-models v2) has 215 layers in 38
 * segments; a layer is about 300 bytes here */
#define MAX_NODES 256
#define MAX_IN_C 512 /* the input's channels */
#define MAX_SEGS 64
#define MAX_IN 4
#define ABSENT 0x7fff

/* a register image's address fields (byte offsets) */
#define D_IN 16       /* the input */
#define D_WEIGHTS 40  /* the weights */
#define D_OUT 75      /* the output (unaligned) */
#define D_ADD_IN0 120 /* an element-wise add: its two inputs */
#define D_ADD_IN1 136
#define D_ADD_OUT 152 /* and its output */
#define D_IS_ADD 0x80 /* in the image's first byte */
#define D_SIZE 176    /* the image, before its biases */

/* XMV3's: the input, weights and output of a plain layer as above */
#define D3_Y 178       /* the first layer's: the picture's luma */
#define D3_UV 184      /* and chroma */
#define D3_ADD_IN0 232 /* an element-wise add: its two inputs */
#define D3_ADD_IN1 248
#define D3_ADD_OUT 264
#define D3_SIZE 336
#define NO_LAYER 0xffffffffu /* the first layer's input: the picture */
#define TO_CONV 3 /* nn_node.to: the convolution of a fused layer */

/* the vendor's numbering; 200 and up are ours (tools/xmdpu writes them) */
enum {
  OP_INPUT = 0,
  OP_DECONV = 17,
  OP_CONCAT = 19, /* of channels, in place already: see validate() */
  OP_ADD = 26,
  OP_CROP = 30,
  OP_CONV_ADD = 41, /* XMV3: a convolution and an add in one layer */
  OP_CONV_ADD2 = 42,
  OP_UPSAMPLE = 200, /* nearest, by an integer factor: prm factor */
  OP_MAXPOOL = 201,  /* padding never wins: prm k, s, pad */
  OP_SLICE = 202,    /* rows or columns: prm axis (2 H, 3 W), start, step */
  OP_PAD = 203,      /* zeros around: prm top, left; the size says the rest */
  OP_AVGPOOL = 204,  /* no padding, rounded half up: prm kh, kw, sh, sw */
};

struct nn_node {
  char name[64];
  int dpu; /* an accelerator layer, else the CPU's */
  uint32_t op;
  uint32_t to; /* XMV3: how the next layer takes the output */
  int n_in;
  struct {
    uint32_t seg, node;
  } in[MAX_IN];
  uint32_t out_off; /* in the pool */
  uint32_t id; /* the layer's; a model output names it */
  int internal; /* 0: a model output, in its own buffer */
  uint32_t c, h, w;
  int fl;
  int zp; /* XMV3: (q - zp) * scale */
  float scale;
  /* accelerator */
  uint32_t desc_off, desc_len, wt_off, wt_len;
  int has_bias, has_l87, lut;
  uint32_t l86, l87; /* how many biases, PReLU slopes */
  /* CPU */
  uint32_t prm[16];
  int n_prm;
  struct {
    uint32_t off, len, dims[4];
    int fl;
  } bias, wts;
  int output; /* index into nn->out, -1 */
};

struct nn_seg {
  int dpu;
  int first, n; /* nodes */
};

struct xmv200_nn {
  int v3; /* an XMV3 file */
  struct xmv200_buf fw, pool, nv12;
  struct xmv200_buf outbuf[XMV200_NN_OUTPUTS];
  struct xmv200_nn_tensor out[XMV200_NN_OUTPUTS];
  int n_out;
  struct nn_node node[MAX_NODES];
  int n_node;
  struct nn_seg seg[MAX_SEGS];
  int n_seg;
  uint32_t in_c, in_h, in_w, in_off;
  int in_fl;
  float in_scale, in_mean[3];
  /* q = (pix - mean) >> shift (<< -shift); past three channels, one mean */
  int in_shift, in_mean_i[3];
  uint8_t *file; /* the CPU layers' constants, at their offsets in it */
  int cached; /* the work area and outputs: flushed around the CPU */
  int fd;
  uint32_t handle;
};

/* ---- the file ---- */

struct rd {
  const uint8_t *p;
  size_t len, at;
  int bad;
};

static uint32_t r_u32(struct rd *r) {
  uint32_t v;

  if (r->at + 4 > r->len) {
    r->bad = 1;
    return 0;
  }
  memcpy(&v, r->p + r->at, 4);
  r->at += 4;
  return v;
}

static uint8_t r_u8(struct rd *r) {
  if (r->at + 1 > r->len) {
    r->bad = 1;
    return 0;
  }
  return r->p[r->at++];
}

static float r_f32(struct rd *r) {
  uint32_t u = r_u32(r);
  float f;

  memcpy(&f, &u, 4);
  return f;
}

static void r_skip(struct rd *r, size_t n) {
  if (r->at + n > r->len)
    r->bad = 1;
  else
    r->at += n;
}

static void r_name(struct rd *r, char *out, size_t cap) {
  if (r->at + 128 > r->len) {
    r->bad = 1;
    out[0] = 0;
    return;
  }
  size_t n = strnlen((const char *)r->p + r->at, 128);

  if (n >= cap)
    n = cap - 1;
  memcpy(out, r->p + r->at, n);
  out[n] = 0;
  r->at += 128;
}

/* dtype, quantisation: tensors are int8 with a fixed point (dtype 0); a
 * constant may be wider (the int16 biases, dtype 1) */
static int r_quant_any(struct rd *r, int *fl, uint32_t *dtype_out) {
  uint32_t dtype = r_u32(r), qtype = r_u32(r);

  if (qtype == 0) {
    *fl = (int8_t)r_u8(r);
  } else if (qtype == 1) {
    r_u32(r);
    r_f32(r);
    r->bad = 1; /* zero point and scale: no such model met yet */
  } else {
    r->bad = 1;
  }
  if (dtype_out)
    *dtype_out = dtype;
  else if (dtype != 0)
    r->bad = 1;
  return r->bad ? -1 : 0;
}

static int r_quant(struct rd *r, int *fl) { return r_quant_any(r, fl, NULL); }

/* A tensor's, in either format: int8 at a fixed point, or XMV3's uint8 with
 * a zero point and a scale */
static void r_tensor_q(struct rd *r, int v3, int *fl, int *zp, float *scale) {
  uint32_t z;

  *zp = 0;
  *scale = 0;
  if (!v3) {
    if (!r_quant(r, fl))
      *scale = ldexpf(1.0f, -*fl);
    return;
  }
  *fl = 0;
  if (r_u32(r) != 0 || r_u32(r) != 1)
    r->bad = 1;
  z = r_u32(r);
  *scale = r_f32(r);
  if (z > 255 || !isfinite(*scale) || *scale <= 0)
    r->bad = 1;
  else
    *zp = (int)z;
}

/* a tensor's shape: ndim, dims (NCHW) */
static void r_dims(struct rd *r, uint32_t *c, uint32_t *h, uint32_t *w,
                   uint32_t *all) {
  uint32_t nd = r_u32(r), d[4] = {1, 1, 1, 1};

  if (nd < 1 || nd > 4) {
    r->bad = 1;
    return;
  }
  for (uint32_t i = 0; i < nd; i++)
    d[4 - nd + i] = r_u32(r);
  if (all)
    memcpy(all, d, sizeof(d));
  *c = d[1];
  *h = d[2];
  *w = d[3];
}

static uint32_t pitch_of(uint32_t w) { return (w + 15) & ~15u; }

static uint32_t op_params(uint32_t op) {
  switch (op) {
  case 1:
  case 2:
  case 3:
    return 8;
  case 7:
  case 8:
  case 9:
  case 10:
  case 11:
  case 12:
  case 35:
  case 36:
  case 101:
    return 13;
  case 17:
  case 102:
  case 105:
    return 10;
  case 18:
  case 19:
  case 24:
  case 25:
  case 30:
    return 1;
  case 21:
  case 22:
    return 4;
  case 29:
  case 107:
  case 108:
  case 109:
    return 2;
  case OP_UPSAMPLE:
    return 1;
  case OP_MAXPOOL:
  case OP_SLICE:
    return 3;
  case OP_PAD:
    return 2;
  case OP_AVGPOOL:
    return 4;
  default:
    return ~0u; /* variable or unknown */
  }
}

/* a CPU layer's constant: {u32, len, u32, u32, dims, quant, data} */
static void r_const(struct rd *r, uint32_t *off, uint32_t *len,
                    uint32_t *dims, int *fl) {
  uint32_t c, h, w, dtype;

  r_u32(r);
  *len = r_u32(r);
  r_u32(r);
  r_u32(r);
  r_dims(r, &c, &h, &w, dims);
  r_quant_any(r, fl, &dtype);
  if (dtype > 1)
    r->bad = 1;
  *off = (uint32_t)r->at;
  r_skip(r, *len);
}

static int parse(struct xmv200_nn *nn, const uint8_t *p, size_t len) {
  struct rd r = {p, len, 0, 0};
  uint32_t n_in, n_out, out_id[XMV200_NN_OUTPUTS];
  char out_name[XMV200_NN_OUTPUTS][64];
  struct {
    uint32_t a, b, wlen, dlen;
  } hdr[MAX_NODES];

  if (len < 0x118)
    return -1;
  nn->v3 = !memcmp(p, "XMV3", 4);
  if (!nn->v3 && memcmp(p, "XMV1", 4))
    return -1;
  r.at = 0x20;
  n_in = r_u32(&r);
  n_out = r_u32(&r);
  if (n_in != 1 || n_out < 1 || n_out > XMV200_NN_OUTPUTS)
    return -1;
  r.at = 0x100;
  nn->in_scale = r_f32(&r);
  for (int i = 0; i < 3; i++)
    nn->in_mean[i] = r_f32(&r);
  /* XMV3: the accelerator reads the picture itself (1), as NV12 (3); the
   * vendor's library knows other ways, no such file met */
  if (nn->v3 && (r_u32(&r) != 1 || r_u32(&r) != 3))
    return -1;
  /* the input */
  if (r_u32(&r), r_u32(&r) != 0)
    return -1;
  {
    char name[64];
    int zp;
    float scale;

    r_name(&r, name, sizeof(name));
    r_dims(&r, &nn->in_c, &nn->in_h, &nn->in_w, NULL);
    r_tensor_q(&r, nn->v3, &nn->in_fl, &zp, &scale);
    if (nn->v3 && (zp != 0 || scale != 1.0f))
      return -1;
    r_u32(&r);
  }
  /* a picture's one or three planes; any tensor, for a single layer's
   * checks (tools/xmdpu/probe.py) */
  if (nn->in_c < 1 || nn->in_c > MAX_IN_C || nn->in_w > 2048 || !nn->in_h)
    return -1;
  /* the outputs */
  nn->n_out = 0;
  for (uint32_t i = 0; i < n_out; i++) {
    struct xmv200_nn_tensor *t = &nn->out[nn->n_out];

    r_u32(&r);
    if (r_u32(&r) != 1)
      continue;
    r_name(&r, out_name[nn->n_out], sizeof(out_name[0]));
    r_dims(&r, &t->c, &t->h, &t->w, NULL);
    r_tensor_q(&r, nn->v3, &t->fl, &t->zp, &t->scale);
    t->u8 = nn->v3;
    out_id[nn->n_out] = r_u32(&r);
    nn->n_out++;
  }
  /* the segments */
  nn->n_seg = (int)r_u32(&r);
  if (r.bad || nn->n_seg < 1 || nn->n_seg > MAX_SEGS)
    return -1;
  nn->n_node = 0;
  for (int s = 0; s < nn->n_seg; s++) {
    struct nn_seg *g = &nn->seg[s];

    g->dpu = r_u32(&r) == 1;
    g->n = (int)r_u32(&r);
    g->first = nn->n_node;
    /* an accelerator segment's layers are counted in 8 bits of the command
     * that runs it (run_segment) */
    if (g->n < 1 || nn->n_node + g->n > MAX_NODES || (g->dpu && g->n > 255))
      return -1;
    nn->n_node += g->n;
    r_skip(&r, 4 * (size_t)g->n); /* node ids */
    for (int k = 0; k < g->n; k++) {
      hdr[g->first + k].a = r_u32(&r);
      hdr[g->first + k].b = r_u32(&r);
      if (g->dpu) {
        hdr[g->first + k].wlen = r_u32(&r);
        hdr[g->first + k].dlen = r_u32(&r);
      }
    }
  }
  /* the layers */
  for (int s = 0; s < nn->n_seg; s++) {
    for (int k = 0; k < nn->seg[s].n; k++) {
      struct nn_node *n = &nn->node[nn->seg[s].first + k];

      n->output = -1;
      n->dpu = nn->seg[s].dpu;
      r_name(&r, n->name, sizeof(n->name));
      n->op = r_u32(&r);
      r_u32(&r);
      n->n_in = (int)r_u32(&r);
      if (n->n_in > MAX_IN)
        return -1;
      if (n->dpu) {
        uint32_t l86, l87;

        for (int i = 0; i < n->n_in; i++) {
          n->in[i].seg = r_u32(&r);
          n->in[i].node = r_u32(&r);
        }
        r_u32(&r); /* the output's index */
        n->to = r_u32(&r);
        l86 = r_u32(&r);
        l87 = r_u32(&r);
        n->lut = r_u8(&r);
        n->out_off = r_u32(&r);
        n->id = r_u32(&r);
        r_u32(&r); /* the tensor */
        n->internal = r_u32(&r) != 0;
        r_dims(&r, &n->c, &n->h, &n->w, NULL);
        r_tensor_q(&r, nn->v3, &n->fl, &n->zp, &n->scale);
        n->has_bias = l86 != ABSENT;
        n->has_l87 = l87 != ABSENT;
        if (n->has_bias) {
          uint32_t m = r_u32(&r);

          if (m > 64 || (nn->v3 && m != 1))
            return -1;
          n->l86 = m ? r_u32(&r) : 0;
          if (m > 1)
            r_skip(&r, 4 * (size_t)(m - 1));
        }
        if (n->has_l87) {
          uint32_t m = r_u32(&r);

          if (m > 64 || (nn->v3 && m != 1))
            return -1;
          n->l87 = m ? r_u32(&r) : 0;
          if (m > 1)
            r_skip(&r, 4 * (size_t)(m - 1));
        }
        n->wt_len = hdr[nn->seg[s].first + k].wlen;
        n->desc_len = hdr[nn->seg[s].first + k].dlen;
      } else {
        uint32_t n2, f180, f181, f182, f183, np;

        for (int i = 0; i < n->n_in; i++) {
          n->in[i].seg = r_u32(&r);
          n->in[i].node = r_u32(&r);
          r_u32(&r); /* the tensor */
        }
        r_u32(&r);
        n2 = r_u32(&r);
        if (n2 > 1)
          return -1; /* layers with several outputs: none met yet */
        f180 = r_u32(&r);
        f181 = r_u32(&r);
        f182 = r_u32(&r);
        f183 = r_u32(&r);
        np = op_params(n->op);
        if (n->op == OP_INPUT)
          np = 0;
        if (np > 16)
          return -1;
        n->n_prm = (int)np;
        for (uint32_t i = 0; i < np; i++)
          n->prm[i] = r_u32(&r);
        n->out_off = r_u32(&r);
        (void)f180;
        n->id = r_u32(&r);
        r_u32(&r); /* the tensor */
        n->internal = r_u32(&r) != 0;
        r_dims(&r, &n->c, &n->h, &n->w, NULL);
        r_tensor_q(&r, nn->v3, &n->fl, &n->zp, &n->scale);
        if (f182 != ABSENT)
          r_const(&r, &n->bias.off, &n->bias.len, n->bias.dims, &n->bias.fl);
        if (f181 != ABSENT)
          r_const(&r, &n->wts.off, &n->wts.len, n->wts.dims, &n->wts.fl);
        if (f183 != ABSENT) {
          uint32_t o, l, d[4];
          int f;

          r_const(&r, &o, &l, d, &f);
        }
      }
      if (r.bad)
        return -1;
    }
  }
  /* the register images, then the weights, in layer order */
  for (int i = 0; i < nn->n_node; i++)
    if (nn->node[i].dpu) {
      nn->node[i].desc_off = (uint32_t)r.at;
      r_skip(&r, nn->node[i].desc_len);
      if (nn->node[i].desc_len < (nn->v3 ? D3_SIZE : D_SIZE))
        return -1;
    }
  for (int i = 0; i < nn->n_node; i++)
    if (nn->node[i].dpu) {
      nn->node[i].wt_off = (uint32_t)r.at;
      r_skip(&r, nn->node[i].wt_len);
    }
  if (r.bad || r.at != len)
    return -1;
  /* the input layer, and the outputs by tensor */
  for (int i = 0; i < nn->n_node; i++) {
    struct nn_node *n = &nn->node[i];

    if (!n->dpu && n->op == OP_INPUT)
      nn->in_off = n->out_off;
    for (int o = 0; o < nn->n_out; o++)
      if (!n->internal && n->id == out_id[o]) {
        n->output = o;
        memcpy(nn->out[o].name, out_name[o], sizeof(nn->out[o].name));
      }
    for (int k = 0; k < n->n_in; k++) {
      if (nn->v3 && !i && n->in[k].seg == NO_LAYER &&
          n->in[k].node == NO_LAYER)
        continue; /* the picture */
      if (n->in[k].seg >= (uint32_t)nn->n_seg ||
          n->in[k].node >= (uint32_t)nn->seg[n->in[k].seg].n)
        return -1;
    }
  }
  for (int o = 0; o < nn->n_out; o++)
    if (!nn->out[o].name[0])
      return -1;
  return 0;
}

/* the layer an input comes from, NULL for the picture (XMV3's first layer) */
static struct nn_node *src_of(struct xmv200_nn *nn, const struct nn_node *n,
                              int k) {
  if (n->in[k].seg == NO_LAYER)
    return NULL;
  return &nn->node[nn->seg[n->in[k].seg].first + (int)n->in[k].node];
}

static int shape_ok(const struct nn_node *n) {
  return n->c >= 1 && n->c <= 4096 && n->h >= 1 && n->h <= 4096 &&
         n->w >= 1 && n->w <= 4096 && n->fl >= -15 && n->fl <= 15;
}

static uint64_t bytes_of(uint32_t c, uint32_t h, uint32_t w) {
  return (uint64_t)c * h * pitch_of(w);
}

/* What follows a layer's register image, in 16-byte blocks: its biases, then
 * its PReLU slopes or its table */
static uint32_t v3_bias(const struct nn_node *n) {
  return n->has_bias ? (4 * n->l86 + 15) / 16 : 0;
}

static uint32_t v3_more(const struct nn_node *n) {
  if (n->lut)
    return 0x2000 / 16;
  return n->has_l87 ? (2 * n->l87 + 15) / 16 : 0;
}

/* An XMV3 accelerator layer: its inputs the ones patch3() has a place for,
 * and its image as long as the command will say it is */
static int validate3(struct xmv200_nn *nn, const struct nn_node *n,
                     const uint8_t *d) {
  const int add = !!(d[0] & D_IS_ADD);

  /* the command counts its first layer's bias blocks in 8 bits */
  if (n->l86 > 4096 || n->l87 > 4096 || v3_bias(n) > 255 ||
      n->desc_len != D3_SIZE + 16 * (v3_bias(n) + v3_more(n)))
    return -1;
  if (!add)
    return n->n_in == 1 && n->op != OP_ADD && n->op != OP_CONV_ADD &&
                   n->op != OP_CONV_ADD2
               ? 0
               : -1;
  if (n->n_in != 2 || !src_of(nn, n, 0) || !src_of(nn, n, 1))
    return -1;
  if (n->op == OP_ADD)
    return 0;
  if (n->op != OP_CONV_ADD && n->op != OP_CONV_ADD2)
    return -1;
  /* one is convolved, the other added */
  return (src_of(nn, n, 0)->to == TO_CONV) != (src_of(nn, n, 1)->to == TO_CONV)
             ? 0
             : -1;
}

/* What the file says is taken only where this library can run it as said:
 * every tensor inside the work area (or matching its output buffer), every
 * layer with the inputs its operation reads, the CPU layers' parameters
 * the ones implemented, and the input's scale a power of two with a whole
 * mean, which the integer conversion is exact for. */
static int validate(struct xmv200_nn *nn, const uint8_t *file, uint32_t pool) {
  int e;

  if (nn->v3) {
    /* the picture as it is: whole 16-byte rows, whole chroma pairs */
    if (nn->in_scale != 1.0f || nn->in_mean[0] != 0 || nn->in_mean[1] != 0 ||
        nn->in_mean[2] != 0 || nn->in_c != 3 || !nn->in_w ||
        (nn->in_w & 15) || (nn->in_h & 1) || nn->in_h > 2048 ||
        !nn->node[0].dpu || nn->node[0].n_in != 1 || src_of(nn, nn->node, 0))
      return -1;
    goto layers;
  }
  if (!isfinite(nn->in_scale) || nn->in_scale <= 0 ||
      frexpf(nn->in_scale, &e) != 0.5f || e - 1 < -8 || e - 1 > 8)
    return -1;
  nn->in_shift = (e - 1) - nn->in_fl;
  if (nn->in_shift < -7 || nn->in_shift > 7)
    return -1;
  if (nn->in_c > 3 &&
      (nn->in_mean[1] != nn->in_mean[0] || nn->in_mean[2] != nn->in_mean[0]))
    return -1;
  for (uint32_t c = 0; c < nn->in_c && c < 3; c++) {
    const float m = nn->in_mean[c];

    if (!isfinite(m) || m != floorf(m) || m < 0 || m > 255)
      return -1;
    nn->in_mean_i[c] = (int)m;
  }
layers:
  for (int i = 0; i < nn->n_node; i++) {
    struct nn_node *n = &nn->node[i];

    if (!shape_ok(n))
      return -1;
    if (n->output >= 0) {
      const struct xmv200_nn_tensor *t = &nn->out[n->output];

      if (t->c != n->c || t->h != n->h || t->w != n->w || t->fl != n->fl ||
          t->zp != n->zp || t->scale != n->scale)
        return -1;
    } else if (!n->internal ||
               n->out_off + bytes_of(n->c, n->h, n->w) > pool) {
      return -1;
    }
    for (int k = 0; k < n->n_in; k++)
      if (src_of(nn, n, k) && !shape_ok(src_of(nn, n, k)))
        return -1;
    if (nn->v3 && n->dpu) {
      if (validate3(nn, n, file + n->desc_off))
        return -1;
      continue;
    }
    /* the CPU's other operations are for int8 at a fixed point */
    if (nn->v3 && n->op != OP_CONCAT)
      return -1;
    if (n->dpu) {
      if (n->n_in != (file[n->desc_off] & D_IS_ADD ? 2 : 1))
        return -1;
      continue;
    }
    switch (n->op) {
    case OP_INPUT:
      if (n->n_in || n->c != nn->in_c || n->h != nn->in_h ||
          n->w != nn->in_w || n->fl != nn->in_fl)
        return -1;
      break;
    case OP_DECONV: {
      const struct nn_node *s;
      int sh;

      if (n->n_in != 1)
        return -1;
      s = src_of(nn, n, 0);
      sh = s->fl + n->wts.fl - n->fl;
      if (n->n_prm < 6 || n->prm[0] != 4 || n->prm[1] != 4 ||
          n->prm[2] != 2 || n->prm[3] != 2 || n->prm[4] != 1 ||
          n->prm[5] != 1 || n->c != s->c || sh < 1 || sh > 15 ||
          n->wts.len < 16 * n->c || n->bias.len < 2 * n->c ||
          n->h > 2 * s->h || n->w > 2 * s->w)
        return -1;
      break;
    }
    case OP_CONCAT: {
      /* the compiler laid the inputs out one after another where the
       * output is, at its quantisation: nothing to do when it runs */
      uint32_t at = n->out_off, c = 0;

      if (n->n_in < 1 || n->output >= 0)
        return -1;
      for (int k = 0; k < n->n_in; k++) {
        const struct nn_node *s = src_of(nn, n, k);

        if (!s || s->output >= 0 || s->h != n->h || s->w != n->w ||
            s->fl != n->fl || s->zp != n->zp || s->scale != n->scale ||
            s->out_off != at)
          return -1;
        at += (uint32_t)bytes_of(s->c, s->h, s->w);
        c += s->c;
      }
      if (c != n->c)
        return -1;
      break;
    }
    case OP_CROP: {
      const struct nn_node *s;

      if (n->n_in < 1)
        return -1;
      s = src_of(nn, n, 0);
      /* bytes copied as they are: the same fixed point both sides */
      if (n->c != s->c || n->h > s->h || n->w > s->w || n->fl != s->fl)
        return -1;
      break;
    }
    case OP_UPSAMPLE: {
      const struct nn_node *s;
      const uint32_t f = n->prm[0];

      if (n->n_in != 1 || n->n_prm < 1)
        return -1;
      s = src_of(nn, n, 0);
      if (f < 1 || f > 8 || n->c != s->c || n->h != s->h * f ||
          n->w != s->w * f || n->fl != s->fl)
        return -1;
      break;
    }
    case OP_MAXPOOL: {
      const struct nn_node *s;
      const uint32_t k = n->prm[0], st = n->prm[1], pd = n->prm[2];

      if (n->n_in != 1 || n->n_prm < 3)
        return -1;
      s = src_of(nn, n, 0);
      if (k < 1 || k > 15 || st < 1 || st > 15 || pd >= k ||
          n->c != s->c || n->fl != s->fl ||
          s->h + 2 * pd < k || s->w + 2 * pd < k ||
          n->h != (s->h + 2 * pd - k) / st + 1 ||
          n->w != (s->w + 2 * pd - k) / st + 1)
        return -1;
      break;
    }
    case OP_SLICE: {
      const struct nn_node *s;
      const uint32_t ax = n->prm[0], at = n->prm[1], st = n->prm[2];

      if (n->n_in != 1 || n->n_prm < 3)
        return -1;
      s = src_of(nn, n, 0);
      if (n->c != s->c || n->fl != s->fl || st < 1 || st > 64 ||
          (ax != 2 && ax != 3) ||
          (ax == 2 && (n->w != s->w ||
                       (uint64_t)at + (uint64_t)st * (n->h - 1) >= s->h)) ||
          (ax == 3 && (n->h != s->h ||
                       (uint64_t)at + (uint64_t)st * (n->w - 1) >= s->w)))
        return -1;
      break;
    }
    case OP_PAD: {
      const struct nn_node *s;
      const uint32_t t = n->prm[0], l = n->prm[1];

      if (n->n_in != 1 || n->n_prm < 2)
        return -1;
      s = src_of(nn, n, 0);
      if (n->c != s->c || n->fl != s->fl || t > 64 || l > 64 ||
          n->h < s->h + t || n->w < s->w + l)
        return -1;
      break;
    }
    case OP_AVGPOOL: {
      const struct nn_node *s;
      const uint32_t kh = n->prm[0], kw = n->prm[1], sh = n->prm[2],
                     sw = n->prm[3];

      if (n->n_in != 1 || n->n_prm < 4)
        return -1;
      s = src_of(nn, n, 0);
      if (kh < 1 || kh > 16 || kw < 1 || kw > 16 || sh < 1 || sh > 16 ||
          sw < 1 || sw > 16 || n->c != s->c || n->fl != s->fl ||
          s->h < kh || s->w < kw || n->h != (s->h - kh) / sh + 1 ||
          n->w != (s->w - kw) / sw + 1)
        return -1;
      break;
    }
    default:
      return -1; /* no such CPU operation here */
    }
  }
  return 0;
}

/* where a layer's output is, physical */
static uint32_t out_phys(struct xmv200_nn *nn, const struct nn_node *n) {
  if (n->output >= 0)
    return nn->outbuf[n->output].phys;
  return nn->pool.phys + n->out_off;
}

/* and mapped */
static int8_t *out_virt(struct xmv200_nn *nn, const struct nn_node *n) {
  if (n->output >= 0)
    return (int8_t *)nn->outbuf[n->output].virt;
  return (int8_t *)nn->pool.virt + n->out_off;
}

static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }

/* into MMZ, which takes aligned words or bytes only */
static void copy_out(uint8_t *dst, const uint8_t *src, size_t n) {
  size_t i = 0;

  for (; i < n && ((uintptr_t)(dst + i) & 3); i++)
    dst[i] = src[i];
  for (; i + 4 <= n; i += 4) {
    uint32_t v;

    memcpy(&v, src + i, 4);
    *(volatile uint32_t *)(void *)(dst + i) = v;
  }
  for (; i < n; i++)
    dst[i] = src[i];
}

static void patch3(struct xmv200_nn *nn, struct nn_node *n, uint8_t *d) {
  if (!src_of(nn, n, 0)) {
    put32(d + D3_Y, nn->nv12.phys);
    put32(d + D3_UV, nn->nv12.phys + nn->in_w * nn->in_h);
    put32(d + D_OUT, out_phys(nn, n));
  } else if (!(d[0] & D_IS_ADD)) {
    put32(d + D_IN, out_phys(nn, src_of(nn, n, 0)));
    put32(d + D_OUT, out_phys(nn, n));
  } else if (n->op == OP_ADD) {
    put32(d + D3_ADD_IN0, out_phys(nn, src_of(nn, n, 0)));
    put32(d + D3_ADD_IN1, out_phys(nn, src_of(nn, n, 1)));
    put32(d + D3_ADD_OUT, out_phys(nn, n));
  } else {
    /* one input convolved, and the other added to that */
    const int conv = src_of(nn, n, 1)->to == TO_CONV;

    put32(d + D_IN, out_phys(nn, src_of(nn, n, conv)));
    put32(d + D3_ADD_IN0, out_phys(nn, src_of(nn, n, !conv)));
    put32(d + D3_ADD_IN1, out_phys(nn, src_of(nn, n, !conv)));
    put32(d + D_OUT, out_phys(nn, n));
    put32(d + D3_ADD_OUT, out_phys(nn, n));
  }
  put32(d + D_WEIGHTS, nn->fw.phys + n->wt_off);
}

/* the addresses into each accelerator layer's register image, in the
 * file's copy (before the first pass the buffers are not there: phys 0) */
static void patch(struct xmv200_nn *nn, uint8_t *file) {
  for (int i = 0; i < nn->n_node; i++) {
    struct nn_node *n = &nn->node[i];
    uint8_t *d = file + n->desc_off;

    if (!n->dpu)
      continue;
    if (nn->v3) {
      patch3(nn, n, d);
      continue;
    }
    if (d[0] & D_IS_ADD) {
      put32(d + D_ADD_IN0, out_phys(nn, src_of(nn, n, 0)));
      put32(d + D_ADD_IN1, out_phys(nn, src_of(nn, n, 1)));
      put32(d + D_ADD_OUT, out_phys(nn, n));
    } else {
      put32(d + D_IN, out_phys(nn, src_of(nn, n, 0)));
      put32(d + D_OUT, out_phys(nn, n));
    }
    put32(d + D_WEIGHTS, nn->fw.phys + n->wt_off);
  }
}

static uint8_t *keep_consts(struct xmv200_nn *nn, const uint8_t *file);

/* Whether this chip's accelerator is the one the file is for. The driver
 * answers a command of the other length with success and runs nothing. */
static int chip_ok(const struct xmv200_nn *nn) {
  const char *chip = xmv200_chip_name();

  if (!chip)
    return 0;
  return nn->v3 ? !strncmp(chip, "xm535", 5) : !strcmp(chip, "xm530v200");
}

int xmv200_nn_open(struct xmv200_nn **out, const char *path) {
  struct xmv200_nn *nn = calloc(1, sizeof(*nn));
  uint8_t *file = NULL;
  struct stat st;
  int fd = -1;
  uint32_t pool;
  char name[32];

  *out = NULL;
  if (!nn)
    return -1;
  nn->fd = -1;
  fd = open(path, O_RDONLY);
  if (fd < 0 || fstat(fd, &st) || st.st_size < 0x110 ||
      st.st_size > 16 << 20 || !(file = malloc((size_t)st.st_size)))
    goto fail;
  for (size_t got = 0; got < (size_t)st.st_size;) {
    ssize_t n = read(fd, file + got, (size_t)st.st_size - got);

    if (n <= 0)
      goto fail;
    got += (size_t)n;
  }
  close(fd);
  fd = -1;
  /* parsed here: the MMZ mapping is uncached, which takes no unaligned
   * access, and the file's fields are not aligned */
  if (parse(nn, file, (size_t)st.st_size))
    goto fail;
  if (!chip_ok(nn)) {
    fprintf(stderr, "nn: %s is a model for %s, not for this chip\n", path,
            nn->v3 ? "the XM535" : "the XM530V200");
    goto fail;
  }
  memcpy(&pool, file + 4, 4);
  if (!pool || pool > 64 << 20 || validate(nn, file, pool))
    goto fail;
  /* The register images are written once, here: uncached. The work area
   * and the outputs, which the CPU reads and writes every run, are cached
   * where mmz.ko can flush them (open_mmz), else uncached too. */
  if (xmv200_mmz_alloc(&nn->fw, "nn_fw", (uint32_t)st.st_size, 0))
    goto fail;
  for (nn->cached = 1; nn->cached >= 0; nn->cached--) {
    int ok = !xmv200_mmz_alloc(&nn->pool, "nn_pool", pool, nn->cached);

    for (int o = 0; ok && o < nn->n_out; o++) {
      struct xmv200_nn_tensor *t = &nn->out[o];

      t->pitch = pitch_of(t->w);
      snprintf(name, sizeof(name), "nn_out%d", o);
      ok = !xmv200_mmz_alloc(&nn->outbuf[o], name, t->c * t->h * t->pitch,
                             nn->cached);
      t->data = (const int8_t *)nn->outbuf[o].virt;
    }
    ok = ok && (!nn->v3 ||
                !xmv200_mmz_alloc(&nn->nv12, "nn_in",
                                  nn->in_w * nn->in_h * 3 / 2, nn->cached));
    if (ok && (!nn->cached || !xmv200_mmz_flush(&nn->pool, 0, pool)))
      break;
    for (int o = 0; o < XMV200_NN_OUTPUTS; o++)
      if (nn->outbuf[o].phys)
        xmv200_mmz_free(&nn->outbuf[o]);
    if (nn->pool.phys)
      xmv200_mmz_free(&nn->pool);
    if (nn->nv12.phys)
      xmv200_mmz_free(&nn->nv12);
  }
  if (nn->cached < 0)
    goto fail;
  /* the addresses are known now */
  patch(nn, file);
  copy_out(nn->fw.virt, file, (size_t)st.st_size);
  if (!(nn->file = keep_consts(nn, file)))
    goto fail;
  free(file);
  file = NULL;
  nn->fd = open("/dev/nn", O_RDWR);
  if (nn->fd < 0)
    goto fail;
  *out = nn;
  return 0;
fail:
  if (fd >= 0)
    close(fd);
  free(file);
  xmv200_nn_close(nn);
  return -1;
}

/* The CPU layers' constants out of the file, into one small buffer, their
 * offsets moved to it: the file is the accelerator's program as well, most
 * of it weights already in MMZ, and on a 48 MB board the three megabytes a
 * YOLOv8n's take are not kept twice. */
static uint8_t *keep_consts(struct xmv200_nn *nn, const uint8_t *file) {
  size_t size = 1, at = 0;
  uint8_t *keep;

  for (int i = 0; i < nn->n_node; i++)
    if (!nn->node[i].dpu)
      size += nn->node[i].bias.len + nn->node[i].wts.len;
  if (!(keep = malloc(size)))
    return NULL;
  for (int i = 0; i < nn->n_node; i++) {
    struct nn_node *n = &nn->node[i];

    if (n->dpu)
      continue;
    memcpy(keep + at, file + n->bias.off, n->bias.len);
    n->bias.off = (uint32_t)at;
    at += n->bias.len;
    memcpy(keep + at, file + n->wts.off, n->wts.len);
    n->wts.off = (uint32_t)at;
    at += n->wts.len;
  }
  return keep;
}

void xmv200_nn_close(struct xmv200_nn *nn) {
  if (!nn)
    return;
  if (nn->fd >= 0)
    close(nn->fd);
  for (int o = 0; o < XMV200_NN_OUTPUTS; o++)
    if (nn->outbuf[o].phys)
      xmv200_mmz_free(&nn->outbuf[o]);
  if (nn->pool.phys)
    xmv200_mmz_free(&nn->pool);
  if (nn->nv12.phys)
    xmv200_mmz_free(&nn->nv12);
  if (nn->fw.phys)
    xmv200_mmz_free(&nn->fw);
  free(nn->file);
  free(nn);
}

void xmv200_nn_input_shape(const struct xmv200_nn *nn, uint32_t *c,
                           uint32_t *h, uint32_t *w) {
  *c = nn->in_c;
  *h = nn->in_h;
  *w = nn->in_w;
}

uint8_t *xmv200_nn_input_nv12(struct xmv200_nn *nn) {
  return nn->v3 ? nn->nv12.virt : NULL;
}

int xmv200_nn_outputs(const struct xmv200_nn *nn) { return nn->n_out; }

const struct xmv200_nn_tensor *xmv200_nn_output(const struct xmv200_nn *nn,
                                                int i) {
  return i >= 0 && i < nn->n_out ? &nn->out[i] : NULL;
}

/* ---- the CPU's layers ---- */

static int8_t sat8(int32_t v) {
  return (int8_t)(v > 127 ? 127 : v < -128 ? -128 : v);
}

/* A cached tensor's lines written back and dropped: after the CPU writes
 * it, so the accelerator reads what was written, and before the CPU reads
 * what the accelerator wrote. The CPU's writes are always written back at
 * once, so no line is dirty when the accelerator writes: dropping one never
 * loses its data. */
static void sync_range(struct xmv200_nn *nn, const struct xmv200_buf *b,
                       uint32_t off, uint32_t len) {
  if (nn->cached)
    xmv200_mmz_flush(b, off, len);
}

static void sync_tensor(struct xmv200_nn *nn, const struct nn_node *n) {
  const uint32_t len = n->c * n->h * pitch_of(n->w);

  if (n->output >= 0)
    sync_range(nn, &nn->outbuf[n->output], 0, len);
  else
    sync_range(nn, &nn->pool, n->out_off, len);
}

/* u8 pixels to the input tensor: (pix - mean) * scale, at the input's fixed
 * point, rounded */
static void put_input(struct xmv200_nn *nn, const uint8_t *const *planes,
                      uint32_t stride) {
  const uint32_t pitch = pitch_of(nn->in_w);
  const int shift = nn->in_shift; /* right; validate() bounds it */

  for (uint32_t c = 0; c < nn->in_c; c++) {
    int8_t *dst = (int8_t *)nn->pool.virt + nn->in_off + c * nn->in_h * pitch;
    const int mean = nn->in_mean_i[c < 3 ? c : 0];
    int8_t row[2048];

    for (uint32_t y = 0; y < nn->in_h; y++) {
      const uint8_t *src = planes[c] + y * stride;
      uint32_t x;

      if (shift == 1 && mean == 0) { /* the vendor's: pixels halved */
        for (x = 0; x < nn->in_w; x++) {
          const int v = (src[x] + 1) >> 1;

          row[x] = (int8_t)(v > 127 ? 127 : v);
        }
      }
      for (x = (shift == 1 && mean == 0) ? nn->in_w : 0; x < nn->in_w;
           x++) {
        int v = src[x] - mean;

        if (shift > 0)
          v = (v + (1 << (shift - 1))) >> shift;
        else if (shift < 0)
          v <<= -shift;
        row[x] = sat8(v);
      }
      for (; x < pitch; x++)
        row[x] = 0;
      /* the pool is uncached: whole rows at once */
      memcpy(dst + y * pitch, row, pitch);
    }
  }
  sync_range(nn, &nn->pool, nn->in_off, nn->in_c * nn->in_h * pitch);
}

static int cpu_layer(struct xmv200_nn *nn, struct nn_node *n);

/* ---- running ---- */

static int wait_for(struct xmv200_nn *nn, uint32_t handle);

/* The XM535's command. Words 6 and 7 are registers 0x24 and 0x28, which the
 * vendor's library leaves as the stack has them, and zero in its own test. */
static int run_segment3(struct xmv200_nn *nn, struct nn_seg *g) {
  const struct nn_node *f = &nn->node[g->first];
  uint32_t cmd[9] = {0};

  cmd[0] = 0x101034;
  cmd[1] = 5;
  cmd[2] = f->desc_len / 16 << 8;
  cmd[3] = (uint32_t)g->n;
  cmd[4] = v3_more(f) << 8 | v3_bias(f);
  cmd[5] = nn->fw.phys + f->desc_off;
  cmd[8] = ++nn->handle;
  if (ioctl(nn->fd, NN_SUBMIT9, cmd) < 0)
    return -1;
  return wait_for(nn, cmd[8]);
}

static int run_segment(struct xmv200_nn *nn, struct nn_seg *g) {
  struct nn_node *f = &nn->node[g->first];
  uint32_t cmd[6];
  uint32_t r4 = f->has_bias ? 2 * f->c : 0, r2 = f->has_l87 ? f->l87 : 0;
  uint32_t r7 = f->lut ? 0x2000 : 0;

  cmd[0] = 0x1034;
  cmd[1] = 5;
  cmd[2] = (uint32_t)g->n | (f->desc_len / 16) << 8;
  if (f->has_l87 && !f->lut)
    cmd[3] = ((r2 + 15) / 16) << 8 | (r4 + 15) / 16;
  else if (f->lut)
    cmd[3] = ((r7 + 15) / 16) << 8 | (r4 + 15) / 16;
  else
    cmd[3] = (r4 + 15) / 16;
  cmd[4] = nn->fw.phys + f->desc_off;
  cmd[5] = ++nn->handle;
  if (ioctl(nn->fd, NN_SUBMIT, cmd) < 0)
    return -1;
  return wait_for(nn, cmd[5]);
}

static int wait_for(struct xmv200_nn *nn, uint32_t handle) {
  uint32_t q[3];

  /* A wait the driver reports done is checked without waiting: the
   * XM530V200's driver also says done when a signal ends the wait early,
   * with the command still running. A timeout is not done: the driver
   * resets the accelerator but keeps the command, which later ones would
   * wait behind for ever, and its buffers are about to be freed. */
  for (int tries = 0; tries < 8; tries++) {
    q[0] = 1;
    q[1] = handle;
    q[2] = 0;
    if (ioctl(nn->fd, NN_QUERY, q) < 0)
      return -1;
    if (q[2] != 1) {
      ioctl(nn->fd, NN_DROP, 0);
      return -1;
    }
    q[0] = 0;
    q[2] = 0;
    if (ioctl(nn->fd, NN_QUERY, q) < 0)
      return -1;
    if (q[2] == 1)
      return 0;
  }
  return -1;
}

int xmv200_nn_run_until(struct xmv200_nn *nn, const uint8_t *const *planes,
                        uint32_t stride, int last_seg) {
  if (nn->v3) /* the caller has filled xmv200_nn_input_nv12() */
    sync_range(nn, &nn->nv12, 0, nn->nv12.size);
  else
    put_input(nn, planes, stride);
  for (int s = 0; s < nn->n_seg && s <= last_seg; s++) {
    struct nn_seg *g = &nn->seg[s];

    if (g->dpu) {
      if (nn->v3 ? run_segment3(nn, g) : run_segment(nn, g))
        return -1;
    } else {
      for (int k = 0; k < g->n; k++)
        if (cpu_layer(nn, &nn->node[g->first + k]))
          return -1;
    }
  }
  /* what the accelerator wrote last, for the caller */
  for (int o = 0; o < nn->n_out; o++)
    sync_range(nn, &nn->outbuf[o], 0, nn->outbuf[o].size);
  return 0;
}

int xmv200_nn_run(struct xmv200_nn *nn, const uint8_t *const *planes,
                  uint32_t stride) {
  return xmv200_nn_run_until(nn, planes, stride, MAX_SEGS);
}

const int8_t *xmv200_nn_pool(struct xmv200_nn *nn, uint32_t *size) {
  sync_range(nn, &nn->pool, 0, nn->pool.size);
  *size = nn->pool.size;
  return (const int8_t *)nn->pool.virt;
}

/* ---- the CPU's layers, continued ---- */

/* a tensor out of MMZ (uncached: one pass of aligned words) */
static void copy_in(void *dst, const int8_t *src, size_t n) {
  uint8_t *d = dst;
  size_t i = 0;

  for (; i < n && ((uintptr_t)(src + i) & 3); i++)
    d[i] = (uint8_t)src[i];
  for (; i + 4 <= n; i += 4) {
    uint32_t v = *(const volatile uint32_t *)(const void *)(src + i);

    memcpy(d + i, &v, 4);
  }
  for (; i < n; i++)
    d[i] = (uint8_t)src[i];
}

static int16_t sat16(int32_t v) {
  return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

/* A transposed convolution, one 4x4 kernel per channel, stride 2, a pixel
 * of padding: each input pixel adds its 4x4 product into the doubled
 * output, in 16 bits as the vendor's does (wrapping), then the bias and
 * the rounding, the shift to the output's fixed point, and saturation. The
 * weights are 16 bytes a channel, row by row (the file has more after
 * them, which nothing reads). */
static int deconv(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const uint32_t ip = pitch_of(s->w), op = pitch_of(n->w);
  const uint32_t aw = 2 * s->w + 2, ah = 2 * s->h + 2;
  const int sh = s->fl + n->wts.fl - n->fl;
  const uint8_t *file = nn->file;
  int8_t *in, *out;
  int16_t *acc;

  if (n->prm[0] != 4 || n->prm[1] != 4 || n->prm[2] != 2 || n->prm[3] != 2 ||
      n->prm[4] != 1 || n->prm[5] != 1 || n->c != s->c || sh < 1 ||
      sh > 15 || n->wts.len < 16 * n->c || n->bias.len < 2 * n->c ||
      n->h > 2 * s->h || n->w > 2 * s->w)
    return -1;
  in = malloc(s->c * s->h * ip);
  out = malloc(n->c * n->h * op);
  acc = malloc(sizeof(*acc) * aw * ah);
  if (!in || !out || !acc) {
    free(in);
    free(out);
    free(acc);
    return -1;
  }
  sync_tensor(nn, s);
  copy_in(in, out_virt(nn, s), s->c * s->h * ip);
  memset(out, 0, n->c * n->h * op);
  for (uint32_t c = 0; c < n->c; c++) {
    const int8_t *k = (const int8_t *)file + n->wts.off + 16 * c;
    const int8_t *src = in + c * s->h * ip;
    int8_t *dst = out + c * n->h * op;
    int16_t b;

    memcpy(&b, file + n->bias.off + 2 * c, 2);
    b = (int16_t)(b + (1 << (sh - 1)));
    memset(acc, 0, sizeof(*acc) * aw * ah);
    for (uint32_t y = 0; y < s->h; y++)
      for (uint32_t x = 0; x < s->w; x++) {
        const int v = src[y * ip + x];
        int16_t *a = acc + 2 * y * aw + 2 * x;

        for (int i = 0; i < 4; i++)
          for (int j = 0; j < 4; j++)
            a[i * aw + j] = (int16_t)(a[i * aw + j] + v * k[4 * i + j]);
      }
    for (uint32_t y = 0; y < n->h; y++)
      for (uint32_t x = 0; x < n->w; x++)
        dst[y * op + x] =
            sat8(sat16((int32_t)acc[(y + 1) * aw + x + 1] + b) >> sh);
  }
  copy_out((uint8_t *)out_virt(nn, n), (const uint8_t *)out,
           n->c * n->h * op);
  sync_tensor(nn, n);
  free(in);
  free(out);
  free(acc);
  return 0;
}

/* A crop to the second input's size, from the top left */
static int crop(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const uint32_t ip = pitch_of(s->w), op = pitch_of(n->w);
  int8_t *in, *out;

  if (n->c != s->c || n->h > s->h || n->w > s->w)
    return -1;
  in = malloc(s->c * s->h * ip);
  out = malloc(n->c * n->h * op);
  if (!in || !out) {
    free(in);
    free(out);
    return -1;
  }
  sync_tensor(nn, s);
  copy_in(in, out_virt(nn, s), s->c * s->h * ip);
  memset(out, 0, n->c * n->h * op);
  for (uint32_t c = 0; c < n->c; c++)
    for (uint32_t y = 0; y < n->h; y++)
      memcpy(out + (c * n->h + y) * op, in + (c * s->h + y) * ip, n->w);
  copy_out((uint8_t *)out_virt(nn, n), (const uint8_t *)out,
           n->c * n->h * op);
  sync_tensor(nn, n);
  free(in);
  free(out);
  return 0;
}

/* Nearest upsampling: each pixel repeated factor times across and down */
static int upsample(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const uint32_t f = n->prm[0], ip = pitch_of(s->w), op = pitch_of(n->w);
  int8_t *in = malloc(s->c * s->h * ip), *out = malloc(n->c * n->h * op);

  if (!in || !out) {
    free(in);
    free(out);
    return -1;
  }
  sync_tensor(nn, s);
  copy_in(in, out_virt(nn, s), s->c * s->h * ip);
  memset(out, 0, n->c * n->h * op);
  for (uint32_t c = 0; c < n->c; c++)
    for (uint32_t y = 0; y < s->h; y++) {
      const int8_t *src = in + (c * s->h + y) * ip;
      int8_t *dst = out + (c * n->h + y * f) * op;

      for (uint32_t x = 0, o = 0; x < s->w; x++)
        for (uint32_t i = 0; i < f; i++)
          dst[o++] = src[x];
      for (uint32_t i = 1; i < f; i++)
        memcpy(dst + i * op, dst, n->w);
    }
  copy_out((uint8_t *)out_virt(nn, n), (const uint8_t *)out,
           n->c * n->h * op);
  sync_tensor(nn, n);
  free(in);
  free(out);
  return 0;
}

/* Max pooling; a window's pixels past the edges take no part. Separable:
 * the maximum across each row's windows, then down the columns. */
static int maxpool(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const int k = (int)n->prm[0], st = (int)n->prm[1], pd = (int)n->prm[2];
  const uint32_t ip = pitch_of(s->w), op = pitch_of(n->w);
  int8_t *in = malloc(s->c * s->h * ip), *out = malloc(n->c * n->h * op);
  int8_t *rows = malloc(s->h * n->w);

  if (!in || !out || !rows) {
    free(in);
    free(out);
    free(rows);
    return -1;
  }
  sync_tensor(nn, s);
  copy_in(in, out_virt(nn, s), s->c * s->h * ip);
  memset(out, 0, n->c * n->h * op);
  for (uint32_t c = 0; c < n->c; c++) {
    const int8_t *plane = in + c * s->h * ip;

    for (uint32_t y = 0; y < s->h; y++)
      for (int x = 0; x < (int)n->w; x++) {
        int m = -128, x0 = x * st - pd, x1 = x0 + k;

        x0 = x0 < 0 ? 0 : x0;
        x1 = x1 > (int)s->w ? (int)s->w : x1;
        for (int j = x0; j < x1; j++)
          m = plane[y * ip + (uint32_t)j] > m ? plane[y * ip + (uint32_t)j]
                                               : m;
        rows[y * n->w + (uint32_t)x] = (int8_t)m;
      }
    for (int y = 0; y < (int)n->h; y++) {
      int y0 = y * st - pd, y1 = y0 + k;
      int8_t *dst = out + (c * n->h + (uint32_t)y) * op;

      y0 = y0 < 0 ? 0 : y0;
      y1 = y1 > (int)s->h ? (int)s->h : y1;
      for (uint32_t x = 0; x < n->w; x++) {
        int m = -128;

        for (int i = y0; i < y1; i++)
          m = rows[(uint32_t)i * n->w + x] > m ? rows[(uint32_t)i * n->w + x]
                                                : m;
        dst[x] = (int8_t)m;
      }
    }
  }
  copy_out((uint8_t *)out_virt(nn, n), (const uint8_t *)out,
           n->c * n->h * op);
  sync_tensor(nn, n);
  free(in);
  free(out);
  free(rows);
  return 0;
}

/* A CPU layer's source, read out of the work area, and room for what it
 * writes (zeroed: the padding between rows too) */
static int cpu_begin(struct xmv200_nn *nn, const struct nn_node *n,
                     int8_t **in, int8_t **out) {
  const struct nn_node *s = src_of(nn, n, 0);
  const size_t ib = (size_t)s->c * s->h * pitch_of(s->w);
  const size_t ob = (size_t)n->c * n->h * pitch_of(n->w);

  *in = malloc(ib);
  *out = calloc(1, ob);
  if (!*in || !*out) {
    free(*in);
    free(*out);
    return -1;
  }
  sync_tensor(nn, s);
  copy_in(*in, out_virt(nn, s), ib);
  return 0;
}

static int cpu_end(struct xmv200_nn *nn, struct nn_node *n, int8_t *in,
                   int8_t *out) {
  copy_out((uint8_t *)out_virt(nn, n), (const uint8_t *)out,
           (size_t)n->c * n->h * pitch_of(n->w));
  sync_tensor(nn, n);
  free(in);
  free(out);
  return 0;
}

/* Every step-th row or column from start */
static int slice(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const uint32_t ax = n->prm[0], at = n->prm[1], st = n->prm[2];
  const uint32_t ip = pitch_of(s->w), op = pitch_of(n->w);
  int8_t *in, *out;

  if (cpu_begin(nn, n, &in, &out))
    return -1;
  for (uint32_t c = 0; c < n->c; c++)
    for (uint32_t y = 0; y < n->h; y++) {
      const int8_t *src =
          in + (c * s->h + (ax == 2 ? at + y * st : y)) * ip;
      int8_t *dst = out + (c * n->h + y) * op;

      if (ax == 2)
        memcpy(dst, src, n->w);
      else
        for (uint32_t x = 0; x < n->w; x++)
          dst[x] = src[at + x * st];
    }
  return cpu_end(nn, n, in, out);
}

/* Zeros around: top rows and left columns, the rest below and right */
static int pad(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const uint32_t t = n->prm[0], l = n->prm[1];
  const uint32_t ip = pitch_of(s->w), op = pitch_of(n->w);
  int8_t *in, *out;

  if (cpu_begin(nn, n, &in, &out))
    return -1;
  for (uint32_t c = 0; c < n->c; c++)
    for (uint32_t y = 0; y < s->h; y++)
      memcpy(out + (c * n->h + t + y) * op + l, in + (c * s->h + y) * ip,
             s->w);
  return cpu_end(nn, n, in, out);
}

/* The mean of each window, rounded half up: floor((2 sum + n) / 2n) */
static int avgpool(struct xmv200_nn *nn, struct nn_node *n) {
  const struct nn_node *s = src_of(nn, n, 0);
  const uint32_t kh = n->prm[0], kw = n->prm[1], sh = n->prm[2],
                 sw = n->prm[3];
  const uint32_t ip = pitch_of(s->w), op = pitch_of(n->w);
  const int cnt = (int)(kh * kw);
  int8_t *in, *out;

  if (cpu_begin(nn, n, &in, &out))
    return -1;
  for (uint32_t c = 0; c < n->c; c++)
    for (uint32_t y = 0; y < n->h; y++)
      for (uint32_t x = 0; x < n->w; x++) {
        int sum = 0, q, num, den = 2 * cnt;

        for (uint32_t i = 0; i < kh; i++)
          for (uint32_t j = 0; j < kw; j++)
            sum += in[(c * s->h + y * sh + i) * ip + x * sw + j];
        num = 2 * sum + cnt;
        q = num / den;
        if (num % den && num < 0) /* C rounds toward zero */
          q--;
        out[(c * n->h + y) * op + x] = (int8_t)q;
      }
  return cpu_end(nn, n, in, out);
}

static int cpu_layer(struct xmv200_nn *nn, struct nn_node *n) {
  switch (n->op) {
  case OP_INPUT:
    return 0; /* put_input */
  case OP_CONCAT:
    return 0; /* in place already */
  case OP_DECONV:
    return deconv(nn, n);
  case OP_CROP:
    return crop(nn, n);
  case OP_UPSAMPLE:
    return upsample(nn, n);
  case OP_MAXPOOL:
    return maxpool(nn, n);
  case OP_SLICE:
    return slice(nn, n);
  case OP_PAD:
    return pad(nn, n);
  case OP_AVGPOOL:
    return avgpool(nn, n);
  default:
    fprintf(stderr, "nn: %s: no CPU operation %u\n", n->name, n->op);
    return -1;
  }
}
