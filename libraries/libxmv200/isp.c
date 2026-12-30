// SPDX-License-Identifier: MIT
/*
 * The ISP: sensor, MIPI receiver, VI window and isp.ko (/dev/isp), the way
 * the vendor's isp daemon brings a channel up.
 *
 * isp.ko does the register work. It takes:
 * - plain ioctls on /dev/isp ('I', no size in the number: each command
 *   copies a fixed-size struct);
 * - a shared parameter page (8 pages through mmap after 0x400c490c), which
 *   the per-frame BPU work reads;
 * - per-channel buffers in MMZ (3D-NR, defog, lens correction).
 * The MIPI receiver, the VI windows and the ISP's clocks are written from
 * user space through /dev/mem.
 *
 * Each channel runs its sensor mode's program (sns_tuning.h): the parameter
 * blocks, with the structural steps here between them.
 */
#include <fcntl.h>
#include <pthread.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "awb.h"
#include "sns_tuning.h"
#include "xmv200.h"
#include "xmv200_priv.h"

#define ISP_PAGES 0x400c490c   /* {-, count, -}: the shared pages */
#define ISP_RESET_PAGES 0x4963 /* {0} */
#define ISP_EXIT 0x495f        /* everything stopped and reset */
#define ISP_COMM_INIT 0x4962   /* 56 bytes, then the same to 0x49d2 */
#define ISP_COMM_INIT_VPSS 0x49d2
#define ISP_CHN_ENABLE 0x4961 /* {chn, 8, chn, 0} */
#define ISP_CHN_ATTR 0x4908   /* {chn, 0, frame length, ...} 28 bytes */
#define ISP_EXPOSURE 0x4964   /* {chn, lines} */
#define ISP_GAIN 0x4965       /* {chn, R, G, B}: white balance, 0x100 = 1x */
#define ISP_CHN_INIT 0x490e   /* 52 bytes: vicu_chn_init + bpu_chn_init */
#define ISP_CHN_SIZE 0x4980   /* the channel's window */
#define ISP_CHN_ENABLE2 0x4914 /* {chn, on}: vicu_chn_enable (XM535) */
#define ISP_LDC 0x49e9        /* 48 bytes */
#define ISP_COMM 0x4912       /* 28 bytes */
#define ISP_VICU_RUN 0x495e   /* {chn} */
#define ISP_WAIT_FRAME 0x490a /* 12 bytes; the channels with a new frame */
/* XM232's isp.ko */
#define ISP_SEL 0x4909        /* {chn << 16 | v} or 0x80000000 */
#define ISP_CHN_RUN 0x4959    /* {chn}: the channel's capture */

#define VI 0x30000000

static const struct xmv200_chip *cur_chip;
static struct xmv200_isp_cfg cur_cfg; /* the running one */
#define VICU(c)                                                              \
  (VI + cur_chip->vicu +                                                       \
   (c) * (cur_chip->vicu_step ? cur_chip->vicu_step : 0x10000))

static int isp_fd = -1;
static uint8_t *isp_page;
static size_t isp_page_len;
static pthread_t isp_thread;
static volatile int isp_running;

static int isp_cmd(uint32_t cmd, void *arg) {
  int r = ioctl(isp_fd, cmd, arg);

  if (r < 0)
    fprintf(stderr, "libxmv200: isp %#x failed\n", cmd);
  return r;
}

static void sns_write(const struct xmv200_isp_sensor *s, uint16_t reg,
                      uint8_t val) {
  xmv200_i2c_write(s->bus, s->addr, reg, 2, val, 1);
}

static void sns_table(const struct xmv200_isp_sensor *s,
                      const struct xmv200_sns_reg *r, int n) {
  for (int i = 0; i < n; i++)
    sns_write(s, r[i].reg, r[i].val);
}

/* The VI window of a channel (the vendor's VI_SetChnAttr through /dev/mem):
 * x0/x1 and y0/y1 at +0x98..+0xa4, the MIPI source of a second channel,
 * and its window in the shared receiver block at 0x30080098. */
static int vi_window(const struct xmv200_isp_chn *c,
                      const struct xmv200_sns_tuning *t) {
  uint32_t b = VICU(c->chn);
  int r = 0;

  /* XM232: the sensor's input block, as the vendor ISP sets it: the
   * window twice (at +0x40, and at +0x98 a line down), the receiver it
   * takes (+0xc0/+0xc4) and +0x08 */
  if (cur_chip->vi_mu) {
    r |= xmv200_reg_write(b + 0x40, c->x0);
    r |= xmv200_reg_write(b + 0x44, c->x0 + t->width);
    r |= xmv200_reg_write(b + 0x48, c->y0);
    r |= xmv200_reg_write(b + 0x4c, c->y0 + t->height + 1);
    r |= xmv200_reg_write(b + 0x98, c->x0);
    r |= xmv200_reg_write(b + 0x9c, c->x0 + t->width);
    r |= xmv200_reg_write(b + 0xa0, c->y0 + 1);
    r |= xmv200_reg_write(b + 0xa4, c->y0 + t->height + 1);
    if (c->phy) {
      r |= xmv200_reg_write(b + 0xc0, 0x110050);
      r |= xmv200_reg_write(b + 0xc4, c->phy);
    } else {
      r |= xmv200_reg_write(b + 0xc4, 0);
    }
    r |= xmv200_reg_write(b + 0x08, 0xffff0001);
    return r;
  }

  r |= xmv200_reg_write(b + 0x98, c->x0);
  r |= xmv200_reg_write(b + 0x9c, c->x0 + t->width);
  r |= xmv200_reg_write(b + 0xa0, c->y0);
  r |= xmv200_reg_write(b + 0xa4, c->y0 + t->height);
  if (c->chn == 1) {
    r |= xmv200_reg_write(VI + 0x80098, 0);
    r |= xmv200_reg_write(VI + 0x8009c, t->width);
    r |= xmv200_reg_write(VI + 0x800a0, 0);
    r |= xmv200_reg_write(VI + 0x800a4, t->height);
  }
  if (c->mipi) {
    r |= xmv200_reg_write(b + 0xc0, 0x110050);
    r |= xmv200_reg_write(b + 0xc4, c->mipi);
  } else {
    r |= xmv200_reg_write(b + 0xc4, 0);
  }
  r |= xmv200_reg_write(b + 0x08, 0xffff0000);
  return r;
}

/* the channel's window: {chn, x0 | y0 << 16, w | h << 16}, or on the
 * XM535 the longer form with the VI device, the window at words 4..7 and
 * the channel's input */
static int chn_size(const struct xmv200_isp_chn *c,
                     const struct xmv200_sns_tuning *t) {
  uint32_t a[12];

  if (t->n_chn_size < 12) {
    a[0] = c->chn;
    a[1] = c->x0 | c->y0 << 16;
    a[2] = t->width | t->height << 16;
  } else {
    memcpy(a, t->chn_size, sizeof(a));
    a[0] = c->chn;
    a[1] = c->vi_dev;
    a[2] = (a[2] & ~0x10000u) | (c->vi_dev ? 0x10000u : 0);
    a[4] = c->x0;
    a[5] = c->y0;
    a[6] = t->width;
    a[7] = t->height;
    a[10] = !c->vi_dev;
    a[11] = c->chn + 1;
  }
  return isp_cmd(ISP_CHN_SIZE, a) < 0 ? -1 : 0;
}

/* The flip a channel's sensor has (as SmartSens 0x3221: 0x06 mirrored, 0x60
 * flipped), read back: what its window must follow, not what was asked */
static int sns_flip(const struct xmv200_isp_cfg *cfg,
                    const struct xmv200_isp_chn *c,
                    const struct xmv200_isp_sensor *s, uint32_t *flip) {
  const struct xmv200_sns_drv *drv = c->drv ? c->drv : cfg->drv;

  if (drv && drv->get_flip) {
    const struct xmv200_sns_dev d = {s->bus, s->addr, c->chn};
    int mirror, turned;

    if (drv->get_flip(&d, &mirror, &turned))
      return -1;
    *flip = (mirror ? 0x06 : 0) | (turned ? 0x60 : 0);
    return 0;
  }
  return xmv200_i2c_read(s->bus, s->addr, 0x3221, 2, flip, 1);
}

/* the mode a channel runs: its own (a DVP sensor beside MIPI), or the
 * tuning's */
static const struct xmv200_sns_mode *
chn_mode(const struct xmv200_isp_cfg *cfg, const struct xmv200_isp_chn *c) {
  return c->mode ? c->mode : cfg->mode;
}

/* whether a mode's window depends on how its sensor is turned */
static int follows_flip(const struct xmv200_sns_mode *m) {
  return m && (m->attr.flip_row || m->attr.turn_crop);
}

/* The channel's window with its sensor flipped so: a mode whose vertical
 * flip moves the Bayer pattern a row (a DVP SC2336/SC2336P) starts it a
 * line lower, or the picture comes out magenta (OpenIPC/majestic#466); one
 * whose mirror moves it a column too (MIS2009) also starts it a column
 * further, or red and blue change places (OpenIPC/majestic#496) */
static struct xmv200_isp_chn flipped(const struct xmv200_isp_cfg *cfg,
                                     const struct xmv200_isp_chn *c,
                                     uint32_t flip) {
  const struct xmv200_sns_mode *m = chn_mode(cfg, c);
  struct xmv200_isp_chn w = *c;

  if (follows_flip(m) && (flip & 0x60))
    w.y0++;
  if (m && m->attr.turn_crop && (flip & 0x06))
    w.x0++;
  return w;
}

/* at start: the flip the sensor took (the tuning's SNS_FLIP, or its
 * driver's flip run, comes before the windows), or the layout's where it
 * cannot be read */
static uint32_t start_flip(const struct xmv200_isp_cfg *cfg,
                           const struct xmv200_isp_chn *c,
                           const struct xmv200_isp_sensor *s) {
  const struct xmv200_sns_mode *m = chn_mode(cfg, c);
  uint32_t v;

  if (follows_flip(m) && !sns_flip(cfg, c, s, &v))
    return v;
  return s->flip;
}

#define MAX_BUFS 16

/* the image blocks a channel's program last sent: image.c's and nr.c's
 * starting point (the tuning's own setting) */
static const uint32_t img_cmds[XMV200_IMG_BLOCKS] = {
    0x49de, 0x49df, 0x49e4, 0x49f0, 0x4968, 0x49db, 0x49dc,
    0x49e6, 0x49e8, 0x496b, 0x4975, 0x496e, 0x497f, 0x49e3};
static struct {
  uint32_t size;
  uint8_t data[XMV200_IMG_MAX];
} img_last[3][XMV200_IMG_BLOCKS];

static void img_keep(uint32_t chn, uint32_t cmd, const uint8_t *p,
                     uint32_t size) {
  for (int i = 0; chn < 3 && i < XMV200_IMG_BLOCKS; i++)
    if (img_cmds[i] == cmd) {
      if (size > XMV200_IMG_MAX)
        size = XMV200_IMG_MAX;
      memcpy(img_last[chn][i].data, p, size);
      img_last[chn][i].size = size;
    }
}

const uint8_t *xmv200_isp_image_block(uint32_t chn, uint32_t cmd,
                                      uint32_t *size) {
  for (int i = 0; chn < 3 && i < XMV200_IMG_BLOCKS; i++)
    if (img_cmds[i] == cmd && img_last[chn][i].size) {
      *size = img_last[chn][i].size;
      return img_last[chn][i].data;
    }
  return NULL;
}

/* AE's and AWB's statistics reads: isp.ko keeps one channel for read(),
 * so a write() and its read() go together */
static pthread_mutex_t stats_lock = PTHREAD_MUTEX_INITIALIZER;

int xmv200_isp_stats(int fd, uint32_t chn, void *buf, size_t len) {
  int ok;

  pthread_mutex_lock(&stats_lock);
  ok = write(fd, &chn, 4) == 4 && read(fd, buf, len) == (ssize_t)len;
  pthread_mutex_unlock(&stats_lock);
  return ok ? 0 : -1;
}

int xmv200_isp_cmd(uint32_t cmd, void *arg) {
  return isp_fd < 0 ? -1 : isp_cmd(cmd, arg);
}

static int block(const struct xmv200_isp_block *b, uint32_t chn,
                 const struct xmv200_buf *bufs) {
  uint8_t p[0x400];

  if (b->size > sizeof(p))
    return -1;
  memcpy(p, b->data, b->size);
  if (!b->raw)
    memcpy(p, &chn, 4);
  for (int i = 0; i < 16 && b->patch[i].buf; i++) {
    if (b->patch[i].buf > MAX_BUFS || (uint32_t)b->patch[i].off + 4 > b->size)
      return -1;
    uint32_t a = bufs[b->patch[i].buf - 1].phys + b->patch[i].rel;
    uint32_t w = b->patch[i].shift ? (a - 0x80000000u) >> b->patch[i].shift : a;

    memcpy(p + b->patch[i].off, &w, 4);
  }
  img_keep(chn, b->cmd, p, b->size);
  return isp_cmd(b->cmd, p);
}

static int ldc(const struct xmv200_isp_chn *c,
               const struct xmv200_sns_tuning *t) {
  uint32_t a[12] = {c->chn};
  struct xmv200_buf b;
  char name[32];

  if (c->ldc && t->ldc[1]) {
    snprintf(name, sizeof(name), "isp_ldc_ch%u", c->chn);
    if (xmv200_mmz_alloc(&b, name, 0x1000, 0))
      return -1;
    memcpy(b.virt, t->ldc_table, t->ldc_size < 0x1000 ? t->ldc_size : 0x1000);
    /* enable, centre, strength, the picture size and the table */
    memcpy(a, t->ldc, sizeof(a));
    a[0] = c->chn;
    a[9] = b.phys;
  }
  return isp_cmd(ISP_LDC, a);
}

/* where a channel is: its own steps differ for the first channel on a
 * receiver, and with how many share it */
struct chn_place {
  int first_on_phy, n_on_phy;
};

/* what each channel's sensor driver set: the frame length isp.ko and AE
 * take */
static struct xmv200_sns_ae sns_ae[3];

/*
 * A tuning's sensor runs are what the vendor's libsns does in turn: the
 * mode's registers, the frame rate, and the exposure and gain the ISP
 * starts from. With a driver, the driver does them (xmv200_sns_run).
 */
static void sns_run(const struct xmv200_isp_cfg *cfg,
                    const struct xmv200_isp_chn *c,
                    const struct xmv200_isp_sensor *s, int n, int quiet) {
  struct xmv200_sns_dev d = {s->bus, s->addr, c->chn, quiet};
  struct xmv200_sns_ctx ctx = {cfg->mode, cfg->attr, cfg->tuning->exp_lines,
                               &sns_ae[c->chn < 3 ? c->chn : 0], s->flip};

  /* a channel in a mode of its own (DVP beside MIPI): that mode's
   * registers and interface, the rest of the tuning's attributes */
  if (c->mode) {
    ctx.mode = c->mode;
    ctx.attr.dvp = c->mode->attr.dvp;
    ctx.attr.one_lane = c->mode->attr.one_lane;
    ctx.attr.p720 = c->mode->attr.p720;
    if (c->fps)
      ctx.attr.fps = c->fps;
  }

  xmv200_sns_run(c->drv ? c->drv : cfg->drv, &d, n, &ctx);
}

static int run_program(const struct xmv200_isp_cfg *cfg,
                       const struct xmv200_isp_chn *c,
                       const struct xmv200_isp_sensor *s,
                       const struct xmv200_sns_tuning *t,
                       const struct xmv200_chip *chip, struct chn_place pl) {
  struct xmv200_buf bufs[MAX_BUFS];
  uint32_t rx = VI + chip->rx + c->phy * 0x1000; /* the channel's receiver */
  char name[40];

  memset(bufs, 0, sizeof(bufs));
  for (int i = 0; i < t->n_program; i++) {
    uint16_t op = t->program[i];
    int r = 0;

    if (op & 0x8000) {
      if ((t->n_blocks && (op & 0x7fff) >= t->n_blocks) ||
          block(&t->blocks[op & 0x7fff], c->chn, bufs))
        return -1;
      continue;
    }
    if (op & 0x4000) {
      if ((op & 0xff) >= MAX_BUFS || (op & 0xff) >= t->n_bufs)
        return -1;
      const struct xmv200_isp_buf *b = &t->bufs[op & 0xff];

      snprintf(name, sizeof(name), b->name, c->chn);
      if (xmv200_mmz_alloc(&bufs[op & 0xff], name, b->size, 0))
        return -1;
      continue;
    }
    if ((op & 0xf000) == 0x1000) {
      uint32_t w = c->chn << 24 | (op & 0xff);

      if (isp_cmd(0x4959, &w) < 0)
        return -1;
      continue;
    }
    if ((op & 0xf800) == 0x0800) {
      uint32_t w = op == XMV200_OP_SEL_ALL ? 0x80000000u
                                           : c->chn << 16 | (op & 0xff);

      if (isp_cmd(ISP_SEL, &w) < 0)
        return -1;
      continue;
    }
    if (op & 0x2000) {
      if ((op & 0xff) >= t->n_runs)
        return -1;
      if (c->drv || (cfg->drv && t->n_runs == xmv200_sns_n_runs(
                                                 cfg->drv, cfg->mode)))
        sns_run(cfg, c, s, op & 0xff, 0);
      else
        sns_table(s, t->runs[op & 0xff].regs, t->runs[op & 0xff].n);
      continue;
    }
    switch (op) {
    case XMV200_OP_SNS_FLIP:
      sns_write(s, 0x3221, s->flip);
      break;
    case XMV200_OP_MIPI_CTRL:
      if (pl.first_on_phy)
        xmv200_reg_write(rx, t->mipi_ctrl);
      break;
    case XMV200_OP_VI_SYNC:
      if (pl.first_on_phy) {
        xmv200_reg_write(rx + 0x30c, t->vi_sync);
        if (chip->vi_sync2)
          xmv200_reg_write(rx + 0x310, t->vi_sync);
      }
      break;
    case XMV200_OP_VI_WINDOW: {
      const struct xmv200_isp_chn w = flipped(cfg, c, start_flip(cfg, c, s));

      vi_window(&w, t);
      break;
    }
    case XMV200_OP_LDC:
      r = ldc(c, t);
      break;
    case XMV200_OP_CHN_ATTR: {
      uint32_t a[7];

      memcpy(a, t->chn_attr, sizeof(a));
      a[0] = c->chn | (chip->chn_attr_idx ? c->vi_idx << 4 : 0);
      if (cfg->drv && sns_ae[c->chn < 3 ? c->chn : 0].full_lines)
        a[2] = sns_ae[c->chn < 3 ? c->chn : 0].isp_lines
                   ? sns_ae[c->chn < 3 ? c->chn : 0].isp_lines
                   : sns_ae[c->chn < 3 ? c->chn : 0].full_lines;
      r = isp_cmd(ISP_CHN_ATTR, a);
      break;
    }
    case XMV200_OP_AE_INIT: {
      uint32_t e[2] = {c->chn, t->dgain}, g[4];

      memcpy(g, t->gain, sizeof(g));
      g[0] = c->chn;
      r = isp_cmd(ISP_EXPOSURE, e) | isp_cmd(ISP_GAIN, g);
      break;
    }
    case XMV200_OP_CHN_INIT: {
      /* the VICU/BPU channel: the channel and its input mask (and on the
       * XM535 how many channels share its receiver, and the receiver), the
       * capture and BPU windows, the sensor's line timing, the active
       * picture, and the size VPSS makes of it (the board's) */
      uint32_t a[20];
      int out = t->n_chn_init > 13 ? 11 : 10;

      memcpy(a, t->chn_init, sizeof(a));
      a[0] = c->chn | (1u << c->chn) << 8;
      if (t->n_chn_init > 13) {
        if (pl.n_on_phy > 1)
          a[0] |= (uint32_t)pl.n_on_phy << 16;
        a[2] = (a[2] & ~0xffu) | c->phy;
      }
      /* (XM232: the picture's sizes stay the vendor's; vi_mu.ko scales) */
      if (!chip->vi_mu)
        a[out] = a[out + 1] = c->out_width | c->out_height << 16;
      /* The XM535's isp.ko reads 76 bytes, word 14 the sensor's frame
       * period in 100 us and twice it: the window its offline BPU takes a
       * time-shared pair's frames in (a quarter to one period after the
       * frame), and how long a frame may take to be done. The vendor daemon
       * sends 0x3200190 at 25 fps; a tuning captured as 52 bytes has none,
       * and isp.ko then assumes 25 fps, which drops every frame of an
       * XM535D2 pair running slower (12 fps: 41.7 ms apart, past 40 ms). */
      if (t->n_chn_init < 15 && !a[14] && cfg->attr.fps)
        a[14] = 10000 / cfg->attr.fps | (20000 / cfg->attr.fps) << 16;
      r = isp_cmd(ISP_CHN_INIT, a);
      break;
    }
    case XMV200_OP_CHN_SIZE: {
      const struct xmv200_isp_chn w = flipped(cfg, c, start_flip(cfg, c, s));

      chn_size(&w, t);
      break;
    }
    case XMV200_OP_VICU_IRQ0:
    case XMV200_OP_VICU_IRQ1:
      xmv200_reg_write(VICU(c->chn) + 0x7050, op == XMV200_OP_VICU_IRQ1);
      break;
    case XMV200_OP_VICU_RUN: {
      uint32_t a = c->chn;

      r = isp_cmd(chip->vi_mu ? ISP_CHN_RUN : ISP_VICU_RUN, &a);
      break;
    }
    case XMV200_OP_CHN_ENABLE0:
    case XMV200_OP_CHN_ENABLE1: {
      uint32_t a[2] = {c->chn, op == XMV200_OP_CHN_ENABLE1};

      r = isp_cmd(ISP_CHN_ENABLE2, a);
      break;
    }
    }
    if (r)
      return -1;
  }
  return 0;
}

static int frames_ae; /* answer each frame with its exposure (XM535) */
/* the digital gain (0x100 = 1x) it answers with, per channel: the vendor's
 * at capture time until AE sets its own */
static volatile uint32_t dgain[3] = {0x109, 0x109, 0x109};
/* the white balance it answers with: the vendor's at capture time until
 * AWB (or gray world) sets its own */
static volatile uint32_t wbal[3][3] = {
    {0x1db, 0x100, 0x247}, {0x1db, 0x100, 0x247}, {0x1db, 0x100, 0x247}};

void xmv200_isp_set_dgain(uint32_t chn, uint32_t gain) {
  if (chn < 3)
    dgain[chn] = gain;
}

void xmv200_isp_set_wb(uint32_t chn, const uint32_t g[3]) {
  if (chn < 3)
    for (int i = 0; i < 3; i++)
      wbal[chn][i] = g[i];
}

/* isp.ko's frame wait: the return value has a bit per channel with a new
 * frame. The XM535's offline BPU takes a channel's frame only after the
 * exposure for it (0x4964/0x4965) came, as the vendor AE sends it. */
/* the frames each channel's capture began, and when the last one did */
static volatile uint32_t begun[3], begun_ms[3];

static uint32_t now_ms(void) {
  struct timespec t;

  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint32_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void *isp_frames(void *p) {
  const char *chip = cur_cfg.tuning->chip;
  const int levels = chip && !strncmp(chip, "xm535", 5);
  uint32_t arg[3];

  while (isp_running) {
    int r = ioctl(isp_fd, ISP_WAIT_FRAME, arg);

    if (r < 0) {
      usleep(20000);
      continue;
    }
    for (uint32_t c = 0; c < 3; c++)
      if (r & 1 << c) {
        begun_ms[c] = now_ms();
        begun[c]++;
      }
    for (uint32_t c = 0; c < 3; c++)
      if (r & 1 << c) {
        xmv200_awb_frame(c);
        if (levels)
          xmv200_nr_levels(c);
      }
    for (uint32_t c = 0; frames_ae && c < 3; c++)
      if (r & 1 << c) {
        uint32_t e[2] = {c, dgain[c]},
                 g[4] = {c, wbal[c][0], wbal[c][1], wbal[c][2]};

        xmv200_awb_gains(c, g + 1);
        ioctl(isp_fd, ISP_EXPOSURE, e);
        ioctl(isp_fd, ISP_GAIN, g);
      }
  }
  return NULL;
}

int xmv200_isp_start(const struct xmv200_isp_cfg *cfg) {
  const struct xmv200_sns_tuning *t = cfg->tuning;
  const struct xmv200_chip *chip = xmv200_chip_of(t);
  int n = cfg->n_chn;

  cur_chip = chip;
  cur_cfg = *cfg;
  xmv200_nr_reset(); /* the program sends its own blocks again */
  memset(img_last, 0, sizeof(img_last));

  isp_fd = open("/dev/isp", O_RDWR);
  if (isp_fd < 0) {
    fprintf(stderr, "libxmv200: /dev/isp: %s\n", strerror(errno));
    return -1;
  }

  /* XM530V200: windows first, the channels' VI and isp.ko's view of them */
  for (int c = 0; chip->vi_window && c < n; c++) {
    struct xmv200_isp_chn w = cfg->chn[c];

    w.x0 = 1; /* the crop each lens gets comes with CHN_SIZE later */
    w.y0 = 0;
    vi_window(&w, t);
    chn_size(&w, t);
  }

  /* the shared parameter pages, as many as the tuning's image (XM232: its
   * vendor ISP resets isp.ko with 0x495f first, and sends no 0x4963) */
  uint32_t zero = 0, pages[3] = {0, (t->page_size + 0xfff) >> 12, 0};
  if (chip->vi_mu ? isp_cmd(ISP_EXIT, &zero)
                  : isp_cmd(ISP_RESET_PAGES, &zero))
    return -1;
  if (isp_cmd(ISP_PAGES, pages))
    return -1;
  isp_page_len = pages[1] << 12;
  isp_page = mmap(NULL, isp_page_len, PROT_READ | PROT_WRITE, MAP_SHARED,
                  isp_fd, 0);
  if (isp_page == MAP_FAILED) {
    fprintf(stderr, "libxmv200: isp pages: %s\n", strerror(errno));
    isp_page = NULL;
    return -1;
  }
  memset(isp_page, 0, pages[1] << 12);
  memcpy(isp_page, t->page, t->page_size);

  /* the common setup: picture size, the offline BPU (MemorySaverV2) with
   * its raw buffers, the channels */
  uint32_t mask = (1u << n) - 1;
  uint8_t comm[64];

  memset(comm, 0, sizeof(comm));
  memcpy(comm, t->comm, sizeof(t->comm));
  if (chip->comm_n) {
    comm[chip->comm_n] = n;        /* ISPs in use */
    comm[chip->comm_n + 1] = mask; /* their channels */
    comm[chip->comm_n + 3] = n;
    comm[chip->comm_n + 4] = mask;
  }
  if (chip->comm_ib && t->comm[9] < (uint32_t)n)
    memcpy(comm + 36, &n, 4); /* the BPU's raw buffers, one per channel */
  /* the memory saver (byte 17 bits 0-1 at 2 or more): isp.ko keeps the
   * first raw buffer each VICU takes, and never takes another, so raw
   * buffers past the VICUs in use (the tuning's are its capture's two
   * sensors') are MMZ nothing uses: an 8 MP sensor's are 13 MB each */
  if (chip->ib_per_vicu && (comm[17] & 3) >= 2) {
    uint32_t used = n < 2 ? n : 2;

    if (t->comm[9] > used)
      memcpy(comm + 36, &used, 4);
  }
  if (isp_cmd(ISP_COMM_INIT, comm) || isp_cmd(ISP_COMM_INIT_VPSS, comm))
    return -1;
  /* XM232: the sensors' inputs, as captured */
  if (chip->vi_mu && isp_cmd(ISP_COMM, (void *)t->sel))
    return -1;
  for (int c = 0; c < (chip->n_chn_enable ? chip->n_chn_enable : n); c++) {
    uint32_t a[4] = {c, 8, c, 0};

    if (isp_cmd(ISP_CHN_ENABLE, a))
      return -1;
  }

  for (int c = 0; c < n; c++) {
    const struct xmv200_isp_chn *ch = &cfg->chn[c];
    struct chn_place pl = {1, 0};

    for (int k = 0; k < n; k++)
      if (cfg->chn[k].phy == ch->phy) {
        pl.n_on_phy++;
        if (k < c)
          pl.first_on_phy = 0;
      }
    if (c > 0 && !chip->vi_mu) {
      /* a further channel: its VI device and its index there */
      uint32_t a[7] = {ch->vi_dev, ch->vi_idx, 1};

      isp_cmd(ISP_COMM, a);
    }
    if (run_program(cfg, ch, &cfg->sensor[c], t, chip, pl))
      return -1;
  }

  xmv200_awb_init(cfg);
  frames_ae = chip->frame_answer;
  isp_running = 1;
  if (pthread_create(&isp_thread, NULL, isp_frames, NULL)) {
    isp_running = 0; /* no thread to join */
    fprintf(stderr, "libxmv200: isp frame thread failed\n");
    return -1;
  }
  return 0;
}

/* The frame that ISP_EXIT cut into, let out: isp.ko only clears the
 * engines' enables, and their DMA goes on for the frame they are in. With
 * the ISP's clock cut under it (sensor_clocks_off, or the next start's PLL
 * program) the bus is left hanging, and the board with it: then, or when
 * the clock comes back (#110, an X2-WQ2 within 3 to 15 restarts). A frame
 * and some, the sensors still streaming; whole, whatever signals come (a
 * streamer stops on one). frame_ms: the sensors' frame, a slow shutter's
 * at the longest. */
static void isp_drain(uint32_t frame_ms) {
  uint32_t ms = frame_ms + 20;
  struct timespec t = {ms / 1000, ms % 1000 * 1000000};

  while (nanosleep(&t, &t) && errno == EINTR)
    ;
}

/* An ISP left running by a process that died (a streamer killed, or
 * crashed and started again) stopped the same way, before this one's clock
 * program: that hung the board as well */
void xmv200_isp_quiesce(void) {
  uint32_t zero = 0;
  int fd;

  if (isp_fd >= 0 || (fd = open("/dev/isp", O_RDWR)) < 0)
    return;
  ioctl(fd, ISP_EXIT, &zero);
  isp_drain(1000 / XMV200_SLOW_FPS_MIN + 1); /* its frame rate unknown */
  close(fd);
}

void xmv200_isp_stop(void) {
  uint32_t zero = 0;

  if (isp_running) {
    isp_running = 0;
    pthread_join(isp_thread, NULL);
  }
  xmv200_awb_stop();
  if (isp_fd < 0)
    return;
  ioctl(isp_fd, ISP_EXIT, &zero);
  uint32_t fps = cur_cfg.attr.fps ? cur_cfg.attr.fps : 10;

  isp_drain(1000 * xmv200_ae_slow() / fps + 1);
  if (isp_page)
    munmap(isp_page, isp_page_len);
  isp_page = NULL;
  close(isp_fd);
  isp_fd = -1;
}

/* A running channel's sensor flipped: its window again, after the flip the
 * sensor has (flipped()). -1 where the flip cannot be read or the window
 * not set. */
int xmv200_isp_flip_window(uint32_t c) {
  const struct xmv200_isp_chn *ch;
  const struct xmv200_sns_mode *m;
  uint32_t flip;

  if (isp_fd < 0 || c >= (uint32_t)cur_cfg.n_chn)
    return 0;
  ch = &cur_cfg.chn[c];
  m = chn_mode(&cur_cfg, ch);
  if (!follows_flip(m))
    return 0;
  if (sns_flip(&cur_cfg, ch, &cur_cfg.sensor[c], &flip))
    return -1;
  const struct xmv200_isp_chn w = flipped(&cur_cfg, ch, flip);

  return vi_window(&w, cur_cfg.tuning) | chn_size(&w, cur_cfg.tuning);
}

void xmv200_isp_set_sensor(uint32_t c, const struct xmv200_isp_sensor *s) {
  const struct xmv200_isp_chn *ch;
  const struct xmv200_sns_drv *drv;

  if (isp_fd < 0 || c >= (uint32_t)cur_cfg.n_chn)
    return;
  ch = &cur_cfg.chn[c];
  drv = ch->drv ? ch->drv : cur_cfg.drv;
  if (!drv)
    return;
  cur_cfg.sensor[c] = *s;
  for (int i = 0; i < xmv200_sns_n_runs(drv, chn_mode(&cur_cfg, ch)); i++)
    sns_run(&cur_cfg, ch, s, i, 1);
}

static uint32_t frame_ms(void) {
  const uint32_t fps = cur_cfg.attr.fps ? cur_cfg.attr.fps : 10;

  return 1000 * xmv200_ae_slow() / fps + 1;
}

/*
 * The pictures taken while a sensor turns. A MIS2009 takes a new mirror with
 * its next frame and a new flip up to a frame later, so the window cannot be
 * moved with both and a frame comes out magenta; the fixed lens of an
 * IPG-X6-WEQ2 also gives one with its upper half black, wherever in the frame
 * the flip is written (OpenIPC/majestic#496). None that began from a frame
 * before the change to two after it is handed out. Frame times are the start
 * of the capture, on CLOCK_MONOTONIC.
 */
static pthread_mutex_t turn_lock = PTHREAD_MUTEX_INITIALIZER;
static uint64_t turn_from, turn_to; /* us; turn_to 0: no change yet */

static uint64_t now_us(void) {
  struct timespec t;

  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

void xmv200_isp_turn_begin(void) {
  const uint64_t from = now_us() - 1000ull * frame_ms();

  pthread_mutex_lock(&turn_lock);
  if (turn_to < from) /* else the last change's pictures are still coming */
    turn_from = from;
  turn_to = UINT64_MAX; /* until its end, however long the writes take */
  pthread_mutex_unlock(&turn_lock);
}

void xmv200_isp_turn_end(void) {
  pthread_mutex_lock(&turn_lock);
  turn_to = now_us() + 2000ull * frame_ms();
  pthread_mutex_unlock(&turn_lock);
}

/*
 * A sensor's first picture after its stream starts is black (the MIS2009s of
 * an IPG-X6-WEQ2, at every change of lens): it is not handed out. Which one
 * it is is known only once it has begun, so all from the start are held back
 * until then.
 */
static struct {
  uint64_t from, first; /* us: its stream started, its first frame began */
  int state;            /* 0: none, 1: started, 2: begun */
} start[3];

void xmv200_isp_starting(uint32_t c) {
  if (c >= 3)
    return;
  pthread_mutex_lock(&turn_lock);
  start[c].from = now_us();
  start[c].state = 1;
  pthread_mutex_unlock(&turn_lock);
}

void xmv200_isp_started(uint32_t c) {
  if (c >= 3)
    return;
  pthread_mutex_lock(&turn_lock);
  if (start[c].state == 1) {
    /* when it began, not when that was seen */
    start[c].first = now_us() - 1000ull * (uint32_t)(now_ms() - begun_ms[c]);
    start[c].state = 2;
  }
  pthread_mutex_unlock(&turn_lock);
}

/* sensors: a mask. A splice has one of its sensors' time, and the others'
 * parts began up to a frame before or after it: all that can hold the black
 * one are left out, which may take a good one with it. */
int xmv200_isp_first(uint64_t pts, uint32_t sensors) {
  const uint64_t frame = 1000ull * (frame_ms() - 1); /* it rounds up */
  const int splice = (sensors & (sensors - 1)) != 0;
  int r = 0;

  pthread_mutex_lock(&turn_lock);
  for (int c = 0; c < 3; c++) {
    if (!(sensors >> c & 1) || !start[c].state)
      continue;
    /* from: until it has begun, any may be it */
    const uint64_t from =
        splice && start[c].state == 2 ? start[c].first : start[c].from;

    r |= pts + (splice ? frame : 0) >= from &&
         (start[c].state == 1 ||
          pts <= start[c].first + (splice ? frame : frame / 2));
  }
  pthread_mutex_unlock(&turn_lock);
  return r;
}

/* By the picture's own time, however late it is asked for. A splice has one
 * of its sensors' time, and the others' parts began up to a frame before or
 * after it. */
int xmv200_isp_turning(uint64_t pts, int splice) {
  const uint64_t off = splice ? 1000ull * frame_ms() : 0;

  pthread_mutex_lock(&turn_lock);
  const int r = turn_to && pts + off >= turn_from &&
                (pts <= off || pts - off <= turn_to);
  pthread_mutex_unlock(&turn_lock);
  return r;
}

/* isp.ko's frame signal comes as the capture takes the picture's second
 * line, so the gap begins a picture's lines later. */
int xmv200_isp_wait_gap(uint32_t c) {
  const uint32_t t0 = now_ms(), fps = cur_cfg.attr.fps ? cur_cfg.attr.fps : 10;
  uint32_t n, lines;

  if (isp_fd < 0 || c >= 3 || !cur_cfg.tuning)
    return -1;
  n = begun[c];
  lines = sns_ae[c].full_lines;
  while (begun[c] == n) {
    if (now_ms() - t0 > 2 * frame_ms() + 20)
      return -1;
    usleep(1000);
  }
  /* the picture's part of a frame at the layout's rate; a slow shutter's
   * frame is longer by its gap only */
  const uint32_t picture =
      lines ? 1000 * cur_cfg.tuning->height / (fps * lines) : 1000 / fps;
  const uint32_t at = begun_ms[c] + picture + 3;

  while ((int32_t)(at - now_ms()) > 0)
    usleep(1000);
  return 0;
}

int xmv200_isp_wait_frames(uint32_t c, uint32_t n) {
  const uint32_t t0 = now_ms();

  if (isp_fd < 0 || c >= 3)
    return -1;
  const uint32_t from = begun[c];

  while (begun[c] - from < n) {
    if (now_ms() - t0 > (n + 2) * frame_ms())
      return -1;
    usleep(2000);
  }
  return 0;
}

const struct xmv200_isp_cfg *xmv200_isp_running(void) {
  return isp_fd < 0 ? NULL : &cur_cfg;
}

const struct xmv200_sns_ae *xmv200_isp_sns_ae(uint32_t chn) {
  return chn < 3 && sns_ae[chn].full_lines ? &sns_ae[chn] : NULL;
}

uint32_t xmv200_isp_full_lines(uint32_t chn) {
  return chn < 3 ? sns_ae[chn].full_lines : 0;
}

uint32_t xmv200_isp_max_lines(uint32_t chn) {
  return chn < 3 ? sns_ae[chn].max_lines : 0;
}
