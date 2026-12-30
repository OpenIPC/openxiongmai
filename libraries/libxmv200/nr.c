// SPDX-License-Identifier: MIT
/*
 * Noise reduction by gain (XM530V200): what the vendor's isp daemon does in
 * its frame thread, every 100 ms, from the ISP context in isp.ko's shared
 * page (awb.c finds it). Its 16-step tables hold each parameter at the
 * total gains 1x, 2x, 4x .. (100 << step, 100 = 1x); a gain between two
 * steps takes ((255 - f) * v0 + f * v1 + 127) / 255, f its place in the
 * octave out of 255.
 *
 * - 0x4968, the Bayer 2D NR (context +0x5bc): strength s (+0x5d0, 16-bit)
 *   and m0..m6 (+0x5f0, 16 bytes each).
 * - 0x49db, the YUV 2D NR (+0xa34): a..e (+0xa44, 16 bytes each).
 * - 0x49dc, the temporal 3D NR (+0xac4): p0..p21 (+0xb03, 16 bytes each)
 *   and h0..h6 (+0xc64, 16-bit, 32 bytes each). Its first 33 words (the
 *   buffers the program allocated) and its static words stay as the
 *   program sent them.
 * - 0x49e6, the sharpening (+0x3f0): p0..p14 (+0x4c9, 16 bytes each), p8,
 *   p10 and p11 with the bias byte +0x3f8 (0x80 none).
 * - 0x49e8 (+0xe7c), luma: p0..p4 (+0xe89), p3 and p4 raising two 16-point
 *   curves towards 255.
 * - 0x496b (+0x6e4) and 0x4975 (+0xd44), in the BPU.
 * - 0x496e, the gamma (+0x750): a strength of 0..100 between two curves,
 *   the higher the more the shadows are lifted; the tables lower it with
 *   the gain, with the noise there.
 * - 0x497f and 0x49e3, the tone mapping in the BPU (+0x96c) and the VPSS
 *   (+0x9d0): a strength by gain, and the picture's highest histogram
 *   value from the frame before (0x4973, 0x49d7), which the daemon hands
 *   back every time.
 *
 * Each block's mode word: 1 the manual fields, 2 none sent (the daemon
 * keeps it for its API), else the tables. The tunings were captured at 1x:
 * at that gain these give the program's blocks word for word. Without them
 * a camera at night ran its 1x NR at gains of 100x and more, a picture of
 * sensor noise (OpenIPC/majestic#466). Where a tuning's program did not
 * send what its tables give at 1x (an HDR mode's gamma), that block stays
 * the program's.
 */
#include <string.h>

#include "xmv200.h"
#include "xmv200_priv.h"

#define CHN 3
#define NR_BAYER 0x4968
#define NR_YC 0x49db
#define NR_3D 0x49dc
#define SHARPEN 0x49e6
#define LUMA_NR 0x49e8
#define BPU_6B 0x496b
#define BPU_75 0x4975
#define GAMMA 0x496e
#define TONE_BPU 0x497f
#define TONE_VPSS 0x49e3
#define TONE_BPU_STAT 0x4973
#define TONE_VPSS_STAT 0x49d7
#define TONE_STAT_MAX 3854
#define ISP_SATURATION 0x49ea
#define ISP_SHARPEN 0x49f0
#define WORDS (XMV200_IMG_MAX / 4)

static struct {
  uint32_t w[WORDS];
  uint32_t n;
  int off; /* the program's block is not its tables': left alone */
} sent[CHN][10];

static uint32_t u8at(const uint8_t *c, uint32_t o) { return c[o]; }
static uint32_t u16at(const uint8_t *c, uint32_t o) {
  return c[o] | (uint32_t)c[o + 1] << 8;
}
static uint32_t u32at(const uint8_t *c, uint32_t o) {
  return u16at(c, o) | u16at(c, o + 2) << 16;
}
static uint32_t min_u(uint32_t a, uint32_t b) { return a < b ? a : b; }

/* the gain's place in the tables: steps i0, i1 and f out of 255 */
struct step {
  uint32_t i0, i1, f;
};

static struct step step_of(uint32_t gain) {
  uint32_t g = gain < 100 ? 100 : gain, q = g / 100, idx = 0;
  struct step s;

  while (q >>= 1)
    idx++;
  s.f = min_u(255 * (g - (100u << idx)) / (100u << idx), 255);
  s.i0 = min_u(idx, 15);
  s.i1 = min_u(idx + 1, 15);
  return s;
}

static uint32_t lerp(uint32_t v0, uint32_t v1, uint32_t f) {
  return ((255 - f) * v0 + f * v1 + 127) / 255;
}

/* a byte table (16 entries at o) at the step, or the manual byte at m */
static uint32_t tb(const uint8_t *c, int manual, uint32_t m, uint32_t o,
                   struct step s) {
  return manual ? u8at(c, m) : lerp(u8at(c, o + s.i0), u8at(c, o + s.i1), s.f);
}

static uint32_t th(const uint8_t *c, int manual, uint32_t m, uint32_t o,
                   struct step s) {
  return manual ? u16at(c, m)
                : lerp(u16at(c, o + 2 * s.i0), u16at(c, o + 2 * s.i1), s.f);
}

/* the program's block, the words this changes, and the send if new */
static void send(uint32_t chn, int k, uint32_t cmd, const uint32_t *w,
                 uint32_t n) {
  if (sent[chn][k].n == n && !memcmp(sent[chn][k].w, w, n * 4))
    return;
  if (xmv200_isp_cmd(cmd, (void *)w) >= 0) {
    memcpy(sent[chn][k].w, w, n * 4);
    sent[chn][k].n = n;
  }
}

/* is the block w, made for the gain 1x, the program's own */
static int same(uint32_t chn, uint32_t cmd, const uint32_t *w, uint32_t n) {
  uint32_t size;
  const uint8_t *b = xmv200_isp_image_block(chn, cmd, &size);

  return b && size >= n * 4 && !memcmp(b + 4, w + 1, n * 4 - 4);
}

static int start(uint32_t chn, uint32_t cmd, uint32_t *w, uint32_t *n,
                 uint32_t need) {
  uint32_t size;
  const uint8_t *b = xmv200_isp_image_block(chn, cmd, &size);

  /* the whole block isp.ko reads (0x4968 17 words, 0x49db 14, 0x49dc 79) */
  if (!b || size / 4 < need || size > XMV200_IMG_MAX)
    return -1;
  memset(w, 0, XMV200_IMG_MAX);
  memcpy(w, b, size);
  *n = size / 4;
  w[0] = chn;
  return 0;
}

static void bayer(uint32_t chn, const uint8_t *c, struct step s) {
  uint32_t w[WORDS], n, mode = u32at(c, 0x5c0), m[7], v;
  const int man = mode == 1;

  if (mode == 2 || !u32at(c, 0x5bc) || start(chn, NR_BAYER, w, &n, 17))
    return;
  v = th(c, man, 0x5c4, 0x5d0, s);
  for (int i = 0; i < 7; i++)
    m[i] = tb(c, man, 0x5c6 + i, 0x5f0 + 16 * i, s);
  w[1] = min_u(v, 1023);
  w[2] = v;
  w[3] = min_u(v, 1023);
  w[4] = m[0];
  w[5] = 255 - m[1];
  w[6] = 2 * m[2];
  w[9] = 2 * m[3];
  w[10] = m[3];
  w[11] = 2 * m[3];
  w[12] = m[4];
  w[13] = 255 - m[5];
  w[14] = 2 * m[6];
  send(chn, 0, NR_BAYER, w, n);
}

static void yc(uint32_t chn, const uint8_t *c, struct step s) {
  uint32_t w[WORDS], n, mode = u32at(c, 0xa38), v[5], c2, d, dp, ep;
  const int man = mode == 1;

  if (mode == 2 || !u32at(c, 0xa34) || start(chn, NR_YC, w, &n, 14))
    return;
  for (int i = 0; i < 5; i++)
    v[i] = min_u(tb(c, man, 0xa3c + i, 0xa44 + 16 * i, s), i < 3 ? 255 : 15);
  c2 = min_u(v[2] + min_u(v[2], 24), 255);
  d = c2 - v[2] ? c2 - v[2] : 1;
  dp = v[3];
  ep = min_u(15 - dp, v[4]);
  w[1] = 1;
  w[2] = v[0];
  w[3] = min_u(v[0] + min_u(v[0], 24), 255);
  w[4] = v[2];
  w[5] = c2;
  w[6] = min_u((0xff00 + d / 2) / d, 0xffff);
  w[7] = v[1];
  w[8] = dp;
  w[9] = ep;
  w[10] = 15 - dp - ep;
  send(chn, 1, NR_YC, w, n);
}

static void temporal(uint32_t chn, const uint8_t *c, struct step s) {
  uint32_t w[WORDS], n, mode = u32at(c, 0xac8), p[22], h[7];
  const int man = mode == 1;

  if (mode == 2 || !(u8at(c, 0xac4) & 1) || start(chn, NR_3D, w, &n, 79))
    return;
  for (int i = 0; i < 22; i++)
    p[i] = tb(c, man, 0xade + i, 0xb03 + 16 * i, s);
  for (int j = 0; j < 7; j++)
    h[j] = th(c, man, 0xaf4 + 2 * j, 0xc64 + 32 * j, s);
  p[18] = min_u(p[18], 15);
  p[19] = min_u(p[19], 15);
  w[8] = 0; /* the buffers' reset: the program's first send only */
  w[34] = p[0];
  w[35] = min_u(p[0] + min_u(p[0], 24), 255);
  for (int i = 1; i <= 13; i++)
    w[35 + i] = p[i];
  w[49] = h[0];
  w[50] = h[1];
  w[51] = p[14];
  w[52] = p[15];
  w[53] = h[2];
  w[54] = h[3];
  w[55] = p[16];
  w[56] = p[17];
  w[57] = h[4];
  w[58] = h[5];
  w[59] = h[6];
  w[78] = (p[18] & 15) | (p[19] & 15) << 8 | 0x8000 | p[20] << 16 |
          p[21] << 24;
  send(chn, 2, NR_3D, w, n);
}

/* the daemon's other way between two steps, rounding towards v0 */
static uint32_t tz(const uint8_t *c, int manual, uint32_t m, uint32_t o,
                   struct step s) {
  uint32_t v0 = u8at(c, o + s.i0), v1 = u8at(c, o + s.i1);

  if (manual)
    return u8at(c, m);
  return v1 > v0 ? v0 + s.f * (v1 - v0) / 255 : v0 - s.f * (v0 - v1) / 255;
}

static uint32_t biased(uint32_t v, uint32_t bias) {
  return v + bias > 128 ? min_u(v + bias - 128, 255) : 0;
}

/* These make their block for a step into w; the length, or 0: none */
static uint32_t sharpen(const uint8_t *c, struct step s, uint32_t *w) {
  uint32_t mode = u32at(c, 0x3f4), p[15], bias = u8at(c, 0x3f8);

  if (mode == 2 || !u32at(c, 0x3f0))
    return 0;
  for (int i = 0; i < 15; i++)
    p[i] = tb(c, mode == 1, 0x4ba + i, 0x4c9 + 16 * i, s);
  p[8] = biased(p[8], bias);
  p[10] = biased(p[10], bias);
  p[11] = biased(p[11], bias);
  const uint32_t v[22] = {0,    p[9],  255,  p[8], p[2],        255,
                          p[3], 255,   p[0], p[1], p[6],        0x33,
                          p[7], 0x33,  p[4], p[5], 255 - p[10], 255 - p[11],
                          p[12], p[13], p[14], 1};

  memcpy(w + 1, v + 1, sizeof(v) - 4); /* word 0 is the channel */
  return 22;
}

static void luma_curves(uint32_t *w, uint32_t down_by, uint32_t up_by) {
  static const uint8_t up[16] = {0,  0,  1,  3,  5,  7,  11,  15,
                                 22, 30, 45, 60, 75, 90, 105, 119};
  static const uint8_t down[16] = {120, 119, 118, 116, 114, 112, 108, 105,
                                   97,  90,  75,  60,  45,  30,  15,  0};

  for (int i = 0; i < 16; i++) {
    w[8 + i] = (up[i] * (256 - up_by) + up_by * 255) >> 8;
    w[24 + i] = (down[i] * (256 - down_by) + down_by * 255) >> 8;
  }
}

static uint32_t luma(const uint8_t *c, struct step s, uint32_t *w) {
  uint32_t mode = u32at(c, 0xe80), p[5];

  /* +0xedc 1: the curves by hand */
  if (mode == 2 || !u32at(c, 0xe7c) || u32at(c, 0xedc) == 1)
    return 0;
  for (int i = 0; i < 5; i++)
    p[i] = tb(c, mode == 1, 0xe84 + i, 0xe89 + 16 * i, s);
  w[1] = 1;
  w[2] = w[3] = p[0];
  w[4] = 1;
  w[5] = p[1] + 255;
  w[6] = p[2]; /* 7: the program's buffer */
  luma_curves(w, p[3], p[4]);
  return 40;
}

static uint32_t bpu_6b(const uint8_t *c, struct step s, uint32_t *w) {
  uint32_t mode = u32at(c, 0x6e4), h;

  if (mode == 2)
    return 0;
  h = 512 - tb(c, mode == 1, 0x6e8, 0x6e9, s) * 512 / 255;
  w[1] = h | (h / 2) << 16;
  return 2;
}

static uint32_t bpu_75(const uint8_t *c, struct step s, uint32_t *w) {
  uint32_t mode = u32at(c, 0xd48), add = u8at(c, 0xd54), x, y, z, a, b;
  const int man = mode == 1;

  if (mode == 2 || !u32at(c, 0xd44))
    return 0;
  x = min_u(th(c, man, 0xd50, 0xd96, s), 4095);
  y = min_u(th(c, man, 0xd4c, 0xd56, s), 4095);
  z = min_u(th(c, man, 0xd4e, 0xd76, s), 4095);
  a = tb(c, man, 0xd52, 0xdb6, s) + add;
  b = tb(c, man, 0xd53, 0xdc6, s) + add;
  a = a > 128 ? min_u((a - 128) * 2, 511) : 0;
  b = b > 128 ? min_u((b - 128) * 2, 511) : 0;
  w[1] = x | x << 16;
  w[2] = y | z << 16;
  w[3] = a | b << 16;
  return 4;
}

/* the gamma's two ends: 0 as captured, 100 from the captured half-way */
static const uint16_t gamma0[128] = {
    0, 2, 4, 6, 8, 12, 16, 20, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104,
    112, 128, 144, 160, 176, 192, 208, 224, 240, 256, 272, 288, 304, 320,
    336, 352, 384, 416, 448, 480, 512, 544, 576, 608, 640, 672, 704, 736,
    768, 800, 832, 864, 896, 928, 960, 992, 1024, 1088, 1152, 1216, 1280,
    1344, 1408, 1472, 1536, 1600, 1664, 1728, 1792, 1856, 1920, 1984, 2048,
    2112, 2176, 2240, 2304, 2368, 2432, 2496, 2560, 2624, 2688, 2752, 2816,
    2880, 2944, 3008, 3072, 3136, 3200, 3264, 3328, 3392, 3456, 3520, 3584,
    3648, 3712, 3776, 3840, 3904, 3968, 4032, 4095, 4095, 4095, 4095, 4095,
    4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095,
    4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095};
static const uint16_t gamma100[128] = {
    0, 8, 16, 24, 32, 48, 64, 76, 86, 108, 128, 148, 170, 196, 228, 268,
    314, 362, 412, 462, 552, 630, 706, 780, 852, 922, 990, 1056, 1124, 1190,
    1256, 1324, 1392, 1458, 1518, 1604, 1696, 1782, 1866, 1944, 2020, 2092,
    2160, 2226, 2290, 2350, 2408, 2464, 2518, 2570, 2620, 2668, 2714, 2758,
    2802, 2842, 2922, 2994, 3062, 3126, 3186, 3242, 3294, 3344, 3390, 3434,
    3474, 3512, 3548, 3582, 3616, 3646, 3674, 3702, 3728, 3752, 3774, 3796,
    3816, 3836, 3854, 3872, 3888, 3904, 3918, 3932, 3946, 3958, 3970, 3982,
    3992, 4004, 4014, 4022, 4032, 4040, 4048, 4056, 4062, 4070, 4076, 4084,
    4090, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095,
    4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095, 4095,
    4095, 4095};

static uint32_t gamma_by_gain(const uint8_t *c, struct step s, uint32_t *w) {
  uint32_t mode = u32at(c, 0x754), v;

  /* +0x759: a preset of another kind */
  if (mode == 2 || !u32at(c, 0x750) || u8at(c, 0x759))
    return 0;
  v = tz(c, mode == 1, 0x75a, 0x75b, s) + u8at(c, 0x758);
  v = v > 50 ? min_u(v - 50, 100) : 0;
  for (int i = 0; i < 128; i++)
    w[2 + i] = min_u((gamma0[i] * (100 - v) + gamma100[i] * v) / 100, 4095);
  return 130;
}

/* The least the sharpening holds back its overshoot and undershoot, for a
 * sensor calibrated on a chart (awb.c); 0: as the tables have it */
static uint8_t halo[CHN];

void xmv200_nr_set_halo(uint32_t chn, uint8_t least) {
  if (chn < CHN)
    halo[chn] = least;
}

/* every channel runs the program of the first, whose context (first) it is
 * checked against */
static void by_gain(uint32_t chn, const uint8_t *c, const uint8_t *first,
                    struct step s, int k, uint32_t cmd,
                    uint32_t (*make)(const uint8_t *, struct step,
                                     uint32_t *)) {
  uint32_t w[WORDS], n, m;

  if (sent[chn][k].off || start(chn, cmd, w, &n, 2))
    return;
  if (!sent[chn][k].n) {
    m = make(first, step_of(100), w);
    if (m > n || (m && !same(chn, cmd, w, m))) {
      sent[chn][k].off = 1;
      return;
    }
  }
  if (make(c, s, w)) {
    if (cmd == SHARPEN && halo[chn])
      for (int i = 16; i < 18; i++)
        w[i] = w[i] > halo[chn] ? w[i] : halo[chn];
    send(chn, k, cmd, w, n);
  }
}

/* the tone mapping's strength and the last picture's highest value */
static void tone(uint32_t chn, const uint8_t *c, struct step s, int k,
                 uint32_t ctx, uint32_t cmd, uint32_t stat_cmd) {
  uint32_t w[WORDS], n, st[10] = {chn}, mode = u32at(c, ctx + 4);

  if (mode == 2 || !u32at(c, ctx) || start(chn, cmd, w, &n, 6) ||
      xmv200_isp_cmd(stat_cmd, st) < 0)
    return;
  w[1] = 1;
  w[2] = min_u(tz(c, mode == 1, ctx + 8, ctx + 9, s) + u8at(c, ctx + 25), 255);
  w[3] = st[1] ? min_u(st[1], TONE_STAT_MAX) : 1;
  send(chn, k, cmd, w, n);
}

void xmv200_nr_set_gain(uint32_t chn, const uint8_t *isp, const uint8_t *first,
                        uint32_t gain) {
  struct step s;

  if (chn >= CHN || !isp)
    return;
  if (!first)
    first = isp;
  s = step_of(gain);
  bayer(chn, isp, s);
  yc(chn, isp, s);
  temporal(chn, isp, s);
  by_gain(chn, isp, first, s, 3, SHARPEN, sharpen);
  by_gain(chn, isp, first, s, 4, LUMA_NR, luma);
  by_gain(chn, isp, first, s, 5, BPU_6B, bpu_6b);
  by_gain(chn, isp, first, s, 6, BPU_75, bpu_75);
  by_gain(chn, isp, first, s, 7, GAMMA, gamma_by_gain);
  tone(chn, isp, s, 8, 0x96c, TONE_BPU, TONE_BPU_STAT);
  tone(chn, isp, s, 9, 0x9d0, TONE_VPSS, TONE_VPSS_STAT);
}

/*
 * The XM535's ISP context (awb.c finds it): the same 16-step tables as the
 * XM530V200's, at other places and with other fields. Each entry is a field
 * of a block: its word and shift, the table's offset, and how the value goes
 * in. Solved from a recording of the vendor's daemon on an XM535D1 with two
 * SC2331: every block it sent, at gains of 1x to 64x, comes out word for
 * word.
 */
enum how {
  B,     /* byte table */
  H,     /* 16-bit table */
  H88,   /* 16-bit table, interpolated in 1/256ths */
  NEAR,  /* byte table, the nearer step's value as it is */
  EDGE,  /* byte table, v + min(v, 24), 1 at least */
  B255,  /* byte table, v + 255 */
};

struct field {
  uint8_t w, sh, how;
  uint16_t o;
};

static const struct field bayer35[] = {
    {1, 8, NEAR, 0x759}, {1, 16, B, 0x769}, {2, 0, H, 0x77a},  {2, 16, H, 0x79a}, {3, 0, H, 0x7ba},
    {3, 16, H, 0x7da}, {4, 0, H, 0x7fa},  {4, 16, H, 0x81a}, {5, 0, H, 0x83a},
    {5, 16, H, 0x85a}, {6, 0, H, 0x87a},
};
static const struct field yc35[] = {
    {2, 0, B, 0xd5f},  {3, 0, EDGE, 0xd5f}, {7, 0, B, 0xd6f},
    {10, 0, B, 0xd8f}, {11, 0, B, 0xd9f},   {12, 0, B, 0xdaf},
};
static const struct field temporal35[] = {
    {34, 0, B, 0xe1d},    {35, 0, EDGE, 0xe1d}, {36, 0, B, 0xe2d},
    {37, 0, B, 0xe3d},    {38, 0, B, 0xe4d},    {39, 0, B, 0xe5d},
    {40, 0, B, 0xe6d},    {41, 0, B, 0xe7d},    {42, 0, B, 0xe8d},
    {43, 0, B, 0xe9d},    {44, 0, B, 0xead},    {45, 0, B, 0xebd},
    {46, 0, B, 0xecd},    {47, 0, B, 0xedd},    {48, 0, B, 0xeed},
    {49, 0, B, 0xefd},    {50, 0, H88, 0xf8f},  {51, 0, H88, 0xfaf},
    {54, 0, H88, 0xfcf},  {55, 0, H88, 0xfef},  {52, 0, B, 0xf0d},    {53, 0, B, 0xf1d},
    {56, 0, B, 0xf2d},    {57, 0, B, 0xf3d},    {58, 0, H88, 0x100f},
    {59, 0, H88, 0x102f}, {60, 0, H88, 0x104f}, {79, 16, B, 0xf6d},
    {79, 24, B, 0xf7d},   {92, 0, B, 0x10be},   {92, 8, B, 0x10ce},
    {92, 16, B, 0x10de},  {92, 24, B, 0x10ee},  {93, 0, B, 0x106e},
    {93, 8, B, 0x10fe},   {93, 16, NEAR, 0x110e}, {93, 20, NEAR, 0x111e},
};
static const struct field sharpen35[] = {
    {1, 0, B, 0x576},  {2, 0, B, 0x586},  {3, 0, B, 0x596},  {4, 0, B, 0x5a6},
    {5, 0, B, 0x5b6},  {6, 0, B, 0x5c6},  {7, 0, B, 0x5d6},  {8, 0, B, 0x5e6},
    {9, 0, B, 0x5f6},  {10, 0, B, 0x606}, {11, 0, H, 0x616}, {12, 0, B, 0x636},
    {13, 0, B, 0x646}, {14, 0, H, 0x656}, {15, 0, H, 0x676}, {16, 0, H, 0x696},
    {17, 0, H, 0x6b6}, {18, 0, B, 0x6d6}, {19, 0, B, 0x6e6}, {21, 0, B, 0x6f6},
    {22, 0, H, 0x706},
};
static const struct field luma35[] = {
    {2, 0, B, 0x1209}, {3, 0, B, 0x1209}, {5, 0, B255, 0x1219},
    {6, 0, B, 0x1229},
};
#define LUMA35_DOWN 0x1239
#define LUMA35_UP 0x1249
#define TONE35_BPU 0xc88
#define TONE35_VPSS 0xcec
#define GAMMA35 0xacc
#define SATURATION35 0xa88 /* 0x49ea: 0..100, 512 = 100 */

/* 0x496b on the XM535, the raw picture's noise reduction in the BPU: not in
 * the context but built into the daemon by sensor. The block it starts
 * with, which the tunings hold, is all 0: off. */
static const uint8_t bpu35_sc2331[][16] = {
    {0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {0x30, 0x30, 0x30, 0x30, 0x3c, 0x50, 0x46, 0x46, 0x46},
    {0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x46, 0x46, 0x46},
    {0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x1e, 0x1e, 0x1e},
    {0x08, 0x08, 0x08, 0x08, 0x08, 0x08, 0x1e, 0x1e, 0x1e},
    {0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x08, 0x08, 0x08},
    {0x20, 0x20, 0x20, 0x30, 0x50, 0x70, 0x90, 0xc8, 0xc8, 0xc8, 0xc8, 0xc8,
     0xc8, 0xc8, 0xc8, 0xc8},
    {0x05, 0x05, 0x05, 0x05, 0x06, 0x07, 0x08, 0x09, 0x09, 0x09, 0x09, 0x09,
     0x09, 0x09, 0x09, 0x09},
};

static uint32_t strength35[CHN][2]; /* the tone mapping's, + 1 */
static uint32_t saturation35[CHN];   /* the last sent, + 1 */

static void put(const uint8_t *c, struct step s, uint32_t *w,
                const struct field *f, int n) {
  for (; n--; f++) {
    const uint8_t *t = c + f->o;
    uint32_t v, max = 0xff;

    if (f->how == H || f->how == H88) {
      uint32_t m = f->how == H88 ? 256 : 1;

      v = lerp(u16at(t, 2 * s.i0) * m, u16at(t, 2 * s.i1) * m, s.f);
      max = 0xffff;
    } else if (f->how == NEAR) {
      v = t[s.f < 128 ? s.i0 : s.i1];
      max = 0xf;
    } else {
      v = lerp(t[s.i0], t[s.i1], s.f);
      if (f->how == EDGE)
        v = v ? min_u(v + min_u(v, 24), 255) : 1;
      if (f->how == B255)
        v += 255, max = 0x1ff;
    }
    w[f->w] = (w[f->w] & ~(max << f->sh)) | (v & max) << f->sh;
  }
}

#define PUT(c, s, w, f) put(c, s, w, f, (int)(sizeof(f) / sizeof((f)[0])))

static uint32_t make_bayer35(const uint8_t *c, struct step s, uint32_t *w) {
  PUT(c, s, w, bayer35);
  return 7;
}

static uint32_t make_yc35(const uint8_t *c, struct step s, uint32_t *w) {
  PUT(c, s, w, yc35);
  w[13] = 15 - min_u(w[11] + w[12], 15);
  return 14;
}

static uint32_t make_temporal35(const uint8_t *c, struct step s, uint32_t *w) {
  PUT(c, s, w, temporal35);
  return 94;
}

static uint32_t make_sharpen35(const uint8_t *c, struct step s, uint32_t *w) {
  PUT(c, s, w, sharpen35);
  return 23;
}

static uint32_t make_luma35(const uint8_t *c, struct step s, uint32_t *w) {
  PUT(c, s, w, luma35);
  luma_curves(w, lerp(c[LUMA35_DOWN + s.i0], c[LUMA35_DOWN + s.i1], s.f),
              lerp(c[LUMA35_UP + s.i0], c[LUMA35_UP + s.i1], s.f));
  return 40;
}

static void bpu35(uint32_t chn, struct step s) {
  uint32_t w[WORDS], n, v[8];

  if (start(chn, BPU_6B, w, &n, 5))
    return;
  for (int i = 0; i < 8; i++)
    v[i] = lerp(bpu35_sc2331[i][s.i0], bpu35_sc2331[i][s.i1], s.f);
  v[0] = bpu35_sc2331[0][s.f < 128 ? s.i0 : s.i1];
  w[1] = 1 | v[0] << 8 | v[1] << 16 | v[2] << 24;
  w[2] = v[3] | v[4] << 8 | 0x5a << 16 | v[5] << 24;
  w[3] = 1 | v[1] << 8 | v[2] << 16 | v[6] << 24;
  w[4] = v[7] | 0x09 << 8 | 300 << 16;
  send(chn, 5, BPU_6B, w, n);
}

/* the gamma's two ends at strengths 0 and 100, the XM535's daemon's; the
 * block's last 24 points stay the program's */
static const uint16_t gamma35_0[104] = {
    0, 8, 16, 24, 32, 48, 64, 76, 87, 110, 134, 159, 185, 210, 234, 259,
    283, 308, 332, 355, 400, 441, 482, 521, 559, 596, 631, 666, 700, 733,
    766, 799, 831, 863, 895, 957, 1015, 1069, 1117, 1160, 1197, 1232, 1265,
    1296, 1325, 1353, 1379, 1405, 1429, 1453, 1477, 1501, 1525, 1549, 1574,
    1600, 1650, 1699, 1747, 1794, 1842, 1892, 1944, 2000, 2060, 2126, 2196,
    2268, 2341, 2413, 2483, 2550, 2614, 2679, 2743, 2808, 2873, 2936, 2999,
    3062, 3122, 3182, 3240, 3296, 3351, 3403, 3452, 3500, 3545, 3589, 3633,
    3676, 3718, 3758, 3798, 3836, 3873, 3909, 3944, 3977, 4009, 4039, 4068,
    4095};
static const uint16_t gamma35_100[104] = {
    0, 8, 16, 25, 34, 52, 70, 83, 95, 120, 148, 179, 210, 240, 268, 296,
    323, 350, 377, 402, 450, 493, 533, 571, 608, 644, 679, 714, 750, 786,
    822, 858, 894, 930, 965, 1036, 1105, 1172, 1237, 1300, 1360, 1419, 1477,
    1535, 1591, 1646, 1701, 1754, 1807, 1858, 1909, 1959, 2008, 2056, 2103,
    2150, 2240, 2328, 2413, 2496, 2576, 2653, 2728, 2800, 2870, 2939, 3007,
    3072, 3134, 3194, 3249, 3300, 3348, 3395, 3442, 3488, 3533, 3576, 3619,
    3659, 3698, 3734, 3769, 3801, 3830, 3856, 3879, 3900, 3918, 3936, 3954,
    3971, 3988, 4004, 4020, 4034, 4047, 4059, 4069, 4078, 4085, 4090, 4093,
    4095};

static uint32_t make_gamma35(const uint8_t *c, struct step s, uint32_t *w) {
  uint32_t v = tb(c, u32at(c, GAMMA35 + 4) == 1, GAMMA35 + 10, GAMMA35 + 11,
                  s) + u8at(c, GAMMA35 + 8);

  v = v > 50 ? min_u(v - 50, 100) : 0;
  for (int i = 0; i < 104; i++)
    w[2 + i] = (gamma35_0[i] * (100 - v) + gamma35_100[i] * v) / 100;
  return 130;
}

/* The SC2331's vendor tables at 1x and 2x, in daylight on an XM535D1, sharpen
 * the grain, draw bright outlines, and keep so much of the picture before
 * that the background shows through whatever moves over it. In percent of
 * the vendor's value by gain step:
 * - grain: the sharpening's third curve, 0x49f0 words 65..80 (image.c's);
 * - outline: 0x49e6 word 14;
 * - before: the temporal NR's 0x49dc words 58..60, the weight of the picture
 *   before (at 0 the whole picture turns soft).
 * Measured at 1x to 1.2x; from 4x on the vendor's. */
#define EASED(at_1x)                                                           \
  {at_1x, at_1x, 100, 100, 100, 100, 100, 100,                                 \
   100,   100,   100, 100, 100, 100, 100, 100}
static const uint8_t grain35[16] = EASED(70);
static const uint8_t outline35[16] = EASED(40);
static const uint8_t before35[16] = EASED(25);

static uint8_t curve35[CHN]; /* grain35's percent in force, 0 none */

/* Is it the tuning those were measured with? Its third curve starts at 144;
 * the frame-synced one's (sync2) is flat, 256, its outlines lower. */
static int measured35(uint32_t chn, const char *sensor) {
  uint32_t size;
  const uint8_t *b = xmv200_isp_image_block(chn, ISP_SHARPEN, &size);

  return sensor && !strcmp(sensor, "SC2331") && b && size >= 81 * 4 &&
         u32at(b, 65 * 4) == 144;
}

static uint32_t percent35(const uint8_t *t, struct step s) {
  return lerp(t[s.i0], t[s.i1], s.f);
}

static void ease35(uint32_t cmd, struct step s, uint32_t *w) {
  if (cmd == SHARPEN)
    w[14] = w[14] * percent35(outline35, s) / 100;
  else if (cmd == NR_3D)
    for (int i = 58; i <= 60; i++)
      w[i] = w[i] * percent35(before35, s) / 100;
}

/* the third curve is sent with the sharpness setting's strength */
static void grain_by_gain35(uint32_t chn, struct step s) {
  uint8_t was = curve35[chn], p = percent35(grain35, s);

  if (p == was)
    return;
  curve35[chn] = p;
  if (xmv200_image_sharpen(chn) < 0)
    curve35[chn] = was;
}

/* the sharpening block to send (0x49f0, size bytes), its curve eased */
void xmv200_nr_ease_sharpen(uint32_t chn, uint8_t *b, uint32_t size) {
  if (chn >= CHN || !curve35[chn] || size < 81 * 4)
    return;
  for (int i = 65; i <= 80; i++) {
    uint32_t v = u32at(b, i * 4) * curve35[chn] / 100;

    memcpy(b + i * 4, &v, 4);
  }
}

/* a block by its fields; off if at 1x they do not give the program's own */
static void
by_gain35(uint32_t chn, const uint8_t *c, const uint8_t *first, struct step s,
          int k, uint32_t cmd, uint32_t need, int ease,
          uint32_t (*make)(const uint8_t *, struct step, uint32_t *)) {
  uint32_t w[WORDS], n;

  if (sent[chn][k].off || start(chn, cmd, w, &n, need))
    return;
  if (!sent[chn][k].n) {
    make(first, step_of(100), w);
    if (!same(chn, cmd, w, need)) {
      sent[chn][k].off = 1;
      return;
    }
  }
  make(c, s, w);
  if (ease)
    ease35(cmd, s, w);
  if (cmd == NR_3D) {
    w[8] = 0; /* the buffers' reset: the program's first send only */
    /* the weights the daemon goes over to once it runs */
    for (int i = 67; i < 77; i++)
      w[i] = 2;
  }
  send(chn, k, cmd, w, n);
}

/* the colours weaker with the gain; the tunings hold the value for 1x */
static void saturate35(uint32_t chn, const uint8_t *c, struct step s) {
  const uint8_t *t = c + SATURATION35;
  uint32_t w[2] = {chn,
                   lerp(t[s.i0] * 512 / 100, t[s.i1] * 512 / 100, s.f)};

  if (saturation35[chn] != w[1] + 1 && xmv200_isp_cmd(ISP_SATURATION, w) >= 0)
    saturation35[chn] = w[1] + 1;
}

uint32_t xmv200_by_gain(const uint8_t t[16], uint32_t gain) {
  struct step s = step_of(gain);

  return lerp(t[s.i0], t[s.i1], s.f);
}

void xmv200_nr_set_gain_xm535(uint32_t chn, const uint8_t *isp,
                              const uint8_t *first, const char *sensor,
                              uint32_t gain) {
  struct step s = step_of(gain);

  if (chn >= CHN || !isp)
    return;

  const int ease = measured35(chn, sensor);

  if (ease)
    grain_by_gain35(chn, s);
  by_gain35(chn, isp, first, s, 0, NR_BAYER, 7, 0, make_bayer35);
  by_gain35(chn, isp, first, s, 1, NR_YC, 14, 0, make_yc35);
  by_gain35(chn, isp, first, s, 2, NR_3D, 94, ease, make_temporal35);
  by_gain35(chn, isp, first, s, 3, SHARPEN, 23, ease, make_sharpen35);
  by_gain35(chn, isp, first, s, 4, LUMA_NR, 40, 0, make_luma35);
  if (u32at(isp, GAMMA35) && u32at(isp, GAMMA35 + 4) != 2 &&
      !u8at(isp, GAMMA35 + 9))
    by_gain35(chn, isp, first, s, 7, GAMMA, 130, 0, make_gamma35);
  if (sensor && !strcmp(sensor, "SC2331"))
    bpu35(chn, s);
  saturate35(chn, isp, s);
  for (int i = 0; i < 2; i++) {
    uint32_t o = i ? TONE35_VPSS : TONE35_BPU;

    if (u32at(isp, o) && u32at(isp, o + 4) != 2)
      strength35[chn][i] =
          1 + tz(isp, u32at(isp, o + 4) == 1, o + 8, o + 9, s);
  }
}

/* The XM535's tone mapping: the strength by gain where its context is known,
 * and the level, which has to follow the picture in any case. The tunings
 * hold 0 there (captured before the first frame), and at 0 the BPU scales
 * the whole picture to black. */
static void level(uint32_t chn, int k, uint32_t cmd, uint32_t stat_cmd) {
  uint32_t w[WORDS], n, st[10] = {chn}, v = strength35[chn][k - 8];

  if (start(chn, cmd, w, &n, 6) || xmv200_isp_cmd(stat_cmd, st) < 0 || !st[1])
    return;
  if (v)
    w[2] = v - 1;
  w[3] = min_u(st[1], TONE_STAT_MAX);
  send(chn, k, cmd, w, n);
}

void xmv200_nr_levels(uint32_t chn) {
  if (chn >= CHN)
    return;
  level(chn, 8, TONE_BPU, TONE_BPU_STAT);
  level(chn, 9, TONE_VPSS, TONE_VPSS_STAT);
}

void xmv200_nr_reset(void) {
  memset(sent, 0, sizeof(sent));
  memset(curve35, 0, sizeof(curve35));
  memset(strength35, 0, sizeof(strength35));
  memset(saturation35, 0, sizeof(saturation35));
}
