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

static uint32_t luma(const uint8_t *c, struct step s, uint32_t *w) {
  static const uint8_t up[16] = {0,  0,  1,  3,  5,  7,  11,  15,
                                 22, 30, 45, 60, 75, 90, 105, 119};
  static const uint8_t down[16] = {120, 119, 118, 116, 114, 112, 108, 105,
                                   97,  90,  75,  60,  45,  30,  15,  0};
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
  for (int i = 0; i < 16; i++) {
    w[8 + i] = (up[i] * (256 - p[4]) + p[4] * 255) >> 8;
    w[24 + i] = (down[i] * (256 - p[3]) + p[3] * 255) >> 8;
  }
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

/* The XM535's ISP context is not read, so its tone mapping keeps the program's
 * strength; the level has to follow the picture all the same. The tunings
 * hold 0 there (captured before the first frame), and at 0 the BPU scales
 * the whole picture to black. */
static void level(uint32_t chn, int k, uint32_t cmd, uint32_t stat_cmd) {
  uint32_t w[WORDS], n, st[10] = {chn};

  if (start(chn, cmd, w, &n, 6) || xmv200_isp_cmd(stat_cmd, st) < 0 || !st[1])
    return;
  w[3] = min_u(st[1], TONE_STAT_MAX);
  send(chn, k, cmd, w, n);
}

void xmv200_nr_levels(uint32_t chn) {
  if (chn >= CHN)
    return;
  level(chn, 8, TONE_BPU, TONE_BPU_STAT);
  level(chn, 9, TONE_VPSS, TONE_VPSS_STAT);
}

void xmv200_nr_reset(void) { memset(sent, 0, sizeof(sent)); }
