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
 *
 * Each block's mode word: 1 the manual fields, 2 none sent (the daemon
 * keeps it for its API), else the tables. The tunings were captured at 1x:
 * at that gain these give the program's blocks word for word. Without them
 * a camera at night ran its 1x NR at gains of 100x and more, a picture of
 * sensor noise (OpenIPC/majestic#466).
 */
#include <string.h>

#include "xmv200.h"
#include "xmv200_priv.h"

#define CHN 3
#define NR_BAYER 0x4968
#define NR_YC 0x49db
#define NR_3D 0x49dc
#define WORDS (XMV200_IMG_MAX / 4)

static struct {
  uint32_t w[WORDS];
  uint32_t n;
} sent[CHN][3];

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

void xmv200_nr_set_gain(uint32_t chn, const uint8_t *isp, uint32_t gain) {
  struct step s;

  if (chn >= CHN || !isp)
    return;
  s = step_of(gain);
  bayer(chn, isp, s);
  yc(chn, isp, s);
  temporal(chn, isp, s);
}

void xmv200_nr_reset(void) { memset(sent, 0, sizeof(sent)); }
