// SPDX-License-Identifier: MIT
/*
 * Image controls: what the vendor's isp daemon does for Sofia's colour,
 * sharpness, mirror/flip, day/night colour and anti-flicker settings, on the
 * same isp.ko blocks.
 *
 * Each control starts from the block the sensor's tuning last sent (its own
 * setting, 50 here) and scales it the daemon's way:
 * - 0x49de {chn, Y, U, V}: the luma and chroma gains, 0x100 = 1x. A value
 *   v of 0..100 is the gain v * 512 / 100 up to 50 (1x), then on to 0x3ff
 *   at 100 (camera_set_color's luma, and its saturation through the CSC).
 * - 0x49df {chn, 65 16-bit points}: the tone curve. The daemon makes it from
 *   one contrast value: at 50 the straight line i * 4; below, flatter about
 *   the middle; above, steeper, clipped at 0 and 255.
 * - 0x49e4: the hue word at +0x160, -256..255 (9 bits) for 0..100, after a
 *   65-entry table (+0x5c) whose neutral is 0x80.
 * - 0x49f0: the sharpening strength, byte 8; its curve is nr.c's by gain.
 * Mirror and flip go to the sensor (its driver's flip, or SmartSens 0x3221),
 * XORed with the layout's own flip. Anti-flicker is AE's (ae.c).
 */
#include <pthread.h>
#include <string.h>

#include "awb.h"
#include "sns.h"
#include "xmv200.h"
#include "xmv200_priv.h"

#define ISP_LUMA 0x49de
#define ISP_CURVE 0x49df
#define ISP_HUE 0x49e4
#define ISP_SHARPEN 0x49f0
#define HUE_SIZE 0x164
#define HUE_TABLE 0x5c
#define HUE_WORD 0x160

static const struct xmv200_image defaults = {50, 50, 50, 50, 50, 0, 0, 0, 0};
/* as last set, a sensor's each */
static struct xmv200_image cur[XMV200_MAX_SENSORS] = {
    {50, 50, 50, 50, 50, 0, 0, 0, 0},
    {50, 50, 50, 50, 50, 0, 0, 0, 0},
    {50, 50, 50, 50, 50, 0, 0, 0, 0}};
_Static_assert(XMV200_MAX_SENSORS == 3, "cur[] has every sensor's defaults");

/* The sharpening block has two senders: the setting (xmv200_image_set) and
 * AE's thread, by gain. What either last asked for is changed and sent under
 * the lock, so neither sends the other's old value. */
static pthread_mutex_t sharpen_lock = PTHREAD_MUTEX_INITIALIZER;
/* the sharpness in force */
static uint32_t strength[XMV200_MAX_SENSORS] = {50, 50, 50};
/* a channel's grain curve, percent; 0 its own */
static uint32_t grain[XMV200_MAX_SENSORS];

void xmv200_image_defaults(struct xmv200_image *im) { *im = defaults; }

void xmv200_image_get(struct xmv200_image *im) { *im = cur[0]; }

void xmv200_image_reset(void) {
  pthread_mutex_lock(&sharpen_lock);
  for (int c = 0; c < XMV200_MAX_SENSORS; c++) {
    cur[c] = defaults;
    strength[c] = defaults.sharpness;
    xmv200_ae_set_flicker(c, 0);
  }
  pthread_mutex_unlock(&sharpen_lock);
}

static uint32_t clamp100(uint32_t v) { return v > 100 ? 100 : v; }

/* 0..100 to a gain, 0x100 at 50 (the daemon's luma and saturation map) */
static uint32_t gain_of(uint32_t v) {
  uint32_t g;

  v = clamp100(v);
  g = v <= 50 ? (v << 9) / 100 : (v * 0x2ff - 0x95ce) / 50 + 0x100;
  return g > 0x3ff ? 0x3ff : g;
}

static uint32_t scale(uint32_t base, uint32_t gain, uint32_t max) {
  uint32_t v = (uint32_t)(((uint64_t)base * gain + 0x80) >> 8);

  return v > max ? max : v;
}

/* the daemon's tone curve for a contrast of c (0..100) */
static void contrast_curve(uint32_t c, uint16_t *pt) {
  c = clamp100(c);
  if (c < 50) {
    uint32_t d = 50 - c, acc = d * 0x200, step = (0x100 - 4 * d) * 4;
    int clip = 0;

    for (int i = 0; i < 65; i++, acc += step) {
      uint32_t v = clip ? 0xff : acc >> 8;

      if (v > 0xff) {
        v = 0xff;
        clip = 1;
      }
      pt[i] = v;
    }
  } else {
    uint32_t e = c - 50, div = 0x100 - 4 * e;
    uint32_t off = e * 0x20000 / div, step = 0x10000 / div * 4, x = 0;
    int clip = 0;

    for (int i = 0; i < 65; i++, x += step) {
      uint32_t v = clip ? 0xff : (x > off ? (x - off) >> 8 : 0);

      if (v > 0xff) {
        v = 0xff;
        clip = 1;
      }
      pt[i] = v;
    }
  }
}

static int send(uint32_t cmd, void *p) {
  return xmv200_isp_cmd(cmd, p) < 0 ? -1 : 0;
}

static int set_luma(uint32_t chn, const struct xmv200_image *im) {
  uint32_t size, w[4];
  const uint8_t *b = xmv200_isp_image_block(chn, ISP_LUMA, &size);

  if (!b || size < sizeof(w))
    return -1;
  memcpy(w, b, sizeof(w));
  w[0] = chn;
  w[1] = scale(w[1], gain_of(im->brightness), 0x3ff);
  /* the chroma: AWB's for the sensor's gain where it has it (the daemon's
   * saturation by gain), else the tuning's */
  uint32_t c = xmv200_awb_chroma(chn);

  if (c)
    w[2] = w[3] = c > 0x3ff ? 0x3ff : c;
  w[2] = im->mono ? 0 : scale(w[2], gain_of(im->saturation), 0x3ff);
  w[3] = im->mono ? 0 : scale(w[3], gain_of(im->saturation), 0x3ff);
  return send(ISP_LUMA, w);
}

void xmv200_image_chroma(uint32_t chn) {
  if (xmv200_isp_running() && chn < XMV200_MAX_SENSORS)
    set_luma(chn, &cur[chn]);
}

static int set_curve(uint32_t chn, const struct xmv200_image *im) {
  uint32_t size;
  const uint8_t *b = xmv200_isp_image_block(chn, ISP_CURVE, &size);
  uint8_t p[0x88];
  uint16_t pt[65];

  if (!b || size < 4 + sizeof(pt))
    return -1;
  memset(p, 0, sizeof(p));
  memcpy(p, b, size < sizeof(p) ? size : sizeof(p));
  memcpy(p, &chn, 4);
  if (im->contrast != 50) {
    contrast_curve(im->contrast, pt);
    memcpy(p + 4, pt, sizeof(pt));
  }
  return send(ISP_CURVE, p);
}

static int set_hue(uint32_t chn, const struct xmv200_image *im) {
  uint32_t size, h = clamp100(im->hue), word;
  const uint8_t *b = xmv200_isp_image_block(chn, ISP_HUE, &size);
  uint8_t p[HUE_SIZE];

  if (!b)
    return -1;
  if (size > sizeof(p))
    size = sizeof(p);
  memcpy(p, b, size);
  /* a block recorded short: the rest of the table neutral */
  for (uint32_t o = size < HUE_TABLE ? HUE_TABLE : (size + 3) & ~3u;
       o < HUE_WORD; o += 4) {
    uint32_t n = 0x80;

    memcpy(p + o, &n, 4);
  }
  memcpy(p, &chn, 4);
  word = (h <= 50 ? (h << 8) / 50 - 0x100 : (h - 50) * 0xff / 50) & 0x1ff;
  memcpy(p + HUE_WORD, &word, 4);
  return send(ISP_HUE, p);
}

/* with the lock held */
static int send_sharpen(uint32_t chn) {
  uint32_t size;
  const uint8_t *b = xmv200_isp_image_block(chn, ISP_SHARPEN, &size);
  uint8_t p[XMV200_IMG_MAX];
  uint32_t v;

  if (!b || size < 12)
    return -1;
  memcpy(p, b, size);
  memcpy(p, &chn, 4);
  v = b[8] * strength[chn] / 50;
  p[8] = v > 0xff ? 0xff : v;
  if (grain[chn])
    xmv200_nr_ease_sharpen(p, size, grain[chn]);
  return send(ISP_SHARPEN, p);
}

static int set_sharpen(uint32_t chn, const struct xmv200_image *im) {
  int r;

  pthread_mutex_lock(&sharpen_lock);
  strength[chn] = clamp100(im->sharpness);
  r = send_sharpen(chn);
  pthread_mutex_unlock(&sharpen_lock);
  return r;
}

void xmv200_image_grain(uint32_t chn, uint32_t percent) {
  if (chn >= sizeof(grain) / sizeof(grain[0]))
    return;
  pthread_mutex_lock(&sharpen_lock);
  if (grain[chn] != percent) {
    const uint32_t was = grain[chn];

    grain[chn] = percent;
    if (send_sharpen(chn))
      grain[chn] = was; /* tried again on the next frame */
  }
  pthread_mutex_unlock(&sharpen_lock);
}

void xmv200_image_grain_reset(void) {
  pthread_mutex_lock(&sharpen_lock);
  memset(grain, 0, sizeof(grain));
  pthread_mutex_unlock(&sharpen_lock);
}

static int set_flip(const struct xmv200_isp_cfg *cfg, uint32_t c,
                    const struct xmv200_image *im) {
  const struct xmv200_isp_sensor *s = &cfg->sensor[c];
  int mirror = !!(s->flip & 0x06) ^ !!im->mirror;
  int flip = !!(s->flip & 0x60) ^ !!im->flip;

  const struct xmv200_sns_drv *drv =
      cfg->chn[c].drv ? cfg->chn[c].drv : cfg->drv;
  int r = 0;

  if (drv && drv->set_flip) {
    struct xmv200_sns_dev d = {s->bus, s->addr, c};

    drv->set_flip(&d, mirror, flip);
  } else if (xmv200_i2c_write(s->bus, s->addr, 0x3221, 2,
                              (mirror ? 0x06 : 0) | (flip ? 0x60 : 0),
                              1) < 0) { /* SmartSens without a driver */
    r = -1;
  }
  return r | xmv200_isp_flip_window(c);
}

int xmv200_image_reflip(uint32_t c) {
  const struct xmv200_isp_cfg *cfg = xmv200_isp_running();

  return cfg && c < (uint32_t)cfg->n_chn ? set_flip(cfg, c, &cur[c]) : -1;
}

/* im for the sensors first .. end - 1 */
static int set_sensors(const struct xmv200_isp_cfg *cfg, int first, int end,
                       const struct xmv200_image *im) {
  int r = 0, turn = 0;

  /* a lens being changed takes the orientation in force (cur) */
  for (int c = first; c < end; c++)
    turn |= im->mirror != cur[c].mirror || im->flip != cur[c].flip;
  if (turn) {
    xmv200_lens_lock();
    xmv200_isp_turn_begin();
  }
  for (int c = first; c < end; c++) {
    const struct xmv200_image was = cur[c];

    if (im->brightness != was.brightness || im->saturation != was.saturation ||
        im->mono != was.mono)
      r |= set_luma(c, im);
    if (im->contrast != was.contrast)
      r |= set_curve(c, im);
    if (im->hue != was.hue)
      r |= set_hue(c, im);
    if (im->sharpness != was.sharpness)
      r |= set_sharpen(c, im);
    if (im->anti_flicker != was.anti_flicker)
      xmv200_ae_set_flicker(c, im->anti_flicker);
    const int turned = im->mirror != was.mirror || im->flip != was.flip;
    const int flip_r = turned ? set_flip(cfg, c, im) : 0;

    cur[c] = *im;
    /* an orientation not taken is tried again on the next call */
    if (flip_r) {
      cur[c].mirror = was.mirror;
      cur[c].flip = was.flip;
      r |= flip_r;
    }
  }
  if (turn) {
    xmv200_isp_turn_end();
    xmv200_lens_unlock();
  }
  return r;
}

int xmv200_image_set(const struct xmv200_image *im) {
  const struct xmv200_isp_cfg *cfg = xmv200_isp_running();

  return cfg ? set_sensors(cfg, 0, cfg->n_chn, im) : -1;
}

int xmv200_image_set_sensor(int c, const struct xmv200_image *im) {
  const struct xmv200_isp_cfg *cfg = xmv200_isp_running();

  return cfg && c >= 0 && c < cfg->n_chn ? set_sensors(cfg, c, c + 1, im) : -1;
}
