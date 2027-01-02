/* SPDX-License-Identifier: MIT */
/* libxmv200 internals: how the pipeline is laid out for a board */
#ifndef XMV200_PRIV_H
#define XMV200_PRIV_H

#include "xmv200.h"
#include <stdint.h>

#include "sns.h"

struct xmv200_sns_tuning;

struct xmv200_isp_sensor {
  int bus;      /* /dev/i2cN */
  uint8_t addr; /* 7-bit */
  uint8_t flip; /* SmartSens 0x3221: 0x66 mirrors and flips */
};

/* one ISP channel: a sensor's capture, before VPSS (the capture size and
 * timing are the sensor mode's, in its tuning) */
struct xmv200_isp_chn {
  uint32_t chn;
  uint32_t mipi;                  /* XM530V200: the receiver a second
                                   * channel takes */
  uint32_t x0, y0;                /* the lens' crop in the sensor's output */
  uint32_t out_width, out_height; /* the picture VPSS makes of it */
  int ldc;                        /* lens distortion correction */
  /* XM535: the MIPI receiver (phy) the sensor is on, and the VI device the
   * channel is on with its index there (the X6E-WEQ's two sensors: phy 0
   * and 1, both on device 0) */
  uint32_t phy, vi_dev, vi_idx;
  uint32_t mipi_delay; /* the receiver's lane delay (0: the tuning's) */
  /* the channel's own sensor driver and mode, where they are not the
   * tuning's (a DVP sensor beside a MIPI one) */
  const struct xmv200_sns_mode *mode;
  const struct xmv200_sns_drv *drv;
  uint32_t fps; /* ... and the frame rate the tuning's program is for */
};

struct xmv200_isp_cfg {
  const struct xmv200_sns_tuning *tuning;
  int n_chn;
  struct xmv200_isp_chn chn[3];
  struct xmv200_isp_sensor sensor[3];
  /* the sensors' driver and its mode, or NULL: the tuning's recorded runs */
  const struct xmv200_sns_drv *drv;
  const struct xmv200_sns_mode *mode;
  struct xmv200_sns_attr attr; /* the mode's, and the frame rate */
};

/* What differs between the chip families' kernel modules and clocks, for
 * the same steps (the tuning's chip picks one). */
struct xmv200_chip {
  const char *name;
  const char *engine;   /* the H.265 engine (xmv200_venc_set_engine) */
  int sys_clocks;       /* the PLLs through sys.ko (0x40085301); 0x74 and
                         * 0x78 left to the module loader */
  int vi_window;        /* VICU windows through /dev/mem before isp.ko */
  int vi_sync2;         /* the receiver's sync timeouts at 0x430c and 0x4310 */
  int frame_answer;     /* every frame wait answered with 0x4964/0x4965 */
  int vi_mode;          /* VI +0x00 per channel from its VI device */
  int chn_attr_idx;     /* 0x4908 word 0: chn | vi_idx << 4 */
  uint32_t hevc_reset;  /* hevc.ko 0x40044806 */
  int vb_mode;          /* vb.ko 0x40044205 {1} before the pools */
  int isp_pool;         /* a VB pool for the ISP's output to VPSS */
  /* the BPU online (no ISP buffers, no ISP pool, the VPSS fed straight)
   * on a camera with this much RAM (MB) or less, where the sensor has a
   * tuning for that, as the vendor loads vi.ko there; 0: as the layout */
  uint32_t online_mb;
  int vb_count;         /* buffers per stream pool */
  int venc_v2;          /* 0x41044901 as the XM535's Sofia fills it */
  uint32_t rx, vicu;    /* VI's MIPI receiver and first VICU, from VI */
  uint32_t vi_ctrl;     /* VI's input select register, from VI */
  int vi_ctrl_chn;      /* ... and the channel after it (+0x18) */
  int comm_n;           /* 0x4962: the byte with the ISP count (0: none) */
  int comm_ib;          /* 0x4962 word 9: the BPU's raw buffers */
  int ib_per_vicu;      /* in the memory saver isp.ko keeps one raw buffer
                         * per VICU (two) and takes no other */
  /* no VPSS: VI (vi.ko) scales and queues the streams for VENC, in this
   * pixel format; no VENC configuration */
  int vi_scaler;
  uint32_t vi_format;
  /* XM232: vi_mu.ko, one capture path time-multiplexed between the
   * sensors, each with its outputs spliced into one picture per stream
   * and the main one handed to VENC online; the VICU registers of each
   * sensor's input every vicu_step from vicu; isp.ko started as its
   * vendor ISP does (0x495f, 0x4912 from the tuning, n_chn_enable
   * channels), its channel's capture by 0x4959 */
  int vi_mu;
  uint32_t vicu_step;
  int n_chn_enable;
  /* the sensors' clock before a probe, where nothing before the ISP starts
   * it: a PLL program (SYS offsets, as a tuning's) and the MCLK pads
   * (absolute addresses), each sensor's */
  const struct xmv200_reg *probe_pll;
  int n_probe_pll;
  const struct xmv200_reg *mclk_pads;
  int n_mclk_pads;
  /* the parallel (DVP) input's pads, for a sensor on it */
  const struct xmv200_reg *dvp_pads;
  int n_dvp_pads;
};
const struct xmv200_chip *xmv200_chip_of(const struct xmv200_sns_tuning *t);
/* the BPU a tuning was captured with (0x4962 word 2's low byte): 0 online,
 * 1 offline, 2 HDR (online too) */
int xmv200_tuning_bpu(const struct xmv200_sns_tuning *t);

/* What differs between chips of one family (the XM535D1 and D2 share
 * theirs): the tunings' family, the sensor drivers' (NULL: the family's),
 * and a multi-sensor layout's default sensor mode. */
struct xmv200_model {
  const char *name;       /* "xm535d2", ... */
  const char *family;     /* its tunings' */
  const char *sns_family; /* its libsns's own tables for modes, or NULL */
  int multi_sync, multi_lanes; /* several sensors: frame-synced on lanes */
  /* the MCLK pads, where the chips of a family differ in them (the
   * XM535s'): beside the chip's own mclk_pads */
  const struct xmv200_reg *mclk_pads;
  int n_mclk_pads;
  uint32_t mipi_in; /* the register with the MIPI inputs' enables, or 0 */
};
/* the chip's (NULL or unknown: the XM530V200's) */
const struct xmv200_model *xmv200_model_of(const char *chip);

int xmv200_isp_start(const struct xmv200_isp_cfg *cfg);
/* does the loaded open_vpss say its online store works */
int xmv200_online_store(void);
void xmv200_isp_stop(void);
/* an ISP another process left running, stopped; nothing if this one runs it */
void xmv200_isp_quiesce(void);
/* the digital gain (isp.ko 0x4964, 0x100 = 1x) the frame thread sends with
 * every frame, on the chips that answer each frame wait */
void xmv200_isp_set_dgain(uint32_t chn, uint32_t gain);
/* the white balance (0x4965 R, G, B) it sends with it, where AWB has none */
void xmv200_isp_set_wb(uint32_t chn, const uint32_t g[3]);

/* a sensor, for AE: its I2C, its ISP channel and where its picture is
 * (band of n_bands, top to bottom, in VENC channel stream) */
struct xmv200_ae_sensor {
  int bus;
  uint8_t addr;
  uint32_t isp_chn;
  uint32_t stream, band, n_bands;
};

/* a layout board's sensors, where[] by channel; handoff: the digital gain
 * goes to the frame thread (frame_answer) */
/* the longest exposure a channel's sensor driver allows for the frame rate
 * it set, or 0 */
uint32_t xmv200_isp_max_lines(uint32_t chn);
/* the AE limits a channel's sensor driver gave (cmos_get_ae_default and its
 * frame rate), or NULL without a driver */
const struct xmv200_sns_ae *xmv200_isp_sns_ae(uint32_t chn);
/* the frame length (lines) a channel's sensor driver set, or 0 */
uint32_t xmv200_isp_full_lines(uint32_t chn);
/* a channel's statistics (write() the channel, read() len bytes) on a
 * /dev/isp descriptor, serialised between AE and AWB; -1 on failure */
int xmv200_isp_stats(int fd, uint32_t chn, void *buf, size_t len);
/* an isp.ko command, the ISP running; -1 otherwise */
int xmv200_isp_cmd(uint32_t cmd, void *arg);
/* the running ISP's configuration, or NULL */
const struct xmv200_isp_cfg *xmv200_isp_running(void);
int xmv200_isp_flip_window(uint32_t c);
/* around a change of the running sensors' mirror and flip: the pictures it
 * spoils are those xmv200_isp_turning() (by their pts, in us; splice: of
 * several sensors) */
void xmv200_isp_turn_begin(void);
void xmv200_isp_turn_end(void);
int xmv200_isp_turning(uint64_t pts, int splice);
/* a running channel's sensor starts to send, and has begun its first frame:
 * the picture of that one, by its pts, is xmv200_isp_first() (sensors: the
 * picture's, a mask) */
void xmv200_isp_starting(uint32_t c);
void xmv200_isp_started(uint32_t c);
int xmv200_isp_first(uint64_t pts, uint32_t sensors);
/* channel c's sensor from now on, set up as at the start (its driver's
 * runs) but with its DVP outputs off; its AE held (xmv200_ae_hold) */
void xmv200_isp_set_sensor(uint32_t c, const struct xmv200_isp_sensor *s);
/* the gap between two of channel c's frames, waited for; -1: no frames come */
int xmv200_isp_wait_gap(uint32_t c);
/* n more frames of channel c begun; -1: they did not come in time */
int xmv200_isp_wait_frames(uint32_t c, uint32_t n);
/* AE leaves sensor c alone, once this returns; its sensor is at bus/addr
 * from now on, and gets the exposure it was left at, or the other's the
 * first time; AE goes on */
void xmv200_ae_hold(int c);
void xmv200_ae_move(int c, int bus, uint8_t addr);
void xmv200_ae_resume(int c);
/* held through a lens switch and a stop: by what else writes a sensor's
 * orientation */
void xmv200_lens_lock(void);
void xmv200_lens_unlock(void);
/* the orientation in force, given to channel c's sensor again */
int xmv200_image_reflip(uint32_t c);
/* motion's reference picture of a sensor forgotten: it is another lens */
void xmv200_md_forget(int sensor);
/* nr.c: noise reduction for the sensor's total gain (100 = 1x), from the
 * ISP context awb.c found in the page (first: channel 0's); and its blocks
 * forgotten */
void xmv200_nr_set_gain(uint32_t chn, const uint8_t *isp, const uint8_t *first,
                        uint32_t gain);
/* the least of 0x49e6's words 16 and 17, the hold on the sharpening's
 * overshoot and undershoot (255: none left); 0: the tables' */
void xmv200_nr_set_halo(uint32_t chn, uint8_t least);
void xmv200_nr_reset(void);
/* the same on the XM535, from its context; sensor for what is not in it */
void xmv200_nr_set_gain_xm535(uint32_t chn, const uint8_t *isp,
                              const uint8_t *first, const char *sensor,
                              uint32_t gain);
/* a sharpening block's (0x49f0) grain curve to a percentage of its own */
void xmv200_nr_ease_sharpen(uint8_t *b, uint32_t size, uint32_t percent);
/* a new frame on the XM535: the tone mapping's level from its histograms */
void xmv200_nr_levels(uint32_t chn);
/* a 16-step table of the daemon's (1x, 2x, 4x ..) at a gain, 100 = 1x */
uint32_t xmv200_by_gain(const uint8_t t[16], uint32_t gain);
/* the last of the image blocks (0x49de luma/chroma gains, 0x49df tone
 * curve, 0x49e4 hue, 0x49f0 sharpening) a channel's program sent, or NULL */
#define XMV200_IMG_BLOCKS 14
#define XMV200_IMG_MAX 0x220
const uint8_t *xmv200_isp_image_block(uint32_t chn, uint32_t cmd,
                                      uint32_t *size);
/* how many frame lengths a frame takes now (the slow shutter): 1.. */
uint32_t xmv200_ae_slow(void);
/* AE's anti-flicker: mains hz (50, 60), 0 off */
void xmv200_ae_set_flicker(int c, int hz);
/* the running layout's streams, for the covers: each stream's picture per
 * sensor (spliced top to bottom) and which sensors it has; vi: VI channel
 * n makes stream n (no VPSS) */
struct xmv200_geom {
  int n_sensors, n_streams, vi;
  struct {
    uint32_t width, height, sensors;
  } stream[XMV200_MAX_STREAMS];
};
/* 0, or -1 when no layout runs */
int xmv200_layout_geom(struct xmv200_geom *g);
/* md.c: a sensor's picture (its band of a frame) to compare; reset when a
 * layout starts */
void xmv200_md_sample(int sensor, const uint8_t *luma, uint32_t stride,
                      uint32_t width, uint32_t y0, uint32_t height);
void xmv200_md_reset(void);
/* md.c: blind detection's look at AE's 8x8 grid (8.8 brightness) */
void xmv200_bd_sample(int sensor, const uint32_t *grid8);
void xmv200_bd_reset(void);
/* mask.c: the masks forgotten (a layout started) */
void xmv200_mask_reset(void);
/* image.c: the 0x49de U/V gains again, AWB's chroma for the gain changed */
void xmv200_image_chroma(uint32_t chn);
/* the sharpening's grain curve to a percentage of the tuning's, sent with the
 * sharpness in force if it changed; reset: the program sends its own again */
void xmv200_image_grain(uint32_t chn, uint32_t percent);
void xmv200_image_grain_reset(void);
/* image.c: the controls back at the tuning's (a layout started) */
void xmv200_image_reset(void);
void xmv200_ae_init(const struct xmv200_isp_cfg *cfg,
                    const struct xmv200_ae_sensor *where, int handoff);
/* h264.c: H.264 on the Hantro H1 (venc.c drives it) */
struct h264enc;
struct xmv200_frame;
struct h264enc *xmv200_h264_create(uint32_t w, uint32_t h, uint32_t fps);
void xmv200_h264_destroy(struct h264enc *e);
void xmv200_h264_set_fps(struct h264enc *e, uint32_t fps);
/* Main profile (CABAC) from the next IDR, or back to Baseline */
void xmv200_h264_set_cabac(struct h264enc *e, int on);
/* its length, -1, or H264_OVERRAN: the output did not hold it */
#define H264_OVERRAN (-2)
int xmv200_h264_encode(struct h264enc *e, const struct xmv200_frame *f,
                       int idr, int qp, uint8_t *out, int cap);
/* venc.c: the XM232's encoder (jpeg.c's snapshots ride on its pictures) */
int xmv200_venc_xm232(void);
/* an IDR picture of f, with a JPEG of it (quantisers q, natural order) into
 * phys (room bytes); the scan's length, or -1 */
int xmv200_venc_jpeg232(struct xmv200_venc *v, const struct xmv200_frame *f,
                        const uint8_t q[2][64], uint32_t phys, uint32_t room);

/* tunings.c: the sensor tunings of every chip family loaded so far, from
 * its file (tunings_fmt.h): the registry's sensors, and the tunings taken
 * only beside a DVP sensor (board.c's dvp_pair). A family is loaded the
 * first time it is asked for; -1 if its file is missing or damaged. */
extern const struct xmv200_sns *xmv200_sns_tab;
extern int xmv200_sns_n;
extern const struct xmv200_sns *xmv200_sns_pairs;
extern int xmv200_sns_n_pairs;
int xmv200_tunings_load(const char *family);

#endif
