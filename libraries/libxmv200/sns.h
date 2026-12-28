/* SPDX-License-Identifier: MIT */
/*
 * Sensor drivers: what the vendor's libsns (built into its isp daemon)
 * does to a sensor over I2C, per sensor, as functions libxmv200 calls. A
 * tuning (sns_tuning.h) still holds the ISP's side of a mode; where a
 * sensor has a driver, its init, frame rate, exposure, gain and flip come
 * from the driver instead of the tuning's recorded runs.
 *
 * Units are the vendor's: exposure in lines; analog gain as an index into
 * the sensor's coarse steps (1x, 2x, 4x, ...), from again_calc(); the
 * sensor's fine digital gain in 1/32 (0x20 = 1x), from dgain_calc().
 */
#ifndef XMV200_SNS_H
#define XMV200_SNS_H

#include <stdint.h>

#include "sns_tuning.h"

/* a sensor on a channel; the vendor's functions differ for channel 1 */
struct xmv200_sns_dev {
  int bus;      /* /dev/i2cN */
  uint8_t addr; /* 7-bit */
  uint32_t chn;
  int quiet; /* set up with its DVP outputs off: another lens has the input */
};

/* what the vendor's cmos_set_sns_attr gives a sensor: how it is wired and
 * the mode it runs */
struct xmv200_sns_attr {
  int dvp;      /* parallel, not MIPI */
  int one_lane; /* MIPI on one lane */
  int p720;     /* 1280x720, where the sensor has it */
  uint32_t fps;
  /* the product's attribute byte the vendor's inits also read (its record's
   * +0x20): 25 for some sensors' 25 fps table, 21, 100 ("car"), frame sync
   * bits on the XM535; 0 for none of these */
  uint32_t vmode;
  int hdr;   /* the two-frame HDR (WDR) mode */
  int sync;  /* frame-synced sensors (the XM535D1's: channel 0 the slave) */
  int lanes; /* MIPI lanes where a mode is for a count (2, 4); 0: any */
  /* 2-lane frame sync (the XM535D2's): a nibble per channel, 1 that
   * channel's sensor the master, 0 a slave (Isp.json SensorSync); and
   * SensorSyncMode, its low nibble the slaves' EFSYNC timing */
  uint32_t sync_roles, sync_cfg;
  /* DVP: a vertical flip moves the Bayer pattern a row, so the window
   * starts a line lower (measured on XM530V200's SC2336 and SC2336P) */
  int flip_row;
  /* any interface: a mirror moves the pattern a column and a vertical flip
   * a row, and the window follows by as much (MIS2009, as its vendor
   * driver does) */
  int turn_crop;
};

struct xmv200_sns_mode {
  const char *name;
  struct xmv200_sns_attr attr; /* what selects it (fps unused) */
  const struct xmv200_sns_reg *regs;
  int n;
  int n_runs; /* its tunings' sensor runs, where not the driver's */
};

/* the AE's limits in a mode, as the vendor's cmos_get_ae_default and
 * frame rate functions give them */
struct xmv200_sns_ae {
  uint32_t full_lines; /* the frame length (VTS) */
  /* the frame length the ISP is told (0x4908), where not full_lines: the
   * XM535s' 2-lane synced slaves report 1113, as the vendor's do */
  uint32_t isp_lines;
  uint32_t max_lines;  /* the longest exposure */
  uint32_t again_min, again_max; /* 1/32: 0x20 = 1x */
  uint32_t dgain_min, dgain_max;
};

/* what a tuning's sensor runs take: the mode, and the AE's start */
struct xmv200_sns_ctx {
  const struct xmv200_sns_mode *mode;
  struct xmv200_sns_attr attr; /* with the frame rate */
  uint32_t exp_lines;          /* the exposure the tuning starts from */
  struct xmv200_sns_ae *ae;    /* what the frame rate sets */
  uint32_t flip; /* how the lens is mounted, the layout's: 0x06 mirrored,
                  * 0x60 flipped */
};

struct xmv200_sns_drv {
  const char *name;
  /* the chip family whose libsns it is, the tunings' chip: "xm533",
   * "xm535" (XM535D1/D2), "xm535w1"; NULL: "xm530v200" */
  const char *family;
  const struct xmv200_sns_mode *modes;
  int n_modes;
  /* the mode's registers and what the vendor writes after them */
  void (*init)(const struct xmv200_sns_dev *d, const struct xmv200_sns_mode *m,
               const struct xmv200_sns_attr *a);
  void (*ae_default)(const struct xmv200_sns_attr *a, struct xmv200_sns_ae *ae);
  /* line length and frame length for fps; updates ae */
  void (*set_fps)(const struct xmv200_sns_dev *d,
                  const struct xmv200_sns_attr *a, uint32_t fps,
                  struct xmv200_sns_ae *ae);
  /* the longest frame length set_vts may be given for the slow shutter; 0:
   * none, set_vts does something else or has not been tried for it */
  uint32_t slow_vts;
  /* frame length alone (slow shutter) */
  void (*set_vts)(const struct xmv200_sns_dev *d, uint32_t vts,
                  struct xmv200_sns_ae *ae);
  void (*set_exposure)(const struct xmv200_sns_dev *d, uint32_t lines);
  /* HDR: the short frame's exposure, and its ratio to the long one's */
  void (*set_exposure_short)(const struct xmv200_sns_dev *d, uint32_t lines);
  uint32_t hdr_ratio;
  /* gain in 1/32 to what the sensor takes: the analog step's index and its
   * gain, the digital gain's register value and its gain */
  void (*again_calc)(uint32_t gain, uint32_t *idx, uint32_t *real);
  void (*dgain_calc)(uint32_t gain, uint32_t *reg, uint32_t *real);
  void (*set_gain)(const struct xmv200_sns_dev *d, uint32_t again_idx,
                   uint32_t dgain_reg);
  /* how many steps of the analog gain set_gain held back below again_idx
   * (each a doubling: the SC2336's temperature cap), 0 for none; NULL: it
   * writes what it is given */
  uint32_t (*again_held)(const struct xmv200_sns_dev *d, uint32_t again_idx);
  void (*set_flip)(const struct xmv200_sns_dev *d, int mirror, int flip);
  /* what set_flip left in the sensor, read back, for a mode whose window
   * follows it (flip_row, turn_crop); 0 if read. NULL: SmartSens' 0x3221 */
  int (*get_flip)(const struct xmv200_sns_dev *d, int *mirror, int *flip);
  /* sensors other than SmartSens: whether one answers at addr as this
   * sensor, as the vendor's libsns probes it, and the addresses it probes
   * (7-bit); the registry's chip ID if so, else 0 */
  uint32_t (*probe)(int bus, uint8_t addr);
  uint8_t probe_addr[2];
  /* a tuning's exp_lines is in exposure registers' units: lines <<
   * exp_shift (1: half lines) */
  int exp_shift;
  /* the tuning's sensor runs: how many the vendor's libsns makes, and
   * what each is (NULL: init, frame rate, the AE's start) */
  int n_runs; /* 0: 3 */
  /* or the runs as steps, one string a run: 'i' init, 'f' frame rate, 'a'
   * the AE's start, 'p' flip (the layout's); NULL: "i", "f", "a" */
  const char *const *steps;
  void (*run)(const struct xmv200_sns_dev *d, int n,
              const struct xmv200_sns_ctx *c);
  /* for "auto"'s look at the DVP pads: on, what the DVP mode needs after its
   * table, the outputs before the stream, so that its first frame is whole;
   * off, the stream and its outputs off. 0 if the sensor took it all.
   * NULL: SmartSens', nothing and 0x0100 = 0 */
  int (*dvp_out)(const struct xmv200_sns_dev *d, int on);
};

/* the driver for a sensor the registry names ("SC2336") on a chip family,
 * or NULL */
const struct xmv200_sns_drv *xmv200_sns_driver(const char *name,
                                               const char *family);
/* the driver's mode for attr, or the one whose registers a tuning's first
 * run holds; NULL if none */
const struct xmv200_sns_mode *
xmv200_sns_mode_for(const struct xmv200_sns_drv *drv,
                    const struct xmv200_sns_attr *a,
                    const struct xmv200_sns_tuning *t);

/* a sensor other than SmartSens at addr: the chip ID the registry has for
 * it (the driver's probe), else 0 */
uint32_t xmv200_sns_probe(int bus, uint8_t addr, const char *family);
/* an SOI (JX) sensor's ID as the vendor's libsns reads it: a soft reset
 * (0x12 = 0x80), then 0x0a << 8 | 0x0b; 0 if none answers */
uint32_t xmv200_sns_soi_id(int bus, uint8_t addr);
/* a chip ID in a pair of registers (high, low), with reg_bytes-wide
 * register addresses; 0 if the reads fail */
uint32_t xmv200_sns_id_pair(int bus, uint8_t addr, int reg_bytes, uint16_t hi,
                            uint16_t lo);
/* a MIS sensor's ID as the vendor's libsns reads it: 0x3006 = 1, 100 ms,
 * then 0x3000/0x3001, or 0x3004/0x3005 where those are neither 0x2008 nor
 * 0x1311 */
uint32_t xmv200_sns_mis_id(int bus, uint8_t addr);
/* the addresses those sensors are probed at on a family, n at most */
int xmv200_sns_probe_addrs(const char *family, uint8_t *addr, int n);

/* the driver and mode a tuning was captured with: name's, or the driver
 * with a mode of the same registers; NULL if there is none */
const struct xmv200_sns_mode *
xmv200_sns_find(const char *name, const struct xmv200_sns_tuning *t,
                const struct xmv200_sns_drv **drv);

/* the frame rate a tuning's frame-rate run was recorded at, found by
 * doing it without writing; fallback if no rate gives the same writes */
uint32_t xmv200_sns_capture_fps(const struct xmv200_sns_drv *drv,
                                const struct xmv200_sns_mode *m,
                                const struct xmv200_sns_tuning *t,
                                const struct xmv200_sns_dev *d,
                                uint32_t fallback);
/* while set, xmv200_i2c_write gives the writes to it instead of the bus */
extern void (*xmv200_i2c_divert)(uint32_t reg, uint32_t val);
/* a driver's wait for its sensor: none while the writes are diverted, as
 * nothing reaches it. A start does these runs for every tuning it looks
 * at, seconds of waits in all: use it in the drivers, not usleep(). */
void xmv200_sns_delay(uint32_t us);

/* the sensor runs a tuning of mode m has */
int xmv200_sns_n_runs(const struct xmv200_sns_drv *drv,
                      const struct xmv200_sns_mode *m);

/* the tuning's sensor run n, by the driver; the default: run 0 the mode's
 * init, run 1 the frame rate, run 2 the exposure the tuning starts from and
 * 1x gain */
void xmv200_sns_run(const struct xmv200_sns_drv *drv,
                    const struct xmv200_sns_dev *d, int n,
                    const struct xmv200_sns_ctx *c);
/* the runs most tunings of other sensors than SmartSens have: init, frame
 * rate, the AE's start, flip */
extern const char *const xmv200_sns_steps_ifap[4];
/* the same without the driver's run hook: its steps, or the default */
void xmv200_sns_run_steps(const struct xmv200_sns_drv *drv,
                          const struct xmv200_sns_dev *d, int n,
                          const struct xmv200_sns_ctx *c);
/* the steps of the default */
void xmv200_sns_init_step(const struct xmv200_sns_drv *drv,
                          const struct xmv200_sns_dev *d,
                          const struct xmv200_sns_ctx *c);
void xmv200_sns_fps_step(const struct xmv200_sns_drv *drv,
                         const struct xmv200_sns_dev *d,
                         const struct xmv200_sns_ctx *c);
void xmv200_sns_ae_step(const struct xmv200_sns_drv *drv,
                        const struct xmv200_sns_dev *d,
                        const struct xmv200_sns_ctx *c);

#endif
