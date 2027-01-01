// SPDX-License-Identifier: MIT
/*
 * Boards: how sensors, VPSS and VENC are laid out, and the start-up the
 * vendor userspace does for it, in its order:
 *
 *   MMZ reset, VPSS/RGN init, HEVC reset, VB pools
 *   VPSS groups (bound to the ISP), their channels, the splice, VENC binds
 *   venc.ko channels
 *   sensor clocks, ISP reset, ISP clocks, sensor reset, MIPI receiver
 *   the ISP (isp.c)
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "awb.h"
#include "sns_tuning.h"
#include "xmv200.h"
#include "xmv200_priv.h"


#define SYS 0x20000000
#define VI 0x30000000
#define MIPI_DELAY 0x30004010 /* the first receiver's lane delays */
/* the tallest picture the BPU runs offline in little RAM */
#define OFFLINE_MAX_HEIGHT 1088
/* a VB buffer this big (an 8 MP picture, 12 MB; 5 MP is 7 MB) is one of two:
 * three of each, for the stream and the ISP output, would not fit MMZ */
#define VB_BIG 0x800000
/* the largest picture an online stream gets a third buffer for (1080p's
 * 3 MB is in; 5 MP's three would not fit 64 MB beside its ISP's) */
#define ONLINE_THIRD 0x400000

/* the ISP's PLL, as the mode's program writes it: through /dev/mem with the
 * clock block unlocked and a wait after each control write (0x10), or
 * through sys.ko (0x40085301 {register, value}), then reading 0x10 back
 * (0x40085302) */
static void isp_pll(const struct xmv200_chip *chip, int fd_sys,
                    const struct xmv200_reg *p, int n) {
  if (chip->sys_clocks) {
    uint32_t a[2];

    for (int i = 0; i < n; i++) {
      a[0] = p[i].addr;
      a[1] = p[i].val;
      if (ioctl(fd_sys, 0x40085301, a) < 0)
        fprintf(stderr, "libxmv200: clock register 0x%x not written: %s\n",
                (unsigned)p[i].addr, strerror(errno));
    }
    a[0] = 0x10;
    a[1] = 0;
    ioctl(fd_sys, 0x40085302, a);
    return;
  }
  xmv200_reg_write(SYS, 1);
  for (int i = 0; i < n; i++) {
    xmv200_reg_write(SYS + p[i].addr, p[i].val);
    if (p[i].addr == 0x10)
      usleep(10000);
  }
  xmv200_reg_write(SYS, 0);
  if (chip->isp_pool) /* XM530V200 */
    xmv200_reg_write(SYS + 0x50490, 1);
}

struct board {
  const char *name;
  struct xmv200_isp_cfg isp;
  /* the encoded streams: VPSS channel n of the groups in groups goes to
   * VENC channel n, spliced top to bottom when there are several (without
   * VPSS, VI channel n scales the ISP's picture for it) */
  int n_streams;
  struct {
    uint32_t width, height; /* per group */
    uint32_t stream_buf;
    uint32_t groups; /* mask */
  } stream[XMV200_MAX_STREAMS];
  uint32_t fps;
  const char *sensor; /* the MIPI sensors' model, as probed or named */
  uint32_t no_alt; /* the channels whose other lens (alt_addr) is not there */
};

/* the boards there are layouts for */
static const struct {
  const char *name;
  struct xmv200_layout l;
} boards[] = {
    {
        /* XM530V200 X6C-WEQ: two SC2336 one above the other, spliced into
         * one 2304x2592 picture */
        "x6c-weq",
        {.chip = "xm530v200",
         .n_sensors = 2,
         .sensor = {{"SC2336", 0, 0x30, 0x00, 1, 0, 2304, 1296, .ldc = 1},
                    {"SC2336", 0, 0x32, 0x66, 3, 3, 2304, 1296, .vi_idx = 1,
                     .mipi = 1}},
         .n_streams = 2,
         .stream = {{2304, 1296, 3}, {640, 360, 3}},
         .fps = 12},
    },
    {
        /* XM530V200 X2-WQ2 (dual-lens zoom): the wide lens' SC2336 alone,
         * 1080p and 360p */
        "x2-wq2",
        {.chip = "xm530v200",
         .n_sensors = 1,
         .sensor = {{"SC2336", 0, 0x30, 0x00, 1, 0, 1920, 1080}},
         .n_streams = 2,
         .stream = {{1920, 1080, 1}, {640, 360, 1}},
         .fps = 12},
    },
    {
        /* XM530V200 (XM550V200) X2-WQ2, both lenses: the wide lens' SC2336
         * on MIPI, two lanes, and the zoom lens' on the DVP input (VI
         * input 1), as its vendor ISP sets them up (firmware V5.00.R02,
         * Isp.json DrvCapability 0x10); spliced into 1920x2160 and
         * 640x720 */
        "x2-wq2-dual",
        {.chip = "xm530v200",
         .n_sensors = 2,
         .sensor = {{"SC2336", 0, 0x30, 0x00, 1, 0, 1920, 1080},
                    {"SC2336", 0, 0x32, 0x00, 1, 0, 1920, 1080, .vi_idx = 1,
                     .mipi = 1, .dvp = 1}},
         .n_streams = 2,
         .stream = {{1920, 1080, 3}, {640, 360, 3}},
         .fps = 12},
    },
    {
        /* The X2-WQ2's two lenses as two cameras: the same sensors as
         * x2-wq2-dual, each in its own 1920x1080 and 640x360 streams (the
         * wide lens' streams 0 and 1, the zoom lens' 2 and 3). What "auto"
         * gives when the second SC2336 drives the DVP input. */
        "x2-wq2-pair",
        {.chip = "xm530v200",
         .n_sensors = 2,
         .sensor = {{"SC2336", 0, 0x30, 0x00, 1, 0, 1920, 1080},
                    {"SC2336", 0, 0x32, 0x00, 1, 0, 1920, 1080, .vi_idx = 1,
                     .mipi = 1, .dvp = 1}},
         .n_streams = 4,
         .stream = {{1920, 1080, 1}, {640, 360, 1}, {1920, 1080, 2},
                    {640, 360, 2}},
         .fps = 12},
    },
    {
        /* XM530V200 IPG-X6C-WEQ with an SC2336P on one MIPI lane and an
         * SC2336P on DVP, the DVP lens mounted turned (OpenIPC/majestic#466):
         * as x2-wq2-pair, two cameras. What "auto" gives for that pair. */
        "x6c-weq-dvp",
        {.chip = "xm530v200",
         .n_sensors = 2,
         .sensor = {{"SC2336P", 0, 0x30, 0x00, 1, 0, 1920, 1080},
                    {"SC2336P", 0, 0x32, 0x66, 1, 0, 1920, 1080, .vi_idx = 1,
                     .mipi = 1, .dvp = 1}},
         .n_streams = 4,
         .stream = {{1920, 1080, 1}, {640, 360, 1}, {1920, 1080, 2},
                    {640, 360, 2}},
         .fps = 12},
    },
    {
        /* The same with two SC2331 (OpenIPC/openxiongmai#177): the X6C-WEQ's
         * firmware starts the DVP lens' window 12 lines down, for this
         * sensor and not for the SC2336s. The lane delay is what that
         * camera's own firmware sets (the X6C-WEQ's leaves 0): without it
         * the receiver's status changed in 37 to 55 of 100 frames there,
         * and the MIPI lens' picture had coloured speckle. What "auto"
         * gives for that pair. */
        "x6c-weq-dvp-sc2331",
        {.chip = "xm530v200",
         .n_sensors = 2,
         .sensor = {{"SC2331", 0, 0x30, 0x00, 1, 0, 1920, 1080,
                     .mipi_delay = 0x32},
                    {"SC2331", 0, 0x32, 0x66, 1, 12, 1920, 1080, .vi_idx = 1,
                     .mipi = 1, .dvp = 1}},
         .n_streams = 4,
         .stream = {{1920, 1080, 1}, {640, 360, 1}, {1920, 1080, 2},
                    {640, 360, 2}},
         .fps = 12},
    },
    {
        /* XM530V200 IPG-X6-WEQ2 (OpenIPC/majestic#496): three MIS2009, the
         * fixed lens on two MIPI lanes and the moving head's two on the one
         * DVP input, at 0-31 and 1-30. One of those can send at a time:
         * this is the one at 1-30; the start silences the other
         * (dvp_quiet), and xmv200_sensor_switch changes to it. Both of the
         * head's lenses are mounted turned: the vendor's firmware leaves
         * their 0x3007 at 0, and sets the fixed one's to 3. Two cameras, as
         * x2-wq2-pair. What "auto" gives for it. */
        "x6-weq2",
        {.chip = "xm530v200",
         .n_sensors = 2,
         .sensor = {{"MIS2009", 0, 0x30, 0x00, 1, 0, 1920, 1080},
                    {"MIS2009", 1, 0x30, 0x66, 1, 0, 1920, 1080, .vi_idx = 1,
                     .mipi = 1, .dvp = 1, .alt_bus = 0,
                     .alt_addr = 0x31, .alt_flip = 0x66}},
         .n_streams = 4,
         .stream = {{1920, 1080, 1}, {640, 360, 1}, {1920, 1080, 2},
                    {640, 360, 2}},
         .fps = 12},
    },
    {
        /* XM535D1 X6E-WEQ: two sensors on their own receivers, spliced top
         * to bottom into 1920x2160, plus 640x720. Probed, as the vendor's
         * ISP does: a board has been seen with SC2331s, whose registers are
         * not the SC2336's. The second lens is mounted turned: the vendor's
         * turns only the first (OpenIPC/firmware#3376) */
        "x6e-weq",
        {.chip = "xm535d1",
         .n_sensors = 2,
         .sensor = {{NULL, 0, 0x30, 0x00, 1, 0, 1920, 1080},
                    {NULL, 0, 0x32, 0x66, 1, 0, 1920, 1080, .phy = 1,
                     .vi_idx = 1}},
         .n_streams = 2,
         .stream = {{1920, 1080, 3}, {640, 360, 3}},
         .fps = 12},
    },
    {
        /* XM535D2 X9-WE2Q: three SC2336, each its own picture, 1080p and
         * 360p. Two share receiver 0 and VI device 0 (on bus 2); the third,
         * camera 0, is on receiver 1 and VI device 1 (bus 0). VENC 2n and
         * 2n + 1 are camera n's */
        "x9-we2q",
        {.chip = "xm535d2",
         .n_sensors = 3,
         /* frame-synced on two lanes, as its Isp.json (FunExt 0x19,
          * SensorSync 0x100: the third the master, SensorSyncMode 0x11) */
         .sensor = {{"SC2336", 2, 0x30, 0x00, 1, 0, 1920, 1080, .sync = 1,
                     .lanes = 2},
                    {"SC2336", 2, 0x32, 0x00, 1, 0, 1920, 1080, .vi_idx = 1,
                     .sync = 1, .lanes = 2},
                    {"SC2336", 0, 0x30, 0x00, 1, 0, 1920, 1080, .phy = 1,
                     .vi_dev = 1, .sync = 1, .lanes = 2, .sync_master = 1}},
         .n_streams = 6,
         .stream = {{1920, 1080, 4},
                    {640, 360, 4},
                    {1920, 1080, 2},
                    {640, 360, 2},
                    {1920, 1080, 1},
                    {640, 360, 1}},
         .fps = 12},
    },
    {
        /* XM535W1 X2W-WNG: one SC1346 (720p); VI makes 720p and 800x448 */
        "x2w-wng",
        {.chip = "xm535w1",
         .n_sensors = 1,
         .sensor = {{"SC1346", 0, 0x30, 0x00, 1, 0, 1280, 720}},
         .n_streams = 2,
         .stream = {{1280, 720, 1}, {800, 448, 1}},
         .fps = 12},
    },
    {
        /* XM232 X6S-WEQ-H: two SC2336 taking turns on one capture path
         * (vi_mu.ko mode 3), each on its own receiver, spliced top to
         * bottom into 1920x2160, plus 640x720 */
        "x6s-weq-h",
        {.chip = "xm232",
         .n_sensors = 2,
         .sensor = {{"SC2336", 0, 0x30, 0x00, 1, 0, 1920, 1080},
                    {"SC2336", 0, 0x32, 0x00, 1, 0, 1920, 1080, .phy = 1}},
         .n_streams = 2,
         .stream = {{1920, 1080, 3}, {640, 360, 3}},
         .fps = 12},
    },
    {
        /* XM533 X3-WQ-B: one SC2337P; VI makes 2304x1296 and 800x448 */
        "x3-wq-b",
        {.chip = "xm533",
         .n_sensors = 1,
         .sensor = {{"SC2337P", 0, 0x30, 0x00, 1, 0, 1920, 1086}},
         .n_streams = 2,
         .stream = {{2304, 1296, 1}, {800, 448, 1}},
         .fps = 12},
    },
};

static int popcount(uint32_t m) {
  int n = 0;

  for (; m; m >>= 1)
    n += m & 1;
  return n;
}

/* vpss.ko: one 128-byte record, {grp, chn, -, -, fields from +0x10} */
struct vpss_rec {
  uint32_t grp, chn, rsvd[2];
  uint32_t f[28];
};

#define VPSS_INIT 0x5000
#define VPSS_CREATE_GRP 0x40805001
#define VPSS_START_GRP 0x40045008
#define VPSS_STOP_GRP 0x40045009
#define VPSS_DESTROY_ALL 0x5010
#define VPSS_SET_CHN_ATTR 0x40805004
#define VPSS_ENABLE_CHN 0x40805006
#define VPSS_SET_SPLICE 0x40805012
#define VPSS_BIND 0x4080500a

#define MOD_VPSS 8
#define MOD_VENC 7
#define MOD_VI 0x10

/* vi.ko (no VPSS): its channels scale the ISP's output; 80-byte records
 * {-, chn, ...} */
#define VI_INIT 0x5600
#define VI_SET_CHN_ATTR 0x40505602 /* +0x10: x, y, in w, h, format, out w,
                                    * h, -, -, source fps, fps */
#define VI_ENABLE_CHN 0x40045603   /* {chn} */
#define VI_DISABLE_CHN 0x40045604  /* {chn} */
#define VI_BIND 0x40505605         /* +0x10: {module, device, channel} */

/* sys.ko keeps the whole bind table: {src{mod,dev,chn}, dst{mod,dev,chn}} */
static uint32_t binds[64][6];

static int sys_bind(int fd, uint32_t src_mod, uint32_t src_dev,
                    uint32_t src_chn, uint32_t dst_mod, uint32_t dst_dev,
                    uint32_t dst_chn) {
  for (int i = 0; i < 64; i++)
    if (!binds[i][0]) {
      uint32_t e[6] = {src_mod, src_dev, src_chn, dst_mod, dst_dev, dst_chn};

      memcpy(binds[i], e, sizeof(e));
      return ioctl(fd, 0x400c5300, binds);
    }
  return -1;
}

static int vpss(int fd, uint32_t cmd, uint32_t grp, uint32_t chn,
                const uint32_t *f, int n) {
  struct vpss_rec r;

  memset(&r, 0, sizeof(r));
  r.grp = grp;
  r.chn = chn;
  if (n)
    memcpy(r.f, f, n * 4);
  if (ioctl(fd, cmd, &r) < 0) {
    fprintf(stderr, "libxmv200: vpss %#x grp %u chn %u failed\n", cmd, grp,
            chn);
    return -1;
  }
  return 0;
}

static int open_dev(const char *path) {
  int fd = open(path, O_RDWR);

  if (fd < 0)
    fprintf(stderr, "libxmv200: %s: no device\n", path);
  return fd;
}

/* the running chip, from the kernel's machine name */
const char *xmv200_chip_name(void) {
  static char name[32];
  char line[128];
  FILE *f;

  if (name[0])
    return name;
  f = fopen("/proc/cpuinfo", "r");
  while (f && fgets(line, sizeof(line), f)) {
    /* "xm530v200", "xm533", "xm535d1"..., "xm232" */
    char *m = strstr(line, "xm5") ? strstr(line, "xm5") : strstr(line, "xm2");

    if (strncmp(line, "Hardware", 8) || !m)
      continue;
    for (int i = 0; i < (int)sizeof(name) - 1 && m[i] > ' '; i++)
      name[i] = m[i];
    break;
  }
  if (f)
    fclose(f);
  return name[0] ? name : NULL;
}

/* the tuning family of a chip: the XM535D1 and D2 share theirs (an unknown
 * chip its own name) */
static const char *family_of(const char *chip) {
  const struct xmv200_model *m = xmv200_model_of(chip);
  const char *family = chip && strcmp(m->name, chip) ? chip : m->family;

  /* its tunings, the first time (tunings.c says what is missing) */
  xmv200_tunings_load(family);
  return family;
}

/* Tunings captured with a DVP sensor beside the MIPI one: the MIPI
 * receiver is set up for it (0x30004000), so a layout takes one only with a
 * sensor marked dvp, and nothing else does (they are not in the registry
 * the probe and the named sensors look in, but the tunings file's pairs). */
static const struct xmv200_sns *dvp_pair(const char *name, const char *family) {
  for (int i = 0; i < xmv200_sns_n_pairs; i++)
    if (!strcasecmp(xmv200_sns_pairs[i].name, name) &&
        !strcmp(xmv200_sns_pairs[i].tuning->chip, family))
      return &xmv200_sns_pairs[i];
  return NULL;
}

/* The MIPI lanes a tuning's receiver is set up for (0x30004008: 0x...44 on
 * one, 0x...48 on two, in the SC2336 and SC2336P tunings), 0 where it does
 * not say */
static int tuning_lanes(const struct xmv200_sns_tuning *t) {
  for (int i = 0; i < t->n_mipi; i++)
    if (t->mipi[i].addr == 0x30004008)
      switch (t->mipi[i].val & 0xc) {
      case 0x4:
        return 1;
      case 0x8:
        return 2;
      }
  return 0;
}

static const struct xmv200_sns *sensor_named(const char *name,
                                             const char *family) {
  for (int i = 0; i < xmv200_sns_n; i++)
    if (!strcasecmp(xmv200_sns_tab[i].name, name) &&
        !strcmp(xmv200_sns_tab[i].tuning->chip, family))
      return &xmv200_sns_tab[i];
  return NULL;
}

/*
 * Probing: a SmartSens sensor's chip ID at 0x3107/0x3108, and the tuning
 * for it on this chip family.
 */
static int chip_id(int bus, uint8_t addr, uint32_t *id) {
  uint32_t hi, lo;

  if (xmv200_i2c_read(bus, addr, 0x3107, 2, &hi, 1) ||
      xmv200_i2c_read(bus, addr, 0x3108, 2, &lo, 1))
    return -1;
  *id = (hi & 0xff) << 8 | (lo & 0xff);
  return 0;
}

/* a mode's MIPI lanes: 0 DVP, 1, else the mode's count (2 where it does
 * not say) */
static int mode_lanes(const struct xmv200_sns_mode *m) {
  if (m->attr.dvp)
    return 0;
  if (m->attr.one_lane)
    return 1;
  return m->attr.lanes ? m->attr.lanes : 2;
}

/* is a tuning in the mode the layout asks for */
static int mode_fits(const struct xmv200_sns *sn,
                     const struct xmv200_layout_sensor *ls) {
  const struct xmv200_sns_drv *drv;
  const struct xmv200_sns_mode *m;

  if (!ls->hdr && !ls->sync && !ls->lanes)
    return 1;
  if (!(m = xmv200_sns_find(sn->name, sn->tuning, &drv)))
    return 0;
  return (!ls->hdr || (ls->hdr > 0) == !!m->attr.hdr) &&
         (!ls->sync || (ls->sync > 0) == !!m->attr.sync) &&
         (!ls->lanes || mode_lanes(m) == ls->lanes);
}

/* sn's sensor on its family in the layout's mode: the first tuning that
 * is, or NULL. online 1 or 0: the first with the BPU online (0x4962 mode 0)
 * or not, if there is one; -1: either. */
static const struct xmv200_sns *in_mode(const struct xmv200_sns *sn,
                                        const struct xmv200_layout_sensor *ls,
                                        int online) {
  const struct xmv200_sns *any = NULL;

  for (int i = 0; sn && i < xmv200_sns_n; i++)
    if (!strcasecmp(xmv200_sns_tab[i].name, sn->name) &&
        !strcmp(xmv200_sns_tab[i].tuning->chip, sn->tuning->chip) &&
        mode_fits(&xmv200_sns_tab[i], ls)) {
      if (online < 0 ||
          (xmv200_tuning_bpu(xmv200_sns_tab[i].tuning) == 0) == online)
        return &xmv200_sns_tab[i];
      if (!any)
        any = &xmv200_sns_tab[i];
    }
  return any;
}

/* Whether the BPU runs online: on a chip that does so with little RAM
 * (chip.c online_mb), as much as the camera has; -1 elsewhere. Only where
 * the online store can make the layout's streams: one sensor (it takes VPSS
 * group 0 alone, unspliced), no stream larger than its picture (it only
 * scales down), and open_isp with open_vpss (vpss_isp_online) loaded. An
 * open_vpss without a working online store (firmware older than the
 * streamer) lets no picture through: what fits offline stays there. */
static int bpu_online(const struct xmv200_sns *sn,
                      const struct xmv200_layout *l) {
  const struct xmv200_chip *cp = xmv200_chip_of(sn->tuning);
  const struct xmv200_layout_sensor *ls = &l->sensor[0];
  uint32_t ram = cp->online_mb ? xmv200_ram_mb() : 0;
  uint32_t w = ls->width ? ls->width : sn->tuning->width & ~0xfu;
  uint32_t h = ls->height ? ls->height : sn->tuning->height & ~0x7u;

  if (!cp->online_mb)
    return -1;
  if (!ram || ram > cp->online_mb)
    return 0;
  if (l->n_sensors != 1 || access("/sys/module/open_isp", F_OK) ||
      access("/sys/module/open_vpss", F_OK)) {
    fprintf(stderr,
            "libxmv200: %u MB of RAM, but the BPU online needs one sensor "
            "and open_isp with open_vpss\n",
            ram);
    return 0;
  }
  if (!xmv200_online_store()) {
    int fits = sn->tuning->height <= OFFLINE_MAX_HEIGHT;

    fprintf(stderr,
            "libxmv200: %u MB of RAM, but this open_vpss has no working "
            "online store (update the firmware)%s\n",
            ram, fits ? "; the BPU stays offline" : "");
    if (fits)
      return 0;
  }
  for (int s = 0; s < l->n_streams; s++)
    if (l->stream[s].width > w || l->stream[s].height > h) {
      fprintf(stderr,
              "libxmv200: %u MB of RAM, but stream %d (%ux%u) is larger than "
              "%s's %ux%u, which only the offline BPU scales up\n",
              ram, s, l->stream[s].width, l->stream[s].height, sn->name, w, h);
      return 0;
    }
  return 1;
}

/* one mode, or two register tables for it (the vendor's builds differ) */
static int same_mode(const struct xmv200_sns_mode *a,
                     const struct xmv200_sns_mode *b) {
  return a == b ||
         (a && b && mode_lanes(a) == mode_lanes(b) &&
          !a->attr.p720 == !b->attr.p720 && !a->attr.hdr == !b->attr.hdr &&
          !a->attr.sync == !b->attr.sync);
}

/* an online tuning standing in for another of the same sensor and mode
 * where the RAM is short (bpu_online), not a mode of its own */
static int online_alternate(const struct xmv200_sns *s) {
  const struct xmv200_sns_drv *drv;
  const struct xmv200_sns_mode *m;

  if (xmv200_tuning_bpu(s->tuning) || !xmv200_chip_of(s->tuning)->online_mb)
    return 0;
  m = xmv200_sns_find(s->name, s->tuning, &drv);
  for (int i = 0; i < xmv200_sns_n; i++) {
    const struct xmv200_sns *o = &xmv200_sns_tab[i];
    const struct xmv200_sns_drv *d2;

    if (o != s && !strcasecmp(o->name, s->name) &&
        !strcmp(o->tuning->chip, s->tuning->chip) &&
        xmv200_tuning_bpu(o->tuning) &&
        same_mode(xmv200_sns_find(o->name, o->tuning, &d2), m))
      return 1;
  }
  return 0;
}

int xmv200_sensor_modes(const char *chip, struct xmv200_sensor_mode *out,
                        int n) {
  const char *family = family_of(chip ? chip : xmv200_chip_name());
  int k = 0;

  for (int i = 0; i < xmv200_sns_n; i++) {
    const struct xmv200_sns *s = &xmv200_sns_tab[i];
    const struct xmv200_sns_drv *drv;
    const struct xmv200_sns_mode *m;

    if (strcmp(s->tuning->chip, family) || online_alternate(s))
      continue;
    m = xmv200_sns_find(s->name, s->tuning, &drv);
    if (k < n)
      out[k] = (struct xmv200_sensor_mode){
          .sensor = s->name,
          .mode = m ? m->name : "as captured",
          .width = s->tuning->width & ~0xfu,
          .height = s->tuning->height & ~0x7u,
          .hdr = m && m->attr.hdr,
          .sync = m && m->attr.sync,
          .lanes = m ? mode_lanes(m) : -1};
    k++;
  }
  return k;
}

/* the registry's first sensor with a chip ID on a family. Some IDs are
 * two sensors': MIS4001 and MIS5001 both read 0x1311, and the vendor takes
 * MIS5001 only from the product's preset (Isp.json SensorType), so a probe
 * finds MIS4001 and a layout with an MIS5001 names it (model MIS5001). */
static const struct xmv200_sns *registered(uint32_t id, const char *family) {
  for (int i = 0; i < xmv200_sns_n; i++)
    if (xmv200_sns_tab[i].chip_id == id &&
        !strcmp(xmv200_sns_tab[i].tuning->chip, family))
      return &xmv200_sns_tab[i];
  return NULL;
}

static const struct xmv200_sns *probe(int bus, uint8_t addr,
                                      const char *family) {
  uint32_t id, ext;

  /* not a SmartSens part (no chip ID there the registry knows): the
   * drivers' probes, the registry has the chip ID the driver gives */
  if (chip_id(bus, addr, &id) ||
      (id != 0xcb3a && id != 0x9b3a && !registered(id, family))) {
    uint32_t other = xmv200_sns_probe(bus, addr, family);

    if (!other)
      return NULL;
    if (!registered(other, family))
      fprintf(stderr, "libxmv200: sensor %04x at %d-%02x: no %s tuning\n",
              other, bus, addr, family);
    return registered(other, family);
  }
  /* SC2336, SC2336P and SC2337P all read 0xcb3a in standby: streaming,
   * the P parts read 0x9b3a, and 0x801e tells them apart (the vendor ISP's
   * test) */
  if (id == 0xcb3a || id == 0x9b3a) {
    const char *name = "SC2336";
    uint32_t sid;

    xmv200_i2c_write(bus, addr, 0x0100, 2, 1, 1);
    usleep(3000);
    if (!chip_id(bus, addr, &sid) && sid == 0x9b3a) {
      /* unread, it is still a P part: never the SC2336's table */
      if (xmv200_i2c_read(bus, addr, 0x801e, 2, &ext, 1))
        ext = 0;
      name = ext & 0xf ? "SC2337P" : "SC2336P";
    } else {
      sid = id;
    }
    xmv200_i2c_write(bus, addr, 0x0100, 2, 0, 1);
    if (sensor_named(name, family))
      return sensor_named(name, family);
    fprintf(stderr, "libxmv200: %s at %d-%02x: no %s tuning", name, bus, addr,
            family);
    /* else what this family's vendor ISP takes that chip ID for: the ID read
     * while streaming, as in standby a P part gives the SC2336's, whose table
     * leaves the MIPI lanes at the part's two. An X6E-WEQ's two SC2337P (an
     * SC2336P to the XM535's vendor ISP) sent no frames after a power cut
     * (OpenIPC/firmware#3376). The XM232 has the SC2336 for all of them. */
    id = registered(sid, family) ? sid : 0xcb3a;
  }
  /* SC223A and SC223AP both read 0xcb3e: 0x801b is 0 on the SC223A (the
   * vendor ISP's test); a family with one of them takes it for both */
  if (id == 0xcb3e) {
    const char *name = "SC223AP";

    if (!xmv200_i2c_read(bus, addr, 0x801b, 2, &ext, 1) && !(ext & 0xff))
      name = "SC223A";
    if (sensor_named(name, family))
      return sensor_named(name, family);
  }
  for (int i = 0; i < xmv200_sns_n; i++)
    if (xmv200_sns_tab[i].chip_id == id &&
        !strcmp(xmv200_sns_tab[i].tuning->chip, family)) {
      if (id == 0xcb3a || id == 0x9b3a)
        fprintf(stderr, ", taking %s's\n", xmv200_sns_tab[i].name);
      return &xmv200_sns_tab[i];
    }
  fprintf(stderr, "libxmv200: sensor %04x at %d-%02x: no %s tuning\n", id, bus,
          addr, family);
  return NULL;
}

/* What sensor_clocks_on() changed of the chip's probe clock (its PLL
 * program and MCLK pads), as found, for sensor_clocks_off(). */
static struct {
  uint32_t addr, val;
} clk_saved[32];
static int n_clk_saved;

static int clk_save(uint32_t addr) {
  for (int i = 0; i < n_clk_saved; i++)
    if (clk_saved[i].addr == addr)
      return 0;
  if (n_clk_saved >= (int)(sizeof(clk_saved) / sizeof(clk_saved[0])) ||
      xmv200_reg_read(addr, &clk_saved[n_clk_saved].val))
    return -1;
  clk_saved[n_clk_saved++].addr = addr;
  return 0;
}

/* the probe clock back as sensor_clocks_on() found it: after a probe that
 * only asked (auto_layout), a failed start and a stop */
static void sensor_clocks_off(void) {
  if (!n_clk_saved)
    return;
  xmv200_reg_write(SYS, 1);
  while (n_clk_saved--)
    xmv200_reg_write(clk_saved[n_clk_saved].addr, clk_saved[n_clk_saved].val);
  xmv200_reg_write(SYS, 0);
  n_clk_saved = 0;
}

/* the sensors answer only once they are clocked */
static void sensor_clocks_on(const char *family) {
  const struct xmv200_chip *chip = NULL;
  uint32_t c74 = 0xc104c103, c78 = 0xc105c0ff, pll, rst;

  for (int i = 0; i < xmv200_sns_n; i++)
    if (!strcmp(xmv200_sns_tab[i].tuning->chip, family)) {
      chip = xmv200_chip_of(xmv200_sns_tab[i].tuning);
      if (strcmp(family, "xm530v200")) {
        c74 = xmv200_sns_tab[i].tuning->sns_clk[0];
        c78 = xmv200_sns_tab[i].tuning->sns_clk[1];
      }
      break;
    }
  /* the module loader set them (XM232: its 0x74 is the encoder's clock) */
  if (!chip || chip->vi_mu)
    return;
  /* XM535: through sys.ko, as isp.ko sets and locks the clock block all the
   * time, which would cut a sequence through /dev/mem short. The kernel starts
   * the PLL at boot, so only the pads are put back. */
  if (chip->sys_clocks) {
    const struct xmv200_model *mdl = xmv200_model_of(xmv200_chip_name());
    int fd = open("/dev/sys", O_RDWR);

    if (fd < 0) {
      fprintf(stderr, "libxmv200: /dev/sys: %s; the sensors have no clock\n",
              strerror(errno));
      return;
    }
    for (int i = 0; i < mdl->n_mclk_pads; i++)
      if (!clk_save(mdl->mclk_pads[i].addr))
        xmv200_reg_write(mdl->mclk_pads[i].addr, mdl->mclk_pads[i].val);
    isp_pll(chip, fd, chip->probe_pll, chip->n_probe_pll);
    close(fd);
    usleep(10000);
    return;
  }
  /* the PLL below is the ISP's too. Found on, with the ISP out of reset (a
   * boot leaves both off, and a stop puts the PLL back), a process that
   * died left the ISP running. */
  if (chip->n_probe_pll && !xmv200_reg_read(SYS + 0x10, &pll) &&
      pll >> 31 && !xmv200_reg_read(SYS + 0x11c, &rst) && (rst & 1))
    xmv200_isp_quiesce();
  xmv200_reg_write(SYS, 1);
  xmv200_reg_write(SYS + 0x74, c74);
  xmv200_reg_write(SYS + 0x78, c78);
  /* the clock those select, where nothing before the ISP starts it (the
   * chip's probe_pll and mclk_pads, chip.c); the tuning's own program
   * follows at start. What it changes is saved first: a register that
   * cannot be read is left alone. */
  for (int i = 0; i < chip->n_probe_pll; i++) {
    uint32_t a = SYS + chip->probe_pll[i].addr;

    if (clk_save(a))
      continue;
    xmv200_reg_write(a, chip->probe_pll[i].val);
    if (chip->probe_pll[i].addr == 0x10)
      usleep(10000);
  }
  for (int i = 0; i < chip->n_mclk_pads; i++)
    if (!clk_save(chip->mclk_pads[i].addr))
      xmv200_reg_write(chip->mclk_pads[i].addr, chip->mclk_pads[i].val);
  xmv200_reg_write(SYS, 0);
  usleep(10000);
}

/* A pad as a GPIO input (the pad block's bit 12) and its level (bit 13),
 * neither function muxed. */
#define PAD_IN_EN (1u << 12)
#define PAD_IN_LEVEL (1u << 13)

/*
 * Whether the sensor at bus/addr drives the chip's DVP (parallel) input:
 * the X2-WQ2's second lens is wired there, where the X6C-WEQ's is on a
 * second MIPI receiver input, and both read as an SC2336 at 0x32. Taking
 * the DVP one for MIPI hangs the board for good, so it is asked here with
 * nothing but I2C and the pads: the DVP data and clock pads as GPIO inputs,
 * the sensor streaming in its DVP mode with its outputs on, and the pads'
 * levels read, the same number of times in standby and streaming. Wired,
 * the pixel clock's pad changes on about half of the reads (measured on the
 * X2-WQ2: 99-109 of 200; the data pads follow the scene, 7-96); otherwise
 * nothing drives them (0, and 0 with a MIPI-wired sensor forced into its
 * DVP mode). Then the sensor is put in standby and the pads go back to what
 * they were (sensor_clocks_off). The sensors must be clocked.
 * 1 wired, 0 not, -1 cannot tell (no DVP input, no DVP mode), -2 the
 * probe itself failed (an I2C write or a pad read), which says nothing
 * about the wiring and must not be taken for "not wired".
 */
#define DVP_READS 200

static int dvp_wired(const struct xmv200_chip *cp, const struct xmv200_sns *sn,
                     const char *family, int bus, uint8_t addr) {
  const struct xmv200_sns_drv *drv = xmv200_sns_driver(sn->name, family);
  const struct xmv200_sns_mode *m = NULL;
  const struct xmv200_sns_dev d = {bus, addr, 1};
  uint32_t pads[16], last[16];
  int n = 0, busiest[2] = {0, 0};

  for (int i = 0; drv && i < drv->n_modes; i++)
    if (drv->modes[i].attr.dvp && !drv->modes[i].attr.p720)
      m = &drv->modes[i];
  /* the data and clock pads: the DVP function's (0x88), not the sync and
   * enable pads beside them */
  for (int i = 0; i < cp->n_dvp_pads && n < 16; i++)
    if (cp->dvp_pads[i].val == 0x88 && !clk_save(cp->dvp_pads[i].addr)) {
      pads[n] = cp->dvp_pads[i].addr;
      xmv200_reg_write(pads[n++], PAD_IN_EN);
    }
  if (!m || !n)
    return -1;
  int failed = 0;

  for (int on = 0; on < 2 && !failed; on++) {
    int changes[16] = {0};

    /* standby first: whatever ran before may have been killed, and its
     * sensor still sends. A picture under way is sent to its end */
    if (!on) {
      failed = drv->dvp_out ? drv->dvp_out(&d, 0) != 0
                            : xmv200_i2c_write(bus, addr, 0x0100, 2, 0, 1) != 0;
      usleep(100000);
    }
    if (on) {
      for (int i = 0; i < m->n && !failed; i++)
        failed = xmv200_i2c_write(bus, addr, m->regs[i].reg, 2,
                                  m->regs[i].val, 1) != 0;
      /* the MIS2009's DVP outputs are off until its 0x3008: were that write
       * lost, a DVP lens would pass for MIPI and hang the board */
      if (drv->dvp_out && !failed)
        failed = drv->dvp_out(&d, 1) != 0;
      usleep(100000);
    }
    for (int k = 0; k < n && !failed; k++)
      failed = xmv200_reg_read(pads[k], &last[k]) != 0;
    for (int r = 0; r < DVP_READS && !failed; r++)
      for (int k = 0; k < n && !failed; k++) {
        uint32_t v;

        failed = xmv200_reg_read(pads[k], &v) != 0;
        changes[k] += !failed && ((v ^ last[k]) & PAD_IN_LEVEL);
        last[k] = v;
      }
    for (int k = 0; k < n; k++)
      if (changes[k] > busiest[on])
        busiest[on] = changes[k];
  }
  /* standby whatever happened; the pads are the caller's to put back
   * (sensor_clocks_off), on every path */
  if (drv->dvp_out)
    failed |= drv->dvp_out(&d, 0) != 0;
  else
    xmv200_i2c_write(bus, addr, 0x0100, 2, 0, 1);
  if (failed) {
    fprintf(stderr, "libxmv200: DVP input at %d-%02x: the probe failed\n",
            bus, addr);
    return -2;
  }
  fprintf(stderr, "libxmv200: DVP input at %d-%02x: the busiest pad changed "
          "on %d of %d reads streaming, %d in standby\n", bus, addr,
          busiest[1], DVP_READS, busiest[0]);
  return busiest[1] >= DVP_READS / 4 && busiest[0] <= DVP_READS / 20;
}

/* The address drv's sensor answers at on I2C bus 1, or 0. The first use of
 * the bus takes its two pads (i2c.ko); with nothing there they go back, as
 * another board may have something else on them. XM530V200's pads: the only
 * chip with a driver that has dvp_out. */
static uint8_t on_bus1(const struct xmv200_sns_drv *drv) {
  static const uint32_t pad[2] = {0x10020028, 0x10020030};
  uint32_t was[2];
  int saved = !xmv200_reg_read(pad[0], &was[0]) &&
              !xmv200_reg_read(pad[1], &was[1]);

  for (int j = 0; j < 2; j++)
    if (drv->probe_addr[j] && drv->probe(1, drv->probe_addr[j]))
      return drv->probe_addr[j];
  for (int i = 0; saved && i < 2; i++)
    xmv200_reg_write(pad[i], was[i]);
  return 0;
}

/* Every other sensor of drv's kind silenced, its stream and DVP outputs
 * off: two on one DVP input (the IPG-X6-WEQ2's moving head) both send from
 * power-up, and the picture stalls after a frame or two. used[] are the
 * layout's and stay as they are. Only a driver with dvp_out is asked; its
 * addresses on buses 0 and 1. 0, or -1 if one would not be silenced in five
 * tries. The sensors must be clocked. */
static int dvp_quiet(const struct xmv200_sns_drv *drv,
                     const struct xmv200_layout_sensor *used, int n) {
  int r = 0, buses = 1;

  if (!drv || !drv->dvp_out || !drv->probe)
    return 0;
  for (int c = 0; c < n; c++)
    if (used[c].bus == 1)
      buses = 2;
  if (buses == 1 && on_bus1(drv))
    buses = 2;
  for (int bus = 0; bus < buses; bus++)
    for (int j = 0; j < 2; j++) {
      const struct xmv200_sns_dev d = {bus, drv->probe_addr[j], 1};
      int skip = !d.addr;

      for (int c = 0; c < n; c++)
        skip |= used[c].bus == bus && used[c].addr == d.addr;
      if (skip || !drv->probe(bus, d.addr))
        continue;

      int bad = drv->dvp_out(&d, 0);

      for (int k = 0; bad && k < 4; k++) {
        usleep(20000);
        bad = drv->dvp_out(&d, 0);
      }
      if (bad) {
        fprintf(stderr, "libxmv200: %s at %d-%02x would not be silenced\n",
                drv->name, bus, d.addr);
        r = -1;
      } else {
        fprintf(stderr, "libxmv200: %s at %d-%02x is not used: silenced\n",
                drv->name, bus, d.addr);
      }
    }
  return r;
}

/* "auto": the sensors on bus 0: SmartSens at 0x30 and 0x32, the others at
 * their drivers' addresses (an MIS pair: 0x30, 0x31); after an MIS2009, one
 * on bus 1 before a second on bus 0. Two of a kind are spliced
 * top to bottom (as the X6C-WEQ's and X6E-WEQ's), one gives its own
 * picture; each stream has a 640-wide one beside it. Without VPSS, the
 * first sensor alone. */
static int auto_layout(struct xmv200_layout *l) {
  uint8_t addrs[2 + 16] = {0x30, 0x32}, more[16];
  const char *chip = xmv200_chip_name(), *family = family_of(chip);
  const struct xmv200_sns *s[2] = {NULL, NULL};
  const struct xmv200_chip *cp;
  int n = 0, na;

  /* SmartSens' addresses, then the other sensors', each once: probe() asks
   * for every sensor at an address, and one asked twice is not two */
  na = 2;
  for (int i = 0, k = xmv200_sns_probe_addrs(family, more, 16); i < k; i++)
    if (more[i] != addrs[0] && more[i] != addrs[1])
      addrs[na++] = more[i];
  sensor_clocks_on(family);
  for (int i = 0; i < na && n < 2; i++)
    if ((s[n] = probe(0, addrs[i], family)) != NULL) {
      l->sensor[n] = (struct xmv200_layout_sensor){
          .model = s[n]->name, .bus = 0, .addr = addrs[i], .x0 = 1};
      n++;
    }
  if (!n || (n == 2 && s[0] != s[1])) {
    sensor_clocks_off();
    return -1;
  }
  cp = xmv200_chip_of(s[0]->tuning);
  /* a kind whose DVP outputs are on from power-up: the IPG-X6-WEQ2's lens
   * on bus 1 if it is there, and the others silenced, or their signal would
   * pass for the asked one's standby */
  const struct xmv200_sns_drv *drv = xmv200_sns_driver(s[0]->name, family);

  if (drv && drv->dvp_out && drv->probe && cp->n_dvp_pads) {
    const uint8_t a = on_bus1(drv);

    if (a) {
      s[1] = s[0];
      l->sensor[1] = (struct xmv200_layout_sensor){
          .model = s[0]->name, .bus = 1, .addr = a, .x0 = 1};
      n = 2;
    }
    if (n == 2 && dvp_quiet(drv, l->sensor, n)) {
      sensor_clocks_off();
      return -1;
    }
  }
  /* two of a kind on a chip with a DVP input: the second on DVP (the
   * X2-WQ2's zoom lens) is a pair of cameras, each its own streams. Asked
   * whether or not there is a tuning for the pair: it may be missing from
   * an older tunings file, and the lens is on DVP all the same */
  const int dvp = n == 2 && cp->n_dvp_pads
                      ? dvp_wired(cp, s[1], family, l->sensor[1].bus,
                                  l->sensor[1].addr)
                      : -1;
  /* not knowing is not "on MIPI": the wrong guess hangs the board. Nor is a
   * lens on bus 1 that is not seen on DVP: no board has one on MIPI. */
  if (dvp == -2 || (dvp != 1 && n == 2 && l->sensor[1].bus)) {
    sensor_clocks_off();
    fprintf(stderr, "libxmv200: %s: whether the second %s is on DVP or "
            "MIPI could not be told; name the board's layout\n",
            chip ? chip : "?", s[0]->name);
    return -1;
  }
  if (dvp == 1 && !dvp_pair(s[0]->name, family)) {
    sensor_clocks_off();
    fprintf(stderr, "libxmv200: %s: the second %s is on DVP, and %s.bin has "
            "no tuning for such a pair: not started, as taking it for MIPI "
            "hangs the board. A newer firmware may have one\n",
            chip ? chip : "?", s[0]->name, family);
    return -1;
  }
  if (dvp == 1) {
    const char *model = s[0]->name;
    const struct xmv200_layout_sensor found = l->sensor[1];
    /* the IPG-X6C-WEQ's SC2336P or SC2331 pair, its DVP lens mounted turned;
     * the IPG-X6-WEQ2's MIS2009s; else the X2-WQ2's */
    const char *board = !strcasecmp(model, "SC2336P")   ? "x6c-weq-dvp"
                        : !strcasecmp(model, "SC2331")  ? "x6c-weq-dvp-sc2331"
                        : !strcasecmp(model, "MIS2009") ? "x6-weq2"
                                                        : "x2-wq2-pair";

    sensor_clocks_off();
    if (xmv200_board_layout(board, l))
      return -1;
    l->sensor[0].model = l->sensor[1].model = model;
    /* an MIS2009 pair without the lens on bus 1: the vendor's second place,
     * not turned */
    if (drv && drv->dvp_out) {
      l->sensor[1].addr = found.addr;
      if (!found.bus) { /* and it is the other lens itself */
        l->sensor[1].bus = l->sensor[1].flip = 0;
        l->sensor[1].alt_addr = 0;
      }
    }
    fprintf(stderr, "libxmv200: %s: %s on MIPI and %s on DVP, two cameras\n",
            chip ? chip : "?", model, model);
    return 0;
  }
  /* a query: the start clocks them again (layout_board) */
  sensor_clocks_off();
  if (cp->vi_scaler)
    n = 1;
  for (int c = 1; c < n; c++) {
    l->sensor[c].vi_idx = c;
    if (cp->vi_mode || cp->vi_mu)
      l->sensor[c].phy = c; /* XM535D1, XM232: a receiver each */
    else
      l->sensor[c].mipi = c;
    /* the second lens is mounted turned (X6C-WEQ, X6E-WEQ), but not on the
     * XM232's X6S-WEQ-H */
    if (!cp->vi_mu)
      l->sensor[c].flip = 0x66;
  }

  const struct xmv200_sns_tuning *t = s[0]->tuning;
  uint32_t w = t->width & ~0xfu, h = t->height & ~0x7u;

  l->chip = chip;
  l->n_sensors = n;
  /* each lens' picture, as the boards' layouts give it: a caller makes
   * streams of single lenses from it */
  for (int c = 0; c < n; c++) {
    l->sensor[c].width = w;
    l->sensor[c].height = h;
  }
  l->n_streams = 2;
  l->stream[0] = (struct xmv200_layout_stream){w, h, (1u << n) - 1};
  l->stream[1] = (struct xmv200_layout_stream){640, (640 * h / w) & ~0x7u,
                                               (1u << n) - 1};
  l->fps = 12;
  fprintf(stderr, "libxmv200: %s: %d x %s, %ux%u\n", chip ? chip : "?", n,
          s[0]->name, w, h * n);
  return 0;
}

int xmv200_board_layout(const char *name, struct xmv200_layout *l) {
  memset(l, 0, sizeof(*l));
  if (!strcmp(name, "auto"))
    return auto_layout(l);
  for (unsigned i = 0; i < sizeof(boards) / sizeof(boards[0]); i++)
    if (!strcmp(boards[i].name, name)) {
      *l = boards[i].l;
      return 0;
    }
  fprintf(stderr, "libxmv200: no board %s\n", name);
  return -1;
}

/* a layout as the pipeline runs it: the sensors' tuning for this chip, the
 * ISP channels and the streams */
static int layout_board(const struct xmv200_layout *l, struct board *b) {
  const char *family = family_of(l->chip ? l->chip : xmv200_chip_name());
  const struct xmv200_sns_tuning *t = NULL;
  const char *dvp_model[XMV200_MAX_SENSORS] = {NULL};
  const char *model = NULL;

  memset(b, 0, sizeof(*b));
  if (l->n_sensors < 1 || l->n_sensors > XMV200_MAX_SENSORS ||
      l->n_streams < 1 || l->n_streams > XMV200_MAX_STREAMS)
    return -1;
  sensor_clocks_on(family);
  int n_dvp = 0;

  for (int c = 0; c < l->n_sensors; c++)
    n_dvp += !!l->sensor[c].dvp;
  for (int c = 0; c < l->n_sensors; c++) {
    const struct xmv200_layout_sensor *ls = &l->sensor[c];
    const struct xmv200_sns *sn = ls->model ? sensor_named(ls->model, family)
                                            : probe(ls->bus, ls->addr, family);

    if (!sn) {
      fprintf(stderr, "libxmv200: sensor %d (%s): no %s tuning\n", c,
              ls->model ? ls->model : "probed", family);
      return -1;
    }
    /* a DVP sensor: its driver's DVP mode, after the loop (the tuning is
     * the MIPI sensor's) */
    if (ls->alt_addr && !ls->dvp) {
      fprintf(stderr, "libxmv200: sensor %d: alt_addr is for another lens "
              "on its DVP input\n", c);
      return -1;
    }
    /* nor one of the layout's own: the start silences it */
    for (int k = 0; ls->alt_addr && k < l->n_sensors; k++)
      if (l->sensor[k].bus == ls->alt_bus &&
          l->sensor[k].addr == ls->alt_addr) {
        fprintf(stderr, "libxmv200: sensor %d: its other lens, %d-%02x, is "
                "sensor %d\n", c, ls->alt_bus, ls->alt_addr, k);
        return -1;
      }
    if (ls->dvp) {
      dvp_model[c] = sn->name;
      b->isp.sensor[c] =
          (struct xmv200_isp_sensor){ls->bus, ls->addr, ls->flip};
      b->isp.chn[c] = (struct xmv200_isp_chn){
          .chn = c,
          .mipi = ls->mipi,
          .x0 = ls->x0,
          .y0 = ls->y0,
          .out_width = ls->width,
          .out_height = ls->height,
          .vi_idx = ls->vi_idx};
      continue;
    }
    /* a MIPI sensor beside a DVP one: the tuning captured that way */
    if (n_dvp && !(sn = dvp_pair(sn->name, family))) {
      fprintf(stderr, "libxmv200: sensor %d: no %s tuning beside DVP\n", c,
              family);
      return -1;
    }
    /* beside DVP there is one tuning a sensor, on the lanes it is for */
    if (n_dvp && ls->lanes && tuning_lanes(sn->tuning) &&
        ls->lanes != tuning_lanes(sn->tuning)) {
      fprintf(stderr,
              "libxmv200: sensor %d: %s beside DVP is on %d lanes, not %d\n",
              c, sn->name, tuning_lanes(sn->tuning), ls->lanes);
      return -1;
    }
    /* a sensor whose mode the layout leaves open: with several, the chip's
     * default (the XM535D2's two lanes frame-synced, as its X9-WE2Q);
     * alone, not synced, if there is such a tuning */
    struct xmv200_layout_sensor pref = *ls;
    const struct xmv200_sns *found = NULL;
    const char *chip = l->chip ? l->chip : xmv200_chip_name();

    const struct xmv200_model *mdl = xmv200_model_of(chip);
    int online = n_dvp ? -1 : bpu_online(sn, l);

    if (!n_dvp && !ls->hdr && !ls->sync && !ls->lanes) {
      if (mdl->multi_sync && l->n_sensors > 1)
        pref.sync = mdl->multi_sync, pref.lanes = mdl->multi_lanes;
      else if (l->n_sensors == 1)
        pref.sync = -1;
      found = in_mode(sn, &pref, online);
    }
    if (!(sn = found ? found : n_dvp ? sn : in_mode(sn, ls, online))) {
      fprintf(stderr,
              "libxmv200: sensor %d: no %s tuning with hdr %d sync %d lanes "
              "%d\n",
              c, family, ls->hdr, ls->sync, ls->lanes);
      return -1;
    }
    if (t && sn->tuning != t) {
      fprintf(stderr, "libxmv200: the sensors have to be of one kind\n");
      return -1;
    }
    if (online > 0 && !t && xmv200_tuning_bpu(sn->tuning) < 2)
      fprintf(stderr,
              xmv200_tuning_bpu(sn->tuning)
                  ? "libxmv200: %u MB of RAM, but %s has no online tuning: "
                    "the BPU offline\n"
                  : "libxmv200: %u MB of RAM: %s with the BPU online\n",
              xmv200_ram_mb(), sn->name);
    t = sn->tuning;
    model = sn->name;
    b->isp.sensor[c] =
        (struct xmv200_isp_sensor){ls->bus, ls->addr, ls->flip};
    b->isp.chn[c] = (struct xmv200_isp_chn){
        .chn = c,
        .mipi = ls->mipi,
        .x0 = ls->x0,
        .y0 = ls->y0,
        .out_width = ls->width ? ls->width : t->width & ~0xfu,
        .out_height = ls->height ? ls->height : t->height & ~0x7u,
        .ldc = ls->ldc,
        .phy = ls->phy,
        .mipi_delay = ls->mipi_delay,
        .vi_dev = ls->vi_dev,
        .vi_idx = ls->vi_idx};
  }
  if (!t) {
    fprintf(stderr, "libxmv200: a layout needs a MIPI sensor\n");
    return -1;
  }
  b->name = "layout";
  b->sensor = model;
  b->isp.tuning = t;
  b->isp.n_chn = l->n_sensors;
  b->n_streams = l->n_streams;
  b->fps = l->fps ? l->fps : 12;
  /* the sensor's driver, in the mode the tuning is of */
  b->isp.mode = xmv200_sns_find(model, t, &b->isp.drv);
  /* a chip whose libsns has its own tables for some of its family's modes
   * (the XM535D2's; its tunings are the D1's): its driver, in the mode of
   * that name */
  const char *chip = l->chip ? l->chip : xmv200_chip_name();
  const struct xmv200_model *mdl = xmv200_model_of(chip);

  if (b->isp.mode && mdl->sns_family) {
    const struct xmv200_sns_drv *d2 =
        xmv200_sns_driver(b->isp.drv->name, mdl->sns_family);

    for (int i = 0; d2 && i < d2->n_modes; i++)
      if (!strcmp(d2->modes[i].name, b->isp.mode->name)) {
        b->isp.drv = d2;
        b->isp.mode = &d2->modes[i];
        break;
      }
  }
  if (b->isp.mode) {
    struct xmv200_sns_dev d = {b->isp.sensor[0].bus, b->isp.sensor[0].addr, 0};

    b->isp.attr = b->isp.mode->attr;
    /* two-lane frame sync: each channel's role (a nibble, 1 the master),
     * and the slaves' EFSYNC where the layout says */
    for (int c = 0; c < l->n_sensors && c < 8; c++) {
      if (l->sensor[c].sync_master)
        b->isp.attr.sync_roles |= 1u << (4 * c);
      if (l->sensor[c].efsync)
        b->isp.attr.sync_cfg = l->sensor[c].efsync > 0 ? 0x11 : 0;
    }
    /* XM232: the sync setting is the camera count, as its isp daemon takes
     * it from Isp.json's U8CamNum (the slaves' trigger divides by it), and
     * the daemon makes the attribute byte 0x11 for two cameras, 0x19 for
     * three (the frame length follows it) */
    if (b->isp.attr.sync && b->isp.drv->family &&
        !strcmp(b->isp.drv->family, "xm232") && l->n_sensors > 0) {
      b->isp.attr.sync_cfg = (uint32_t)l->n_sensors;
      if (l->n_sensors == 2)
        b->isp.attr.vmode = 0x11;
      else if (l->n_sensors == 3)
        b->isp.attr.vmode = 0x19;
    }
    /* synced on two lanes with no master named: the last sensor, as the
     * vendor's X9-WE2Q (SensorSync 0x100) */
    if (b->isp.attr.sync && b->isp.attr.lanes == 2 &&
        !b->isp.attr.sync_roles && l->n_sensors > 1 && l->n_sensors <= 8)
      b->isp.attr.sync_roles = 1u << (4 * (l->n_sensors - 1));
    /* the frame rate the tuning's ISP program is for, which the sensor
     * runs at whatever the layout asked: the pictures, VPSS and the
     * encoders' rate are that, and so is what the board reports */
    b->isp.attr.fps = xmv200_sns_capture_fps(b->isp.drv, b->isp.mode, t, &d,
                                             b->fps);
    if (b->isp.attr.fps && b->isp.attr.fps != b->fps) {
      fprintf(stderr, "libxmv200: %s's tuning runs at %u fps, not %u\n",
              b->isp.drv->name, b->isp.attr.fps, b->fps);
      b->fps = b->isp.attr.fps;
    }
  }
  /* the DVP sensors: their driver in its DVP mode, the tuning's picture,
   * and the DVP input's pads (put back at stop, with the probe clock) */
  for (int c = 0; c < l->n_sensors; c++) {
    const struct xmv200_sns_drv *d;
    struct xmv200_isp_chn *ch = &b->isp.chn[c];
    const struct xmv200_chip *cp = xmv200_chip_of(t);

    if (!dvp_model[c])
      continue;
    d = xmv200_sns_driver(dvp_model[c], family);
    for (int i = 0; d && i < d->n_modes; i++)
      if (d->modes[i].attr.dvp && !d->modes[i].attr.p720) {
        ch->mode = &d->modes[i];
        ch->drv = d;
        break;
      }
    if (!ch->mode || !cp->n_dvp_pads) {
      fprintf(stderr, "libxmv200: sensor %d (%s): no DVP mode on %s\n", c,
              dvp_model[c], family);
      return -1;
    }
    /* one that will not go quiet (dvp_quiet says which) can stall this
     * lens, no more: the start goes on, for the MIPI one's picture */
    dvp_quiet(ch->drv, l->sensor, l->n_sensors);
    /* the other lens on this input, where the driver does not probe for it:
     * silent before this one is set up. As above, one that will not be does
     * not keep the layout from starting. */
    if (l->sensor[c].alt_addr) {
      const struct xmv200_sns_dev alt = {l->sensor[c].alt_bus,
                                         l->sensor[c].alt_addr, c};

      /* a board without it, or a sensor whose outputs its driver cannot
       * turn off: one lens, nothing to change to */
      if (!ch->drv->dvp_out) {
        fprintf(stderr, "libxmv200: sensor %d: a %s cannot give its input to "
                "another lens\n", c, ch->drv->name);
        b->no_alt |= 1u << c;
      } else if (ch->drv->probe && !ch->drv->probe(alt.bus, alt.addr)) {
        b->no_alt |= 1u << c;
      } else if (ch->drv->dvp_out(&alt, 0)) {
        fprintf(stderr, "libxmv200: sensor %d: the other %s at %d-%02x "
                "cannot be silenced\n", c, ch->drv->name, alt.bus, alt.addr);
      }
    }

    struct xmv200_sns_dev dv = {b->isp.sensor[c].bus, b->isp.sensor[c].addr,
                                c};

    ch->fps = xmv200_sns_capture_fps(ch->drv, ch->mode, t, &dv, b->fps);
    if (!ch->out_width)
      ch->out_width = t->width & ~0xfu;
    if (!ch->out_height)
      ch->out_height = t->height & ~0x7u;
    xmv200_reg_write(SYS, 1);
    for (int i = 0; i < cp->n_dvp_pads; i++)
      if (!clk_save(cp->dvp_pads[i].addr))
        xmv200_reg_write(cp->dvp_pads[i].addr, cp->dvp_pads[i].val);
    xmv200_reg_write(SYS, 0);
  }
  for (int s = 0; s < l->n_streams; s++) {
    uint32_t w = l->stream[s].width, h = l->stream[s].height;
    uint32_t g = l->stream[s].sensors & ((1u << l->n_sensors) - 1);

    if (!g || !w || !h)
      return -1;
    b->stream[s].width = w;
    b->stream[s].height = h;
    b->stream[s].groups = g;
    b->stream[s].stream_buf = w * h * popcount(g) / 4 + 0x10000;
  }
  return 0;
}

int xmv200_board_start(const char *name, struct xmv200_board_info *info) {
  struct xmv200_layout l;

  xmv200_layout_stop(); /* a running one first: "auto" clocks the sensors */
  if (xmv200_board_layout(name, &l))
    return -1;
  return xmv200_layout_start(&l, info);
}

/* the running pipeline, for xmv200_layout_stop */
static struct {
  int started;
  int fd_vpss, fd_sys, fd_venc, fd_rgn, fd_hevc, fd_vb, fd_vi;
  int n_groups, n_streams, vi_scaler;
  int vi_chns; /* VI channels to disable: vi.ko's per stream, vi_mu.ko's */
  int n_sensors;
  struct xmv200_isp_sensor sensor[XMV200_MAX_SENSORS];
  int sensor_standby; /* SmartSens: their stream off */
  /* the others whose driver has dvp_out: their stream and outputs off */
  const struct xmv200_sns_drv *drv[XMV200_MAX_SENSORS];
  /* a channel's two lenses (xmv200_sensor_switch), the second's address 0
   * where there is one; which it is on, and that lens not set up whole */
  struct xmv200_isp_sensor lens[XMV200_MAX_SENSORS][2];
  int on_alt[XMV200_MAX_SENSORS], half[XMV200_MAX_SENSORS];
} run = {.fd_vpss = -1, .fd_sys = -1, .fd_venc = -1, .fd_rgn = -1,
         .fd_hevc = -1, .fd_vb = -1, .fd_vi = -1};

static void close_fd(int *fd) {
  if (*fd >= 0)
    close(*fd);
  *fd = -1;
}

/* one lens switch at a time, and none beside a stop or an orientation */
static pthread_mutex_t lens_lock = PTHREAD_MUTEX_INITIALIZER;

void xmv200_lens_lock(void) { pthread_mutex_lock(&lens_lock); }

void xmv200_lens_unlock(void) { pthread_mutex_unlock(&lens_lock); }

static void layout_stop(void) {
  xmv200_isp_stop();
  if (!run.started) {
    sensor_clocks_off();
    return;
  }
  for (int c = 0; run.sensor_standby && c < run.n_sensors; c++)
    xmv200_i2c_write(run.sensor[c].bus, run.sensor[c].addr, 0x0100, 2, 0, 1);
  for (int c = 0; c < run.n_sensors; c++)
    if (run.drv[c] && run.drv[c]->dvp_out) {
      const struct xmv200_sns_dev d = {run.sensor[c].bus, run.sensor[c].addr,
                                       c};

      run.drv[c]->dvp_out(&d, 0);
    }
  for (int s = 0; run.fd_vi >= 0 && s < run.vi_chns; s++) {
    uint32_t chn = s;

    ioctl(run.fd_vi, VI_DISABLE_CHN, &chn);
  }
  for (int g = 0; run.fd_vpss >= 0 && g < run.n_groups; g++) {
    uint32_t grp = g;

    ioctl(run.fd_vpss, VPSS_STOP_GRP, &grp);
  }
  if (run.fd_vpss >= 0)
    ioctl(run.fd_vpss, VPSS_DESTROY_ALL, 0);
  if (run.fd_rgn >= 0)
    ioctl(run.fd_rgn, 0x5200, 0); /* every region gone */
  if (run.fd_sys >= 0) { /* every bind gone */
    memset(binds, 0, sizeof(binds));
    ioctl(run.fd_sys, 0x400c5300, binds);
  }
  close_fd(&run.fd_vpss);
  close_fd(&run.fd_sys);
  close_fd(&run.fd_venc);
  close_fd(&run.fd_rgn);
  close_fd(&run.fd_hevc);
  close_fd(&run.fd_vb);
  close_fd(&run.fd_vi);
  run = (__typeof__(run)){.fd_vpss = -1, .fd_sys = -1, .fd_venc = -1,
                          .fd_rgn = -1, .fd_hevc = -1, .fd_vb = -1,
                          .fd_vi = -1};
  /* last: the sensors' standby above went over I2C, which needs them clocked */
  sensor_clocks_off();
}

void xmv200_layout_stop(void) {
  xmv200_lens_lock();
  layout_stop();
  xmv200_lens_unlock();
}

int xmv200_sensor_active(int c) {
  if (!run.started || c < 0 || c >= run.n_sensors || !run.lens[c][1].addr)
    return -1;
  return run.on_alt[c];
}

/* a lens's outputs on, its first picture not handed out; -1: no frames */
static int lens_on(const struct xmv200_sns_drv *drv,
                   const struct xmv200_sns_dev *d, int c, int *frames) {
  xmv200_isp_starting(c);
  int r = drv->dvp_out(d, 1);

  *frames = xmv200_isp_wait_frames(c, 1);
  xmv200_isp_started(c);
  *frames |= xmv200_isp_wait_frames(c, 1);
  return r;
}

/* a lens's outputs off, asked again where it does not take it: I2C is short
 * next to the gap between two frames this has to fit in */
static int lens_off(const struct xmv200_sns_drv *drv,
                    const struct xmv200_sns_dev *d) {
  int r = drv->dvp_out(d, 0);

  for (int k = 0; r && k < 4; k++)
    r = drv->dvp_out(d, 0);
  return r;
}

/*
 * The two lenses drive the same pads. The capture stalls for good on two at
 * once, and an IPG-X6-WEQ2's stalled once in four changes made at any moment
 * (OpenIPC/majestic#496). So the new lens is set up whole with its outputs
 * off, the other's picture going on, and they change places in the gap
 * between two frames: none is cut, and the new lens begins with a whole one.
 * So changed, that board did 20 of 20.
 */
static int sensor_switch(int c, int alt) {
  const struct xmv200_isp_sensor *to, *from;
  const struct xmv200_sns_drv *drv;
  int r, none, tries = 0;

  alt = !!alt;
  if (xmv200_sensor_active(c) < 0)
    return -1;
  if (run.on_alt[c] == alt && !run.half[c])
    return 0;
  drv = run.drv[c];
  to = &run.lens[c][alt];
  from = &run.lens[c][!alt];
  const struct xmv200_sns_dev on = {to->bus, to->addr, c};
  const struct xmv200_sns_dev off = {from->bus, from->addr, c};

  const struct xmv200_isp_sensor was = run.sensor[c];

  xmv200_ae_hold(c);
  xmv200_awb_hold(c);
  /* silent already, so this only asks whether it answers. On a retry it is
   * the lens in use, half set up, and is set up again below. */
  if (lens_off(drv, &on) && !run.half[c]) {
    xmv200_ae_resume(c);
    xmv200_awb_resume(c);
    fprintf(stderr, "libxmv200: sensor %d: no %s answers at %d-%02x\n", c,
            drv->name, to->bus, to->addr);
    return -1;
  }
  xmv200_isp_set_sensor(c, to);
  r = xmv200_image_reflip(c);
  xmv200_ae_move(c, to->bus, to->addr);
  r |= lens_off(drv, &on); /* its stream stopped too, to begin a frame anew */
  run.sensor[c] = *to;
  run.on_alt[c] = alt;
  xmv200_isp_wait_gap(c); /* none if the channel has stalled: go on */
  if (!r)
    r = lens_off(drv, &off); /* never the two at once */
  /* whatever failed, as AE's: a retry takes the lens for moved already */
  xmv200_awb_move(c, was.bus, was.addr, to->bus, to->addr);
  if (!r) {
    r = lens_on(drv, &on, c, &none);
    while (none) {
      if (++tries > 3) {
        r = -1;
        break;
      }
      fprintf(stderr, "libxmv200: sensor %d: no frames from %d-%02x, its "
              "stream started again\n", c, to->bus, to->addr);
      r = lens_off(drv, &on);
      usleep(100000); /* as the vendor waits for its standby */
      r |= lens_on(drv, &on, c, &none);
    }
  }
  run.half[c] = !!r;
  xmv200_md_forget(c);
  xmv200_ae_resume(c);
  xmv200_awb_resume(c);
  if (r)
    fprintf(stderr, "libxmv200: sensor %d: the change to %d-%02x failed\n",
            c, to->bus, to->addr);
  return r ? -2 : 0;
}

int xmv200_sensor_switch(int c, int alt) {
  xmv200_lens_lock();
  int r = sensor_switch(c, alt);
  xmv200_lens_unlock();
  return r;
}

static struct xmv200_geom geom; /* the running layout's */

int xmv200_layout_geom(struct xmv200_geom *g) {
  if (!run.started)
    return -1;
  *g = geom;
  return 0;
}

static int layout_start(const struct xmv200_layout *l,
                        struct xmv200_board_info *info) {
  static struct board board;
  const struct board *b = &board;
  int fd_vpss, fd_sys, fd_venc, fd_rgn, fd_hevc, fd_vb, fd_vi, n;
  const struct xmv200_chip *chip;
  const struct xmv200_model *mdl =
      xmv200_model_of(l->chip ? l->chip : xmv200_chip_name());
  uint32_t reset;

  xmv200_layout_stop(); /* a running one first */
  if (layout_board(l, &board))
    return -1;
  n = b->isp.n_chn;
  chip = xmv200_chip_of(b->isp.tuning);
  xmv200_venc_set_engine(chip->engine);
  reset = chip->hevc_reset;

  /* no VPSS: vi.ko scales (XM533, XM535W1), or vi_mu.ko (XM232) */
  int no_vpss = chip->vi_scaler || chip->vi_mu;

  fd_vpss = no_vpss ? -1 : open_dev("/dev/vpss");
  fd_sys = open_dev("/dev/sys");
  fd_venc = open_dev("/dev/venc_info");
  fd_rgn = open_dev("/dev/rgn");
  fd_hevc = open_dev("/dev/h265");
  fd_vb = open_dev("/dev/vb");
  fd_vi = no_vpss ? open_dev("/dev/vi") : -1;
  /* what the stop takes down, from here on: a start that fails part-way is
   * undone by it (xmv200_layout_start) */
  run = (__typeof__(run)){.fd_vpss = fd_vpss,
                          .fd_sys = fd_sys,
                          .fd_venc = fd_venc,
                          .fd_rgn = fd_rgn,
                          .fd_hevc = fd_hevc,
                          .fd_vb = fd_vb,
                          .fd_vi = fd_vi,
                          .n_groups = no_vpss ? 0 : n,
                          .n_streams = b->n_streams,
                          .vi_scaler = chip->vi_scaler,
                          .vi_chns = chip->vi_mu       ? 3 * n
                                     : chip->vi_scaler ? b->n_streams
                                                       : 0,
                          .n_sensors = n,
                          .sensor_standby = !(b->isp.drv && b->isp.drv->probe)};
  memcpy(run.sensor, b->isp.sensor, sizeof(run.sensor));
  for (int c = 0; c < n; c++) {
    run.drv[c] = b->isp.chn[c].drv ? b->isp.chn[c].drv : b->isp.drv;
    run.lens[c][0] = b->isp.sensor[c];
    if (!(b->no_alt >> c & 1))
      run.lens[c][1] = (struct xmv200_isp_sensor){
          l->sensor[c].alt_bus, l->sensor[c].alt_addr, l->sensor[c].alt_flip};
  }
  if ((no_vpss ? fd_vi : fd_vpss) < 0 || fd_sys < 0 || fd_venc < 0 ||
      fd_hevc < 0)
    return -1;

  /* the system: nothing allocates before the MMZ reset */
  if (xmv200_mmz_reset())
    return -1;
  if (no_vpss ? ioctl(fd_vi, VI_INIT, 0) < 0
              : ioctl(fd_vpss, VPSS_INIT, 0) < 0)
    return -1;
  if (fd_rgn >= 0)
    ioctl(fd_rgn, 0x5200, 0);
  ioctl(fd_hevc, 0x40044806, &reset);

  /* VB: what VPSS writes (each stream, all groups in one block) and, on
   * the XM530V200, the ISP's output to VPSS */
  struct xmv200_vb_pool pools[XMV200_MAX_STREAMS + 1];
  int np = 0;
  uint32_t one = 1;

  if (chip->vb_mode && fd_vb >= 0)
    ioctl(fd_vb, 0x40044205, &one);
  /* XM232: the first stream goes to VENC online through vi_mu.ko's line
   * buffer; the others' pictures, all sensors' in one, from compressed
   * pools (the vendor's: two buffers each) */
  for (int s = 1; chip->vi_mu && s < b->n_streams; s++)
    pools[np++] = (struct xmv200_vb_pool){
        b->stream[s].width * b->stream[s].height *
            popcount(b->stream[s].groups) * 3 / 2,
        2};
  if (chip->vi_mu) {
    if (np && xmv200_vb_init_comp(pools, np, 1)) {
      fprintf(stderr, "libxmv200: vb pools failed\n");
      return -1;
    }
    np = 0;
  }
  /* the BPU online where RAM is short (chip.c online_mb): two buffers a
   * stream, as the vendor's vi.ko pipeline has, and three for pictures up
   * to ONLINE_THIRD: open_vpss hands a picture on at the next one's end,
   * so with VENC holding another a frame start can find none (majestic,
   * SC2336P 1080p + 360p: the 360p stream lost 22% of its frames with two,
   * none with three, for 3.4 MB of MMZ) */
  int online = chip->online_mb && !xmv200_tuning_bpu(b->isp.tuning);

  for (int s = 0; !chip->vi_mu && s < b->n_streams; s++) {
    /* online, open_vpss asks for the width rounded up to 16
     * (on_frame_start): a 1912-wide stream's 1912 buffers would fit none */
    uint32_t width = online ? (b->stream[s].width + 15) & ~15u
                            : b->stream[s].width;
    uint32_t size = width * b->stream[s].height *
                    popcount(b->stream[s].groups) * 3 / 2;

    /* small pictures get two more: equal sizes share buffers (vb.ko takes
     * the best fit), and a faster sensor's would take them all; 8 MP ones
     * two in all, one filled while the other is read */
    uint32_t count = chip->vb_count + (size < 0x100000 ? 2 : 0);

    /* a splice of its own size shares with none where vb.ko gives only that
     * size (vb_mode): two, as the vendor's X6E-WEQ has for its 640x720. Four
     * left no room for its encoder beside a 1920x2160 one (#178) */
    if (chip->vb_mode && popcount(b->stream[s].groups) > 1) {
      int same = 0;

      for (int k = 0; k < b->n_streams; k++)
        same += b->stream[k].width * b->stream[k].height *
                    popcount(b->stream[k].groups) * 3 / 2 == size;
      if (same == 1)
        count = chip->vb_count;
    }
    if (online)
      count = size <= ONLINE_THIRD ? 3 : 2;
    else if (size >= VB_BIG)
      count = 2;
    pools[np++] = (struct xmv200_vb_pool){size, count};
  }
  /* the BPU's picture: the width rounded up (SC5239AI's 2600 takes 2608);
   * online, the BPU's output goes straight to VPSS */
  if (chip->isp_pool && xmv200_tuning_bpu(b->isp.tuning) == 1) {
    uint32_t size = ((b->isp.tuning->width + 15) & ~15u) *
                    ((b->isp.tuning->height + 15) & ~15u) * 3 / 2;

    pools[np++] = (struct xmv200_vb_pool){size, size >= VB_BIG ? 2 : 3};
  }
  if (!chip->vi_mu && xmv200_vb_init(pools, np))
    return -1;

  /* VPSS: a group per sensor, fed by the ISP; its channels spliced top to
   * bottom into the streams and bound to VENC (without VPSS, VI's channels
   * come after the ISP) */
  for (int g = 0; !no_vpss && g < n; g++) {
    uint32_t grp[7] = {4096, 2160, 0, 0, 0, 0, 1};

    if (vpss(fd_vpss, VPSS_CREATE_GRP, g, 0, grp, 7) ||
        ioctl(fd_vpss, VPSS_START_GRP, &g) < 0)
      return -1;
  }
  for (int g = 0; !no_vpss && g < n; g++)
    for (int s = 0, vc = 0; s < b->n_streams; s++) {
      /* stream s is the group's VPSS channel vc, and VENC channel s */
      uint32_t attr[5] = {2, b->stream[s].width, b->stream[s].height,
                          b->fps, b->fps};
      uint32_t splice[2] = {g + 1, s};
      uint32_t bind[3] = {MOD_VENC, 0, s};

      if (!(b->stream[s].groups & 1u << g))
        continue;
      if (vpss(fd_vpss, VPSS_SET_CHN_ATTR, g, vc, attr, 5) ||
          (popcount(b->stream[s].groups) > 1 &&
           vpss(fd_vpss, VPSS_SET_SPLICE, g, vc, splice, 2)) ||
          vpss(fd_vpss, VPSS_ENABLE_CHN, g, vc, NULL, 0) ||
          vpss(fd_vpss, VPSS_BIND, g, vc, bind, 3) ||
          sys_bind(fd_sys, MOD_VPSS, g, vc, MOD_VENC, 0, s) < 0)
        return -1;
      vc++;
    }

  /* venc.ko: its channels and their stream buffers */
  ioctl(fd_venc, 0x4900, 0);
  /* XM232: its channels' settings as its vendor encoder leaves them: none
   * but the struct's version */
  for (int s = 0; chip->vi_mu && s < b->n_streams; s++) {
    uint32_t cfg[0x1a0 / 4];

    memset(cfg, 0, sizeof(cfg));
    cfg[0] = s;
    cfg[0x19c / 4] = 0x20250902;
    if (ioctl(fd_venc, 0x41a04901, cfg) < 0) {
      fprintf(stderr, "libxmv200: venc chn %d settings failed\n", s);
      return -1;
    }
  }
  for (int s = 0; !no_vpss && s < b->n_streams; s++) {
    uint32_t cfg[65], h = b->stream[s].height * popcount(b->stream[s].groups);

    memset(cfg, 0, sizeof(cfg));
    cfg[0] = s;
    cfg[1] = 1;
    cfg[2] = cfg[5] = 0x109; /* H.265 */
    cfg[3] = b->stream[s].width;
    cfg[4] = h;
    cfg[8] = b->stream[s].stream_buf;
    if (chip->venc_v2) {
      cfg[10] = 1;
      cfg[41] = b->stream[s].width; /* the encoded size */
      cfg[42] = h;
    } else {
      cfg[10] = 0xf;
      cfg[22] = 1; /* +0x58 starts it */
    }
    if (ioctl(fd_venc, 0x41044901, cfg) < 0)
      return -1;
  }

  /* clocks: the sensors' (XM530V200; the XM535's module loader sets them),
   * the ISP out of reset, the ISP's PLL */
  /* (XM232's 0x74 is the encoder's clock, which its module loader sets) */
  if (!chip->sys_clocks && !chip->vi_mu) {
    xmv200_reg_write(SYS, 1);
    xmv200_reg_write(SYS + 0x74, b->isp.tuning->sns_clk[0]);
    xmv200_reg_write(SYS + 0x78, b->isp.tuning->sns_clk[1]);
    xmv200_reg_write(SYS, 0);
  }
  xmv200_reg_write(SYS + 0x11c, 1);
  isp_pll(chip, fd_sys, b->isp.tuning->pll[0], b->isp.tuning->n_pll[0]);

  /* the sensors out of reset (SmartSens'; a driver of another's does its
   * own), each receiver's setup, each channel's VI */
  for (int c = 0; !(b->isp.drv && b->isp.drv->probe) && c < n; c++) {
    const struct xmv200_isp_sensor *s = &b->isp.sensor[c];

    xmv200_i2c_write(s->bus, s->addr, 0x0103, 2, 1, 1);
    xmv200_i2c_write(s->bus, s->addr, 0x0103, 2, 1, 1);
    xmv200_i2c_write(s->bus, s->addr, 0x0100, 2, 1, 1);
  }
  for (int c = 0; c < n; c++) {
    const struct xmv200_isp_chn *ch = &b->isp.chn[c];
    int first = 1;

    for (int k = 0; k < c; k++)
      if (b->isp.chn[k].phy == ch->phy)
        first = 0;
    /* (XM232: one table, both receivers and both inputs, written once) */
    if (chip->vi_mu && c > 0)
      continue;
    /* the receiver's inputs on, as the vendor's daemon does just before the
     * rest: bits 0-2 the first receiver's, 3-5 the second's */
    if (first && mdl->mipi_in) {
      uint32_t v = 0;

      if (xmv200_reg_read(mdl->mipi_in, &v) ||
          xmv200_reg_write(mdl->mipi_in, v | (ch->phy ? 0x38 : 0x07))) {
        fprintf(stderr, "libxmv200: MIPI inputs (0x%x) not set\n",
                mdl->mipi_in);
        return -1;
      }
    }
    for (int i = 0; first && i < b->isp.tuning->n_mipi; i++) {
      const uint32_t addr = b->isp.tuning->mipi[i].addr;
      uint32_t val = b->isp.tuning->mipi[i].val;

      if (addr == MIPI_DELAY && ch->mipi_delay && !chip->vi_mu)
        val = (ch->mipi_delay & 0xff) * 0x01010101u; /* a byte per lane */
      xmv200_reg_write(addr + (chip->vi_mu ? 0 : ch->phy * 0x1000), val);
    }
    if (chip->vi_mu)
      continue;
    /* VI's input: on the XM535 the channel's VI device and its place; on
     * the XM530V200 bit 2 its two-frame HDR */
    xmv200_reg_write(VI + chip->vi_ctrl,
                     !chip->vi_mode ? (b->isp.attr.hdr ? 6 : 2)
                     : ch->vi_dev   ? 6
                     : ch->vi_idx   ? 0xa
                                    : 2);
    if (chip->vi_ctrl_chn)
      xmv200_reg_write(VI + chip->vi_ctrl + 0x18, chip->vi_mode ? c > 0 : c);
  }
  isp_pll(chip, fd_sys, b->isp.tuning->pll[1], b->isp.tuning->n_pll[1]);

  if (xmv200_isp_start(&b->isp)) {
    fprintf(stderr, "libxmv200: isp start failed\n");
    return -1;
  }

  /* XM232: vi_mu.ko's channels, three per sensor (sensor k's output o is
   * channel 3k + o), each sensor's picture scaled to the stream's and
   * spliced with the other sensors' (mode 3); stream o's channel bound to
   * VENC channel o */
  for (int k = 0; chip->vi_mu && k < n; k++)
    for (int s = 0; s < b->n_streams && s < 3; s++) {
      uint32_t chn = 3 * k + s, a[20] = {0, chn, 0, 0, 0, 0,
                                         b->isp.tuning->width,
                                         b->isp.tuning->height, 0,
                                         b->stream[s].width,
                                         b->stream[s].height, 0, 0, b->fps,
                                         b->fps};

      if (ioctl(fd_vi, VI_SET_CHN_ATTR, a) < 0 ||
          ioctl(fd_vi, VI_ENABLE_CHN, &chn) < 0) {
        fprintf(stderr, "libxmv200: vi chn %u failed\n", chn);
        return -1;
      }
    }
  for (int s = 0; chip->vi_mu && s < b->n_streams && s < 3; s++) {
    uint32_t bind[20] = {0, s, 0, 0, MOD_VENC, 0, s, 1};

    if (ioctl(fd_vi, VI_BIND, bind) < 0) {
      fprintf(stderr, "libxmv200: vi bind %d failed\n", s);
      return -1;
    }
  }

  /* without VPSS: a VI channel per stream, scaling the ISP's picture, and
   * bound to VENC */
  for (int s = 0; chip->vi_scaler && s < b->n_streams; s++) {
    uint32_t a[20] = {0, s, 0, 0x20, 0, 0, b->isp.chn[0].out_width,
                      b->isp.chn[0].out_height & ~7u, chip->vi_format,
                      b->stream[s].width, b->stream[s].height, 0, 0, 25,
                      b->fps < 25 ? b->fps : 25};
    uint32_t on = s, bind[20] = {0, s, 0, 0, MOD_VENC, 0, s};

    if (ioctl(fd_vi, VI_SET_CHN_ATTR, a) < 0 ||
        ioctl(fd_vi, VI_ENABLE_CHN, &on) < 0 ||
        ioctl(fd_vi, VI_BIND, bind) < 0 ||
        sys_bind(fd_sys, MOD_VI, 0, s, MOD_VENC, 0, s) < 0) {
      fprintf(stderr, "libxmv200: vi chn %d failed\n", s);
      return -1;
    }
  }

  /* AE: each sensor in the first stream with its group, as its band */
  struct xmv200_ae_sensor where[3];

  for (int c = 0; c < n && c < 3; c++) {
    where[c] = (struct xmv200_ae_sensor){
        b->isp.sensor[c].bus, b->isp.sensor[c].addr, b->isp.chn[c].chn, 0, 0,
        1};
    for (int s = 0; s < b->n_streams; s++)
      if (b->stream[s].groups & 1u << c) {
        where[c].stream = s;
        where[c].band = popcount(b->stream[s].groups & ((1u << c) - 1));
        where[c].n_bands = popcount(b->stream[s].groups);
        break;
      }
  }
  xmv200_ae_init(&b->isp, where, chip->frame_answer);
  xmv200_image_reset(); /* the controls at the tuning's */
  xmv200_mask_reset();  /* rgn.ko was reset */
  xmv200_md_reset();
  xmv200_bd_reset();
  geom = (struct xmv200_geom){n, b->n_streams, chip->vi_scaler};
  for (int s = 0; s < b->n_streams; s++) {
    geom.stream[s].width = b->stream[s].width;
    geom.stream[s].height = b->stream[s].height;
    geom.stream[s].sensors = b->stream[s].groups;
  }

  run.started = 1;
  if (info) {
    memset(info, 0, sizeof(*info));
    info->n_streams = b->n_streams;
    info->fps = b->fps;
    info->sensor = b->sensor;
    for (int s = 0; s < b->n_streams; s++) {
      info->stream[s].width = b->stream[s].width;
      info->stream[s].height =
          b->stream[s].height * popcount(b->stream[s].groups);
    }
  }
  return 0;
}

int xmv200_layout_start(const struct xmv200_layout *l,
                        struct xmv200_board_info *info) {
  int r = layout_start(l, info);

  if (r) {
    /* what the start got to taken down, its devices closed */
    run.started = 1;
    xmv200_layout_stop();
  }
  return r;
}
