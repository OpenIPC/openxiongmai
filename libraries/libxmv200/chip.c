// SPDX-License-Identifier: MIT
/*
 * The V200 series' chip families: the same pipeline and steps, with their
 * kernel modules' own struct versions, register places and clock access.
 * Each sensor tuning names the family it was captured on.
 */
#include <string.h>

#include "sns_tuning.h"
#include "xmv200_priv.h"

/* XM530V200 (and XM550V200, its die): OpenIPC's U-Boot leaves the sensor PLL
 * off and the MCLK pads unmuxed, and the vendor's ISP daemon sets both just
 * before its probe, with these values (the first PLL program of its
 * tunings). Each was needed on an XM550V200 board: GPIO37 is the first
 * sensor's MCLK, GPIO236 the second's, and 0x44's low and high halves
 * their dividers. */
static const struct xmv200_reg xm530v200_probe_pll[] = {
    {0x10, 0x010a8000}, {0x14, 0x20b60000}, {0x44, 0x0d620d62},
    {0x10, 0x800a8000}, {0x10, 0x810a8000},
};
static const struct xmv200_reg xm530v200_mclk_pads[] = {
    {0x10020094, 0x82},
    {0x100203b0, 0x88},
};

/* the DVP input, as the X2-WQ2's vendor ISP muxes it for its second lens'
 * SC2336 (its MCLK is GPIO236, a probe pad above): GPIO33 and 36, the data
 * and sync pads GPIO224-227, 232-235 and 237, and GPIO240 */
static const struct xmv200_reg xm530v200_dvp_pads[] = {
    {0x10020084, 0x82}, {0x10020090, 0x82}, {0x10020380, 0x88},
    {0x10020384, 0x88}, {0x10020388, 0x88}, {0x1002038c, 0x88},
    {0x100203a0, 0x88}, {0x100203a4, 0x88}, {0x100203a8, 0x88},
    {0x100203ac, 0x88}, {0x100203b4, 0x88}, {0x100203c0, 0x02},
};

/* XM535: the clock program the vendor's ISP daemon writes, through sys.ko,
 * just before its first sensor access (the D1's X6E-WEQ V5.07.X02.20250906
 * and the D2's X9-WE2Q V5.02.X02.20251223 the same, the W1's X2W-WNG
 * V5.00.R02.20240410 its own) */
static const struct xmv200_reg xm535_probe_pll[] = {
    {0x10, 0x01016063}, {0x44, 0x0d2b0d2b}, {0x48, 0x050f050f},
    {0x50, 0x010f050f}, {0x54, 0x05070505},
};
static const struct xmv200_reg xm535w1_probe_pll[] = {
    {0x10, 0x01016063}, {0x14, 0x53000000}, {0x44, 0x0d2b0d2b},
    {0x48, 0x050f050f}, {0x50, 0xffffffff}, {0x54, 0x05070503},
};

/* ... and the pads it muxes there: GPIO37, one MCLK for both sensors of the
 * X6E-WEQ; the X9-WE2Q's three sensors have GPIO35 and GPIO33 and 36 too.
 * As those firmwares write them: 0x02, not 0x82, on the D2's GPIO33 and 36,
 * and neither pad touched on the D1 and W1. */
static const struct xmv200_reg xm535_mclk_pads[] = {{0x10020094, 0x82}};
static const struct xmv200_reg xm535d2_mclk_pads[] = {
    {0x10020094, 0x82}, {0x10020084, 0x02}, {0x10020090, 0x02},
    {0x1002008c, 0x82},
};

#define N(a) ((int)(sizeof(a) / sizeof((a)[0])))

static const struct xmv200_chip chips[] = {
    {
        .name = "xm530v200",
        .engine = "xm530v200",
        .vi_window = 1,
        .vi_sync2 = 1,
        .hevc_reset = 0x10002,
        .isp_pool = 1,
        .online_mb = 64,
        .vb_count = 3,
        .rx = 0x4000,
        .vicu = 0x40000,
        .vi_ctrl_chn = 1,
        .comm_n = 9,
        .ib_per_vicu = 1,
        .probe_pll = xm530v200_probe_pll,
        .n_probe_pll = N(xm530v200_probe_pll),
        .mclk_pads = xm530v200_mclk_pads,
        .n_mclk_pads = N(xm530v200_mclk_pads),
        .dvp_pads = xm530v200_dvp_pads,
        .n_dvp_pads = N(xm530v200_dvp_pads),
    },
    {
        /* XM535D1/D2: the PLL through sys.ko; isp.ko's offline BPU wants
         * each frame wait answered; the longer 0x490e/0x4980 */
        .name = "xm535",
        .engine = "xm535",
        .sys_clocks = 1,
        .probe_pll = xm535_probe_pll,
        .n_probe_pll = N(xm535_probe_pll),
        .frame_answer = 1,
        .vi_mode = 1,
        .chn_attr_idx = 1,
        .hevc_reset = 0x04000000,
        .vb_mode = 1,
        .vb_count = 2,
        .venc_v2 = 1,
        .rx = 0x4000,
        .vicu = 0x40000,
        .vi_ctrl_chn = 1,
        .comm_n = 9,
        .comm_ib = 1,
    },
    {
        /* XM535W1: the XM530V200's isp.ko, the XM535's clocks and encoder;
         * no VPSS, vi.ko scales */
        .name = "xm535w1",
        .engine = "xm535",
        .sys_clocks = 1,
        .probe_pll = xm535w1_probe_pll,
        .n_probe_pll = N(xm535w1_probe_pll),
        .frame_answer = 1,
        .vi_window = 1,
        .vi_sync2 = 1,
        .hevc_reset = 0x04000000,
        .vb_mode = 1,
        .vb_count = 2,
        .rx = 0x4000,
        .vicu = 0x40000,
        .vi_ctrl_chn = 1,
        .comm_n = 9,
        .ib_per_vicu = 1,
        .vi_scaler = 1,
        .vi_format = 2,
    },
    {
        /* XM535D1/D2 with an online BPU (the tunings captured with one ISP,
         * FunExt 0): isp.ko's VICU feeds the BPU straight, which isp.ko and
         * vpss.ko never hand to the VPSS; vi.ko scales the BPU's picture, as
         * on the XM535W1 (the vendor loads vi.ko for it) */
        .name = "xm535",
        .engine = "xm535",
        .sys_clocks = 1,
        .probe_pll = xm535_probe_pll,
        .n_probe_pll = N(xm535_probe_pll),
        .frame_answer = 1,
        .vi_mode = 1,
        .chn_attr_idx = 1,
        .hevc_reset = 0x04000000,
        .vb_mode = 1,
        .vb_count = 2,
        .venc_v2 = 1,
        .rx = 0x4000,
        .vicu = 0x40000,
        .vi_ctrl_chn = 1,
        .comm_n = 9,
        .comm_ib = 1,
        .vi_scaler = 1,
        .vi_format = 2,
    },
    {
        /* XM533: the XM530V200's ISP with VI's blocks moved; its own
         * encoder; no VPSS, vi.ko scales */
        .name = "xm533",
        .engine = "xm533",
        .frame_answer = 1,
        .vi_window = 1,
        .vi_sync2 = 1,
        .hevc_reset = 0x10002,
        .vb_count = 3,
        .rx = 0x0000,
        .vicu = 0x10000,
        .vi_ctrl = 0xf0000,
        .comm_n = 10,
        .vi_scaler = 1,
    },
    {
        /* XM232: its own isp.ko (XM210V200_ISP) and VI (vi_mu.ko); the
         * vendor ISP answers each frame; the PLL through /dev/mem */
        .name = "xm232",
        .engine = "xm232",
        .frame_answer = 1,
        .vi_sync2 = 1,
        .hevc_reset = 0x05000508,
        .rx = 0x0000,
        .vicu = 0x2000,
        .vi_mu = 1,
        .vicu_step = 0x1000,
        .n_chn_enable = 3,
    },
};

int xmv200_tuning_bpu(const struct xmv200_sns_tuning *t) {
  return t->comm[2] & 0xff;
}

const struct xmv200_chip *xmv200_chip_of(const struct xmv200_sns_tuning *t) {
  /* an XM535D1/D2 tuning with the BPU online */
  if (t->chip && !strcmp(t->chip, "xm535") && !xmv200_tuning_bpu(t))
    return &chips[3];
  for (unsigned i = 0; i < sizeof(chips) / sizeof(chips[0]); i++)
    if (t->chip && !strcmp(t->chip, chips[i].name))
      return &chips[i];
  return &chips[0];
}

static const struct xmv200_model models[] = {
    {"xm530v200", "xm530v200", NULL, 0, 0, NULL, 0},
    {"xm533", "xm533", NULL, 0, 0, NULL, 0},
    /* mipi_in: 0 after a boot, and no frames from either receiver until it
     * is set (seen on an X6E-WEQ, a D1; the D2's and W1's daemons write it
     * the same way) */
    {"xm535d1", "xm535", NULL, 0, 0, xm535_mclk_pads, N(xm535_mclk_pads),
     .mipi_in = 0x10020d8c},
    /* its libsns has its own tables for some of the D1's modes, and its
     * product (X9-WE2Q) runs its sensors frame-synced on two lanes */
    {"xm535d2", "xm535", "xm535d2", 1, 2, xm535d2_mclk_pads,
     N(xm535d2_mclk_pads), .mipi_in = 0x10020d8c},
    {"xm535w1", "xm535w1", NULL, 0, 0, xm535_mclk_pads, N(xm535_mclk_pads),
     .mipi_in = 0x10020d8c},
    {"xm232", "xm232", NULL, 0, 0, NULL, 0},
};

const struct xmv200_model *xmv200_model_of(const char *chip) {
  for (unsigned i = 0; chip && i < sizeof(models) / sizeof(models[0]); i++)
    if (!strcmp(chip, models[i].name))
      return &models[i];
  return &models[0];
}
