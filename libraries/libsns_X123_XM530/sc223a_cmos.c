/*
 * SmartSens SC223A, 1920x1080 over 2-lane 10-bit MIPI, chip ID 0xcb3e at
 * 0x3107/0x3108 (7-bit address 0x30). The vendor's XM530 driver, as the isp
 * daemon in the XM530 RH50X20 firmware (V5.00.R02.20220207, "SC223A
 * (@202107_mipi)") has it: the start-up table, the AE/AWB callbacks and the
 * tuning tables are the vendor's, and the gamma is the shared one. Gains are
 * in 1/32 steps, as the vendor's.
 */
#include "mpi_ae.h"
#include "mpi_awb.h"
#include "mpi_isp.h"
#include "mpi_phyvi.h"
#include "xm_awb_comm.h"
#include "xm_comm_isp.h"
#include "xm_comm_sns.h"
#include "xm_sns_ctrl.h"
#include "xm_type.h"

#include "XAx_cmos.h"
#include "xm_print.h"

extern const ISP_CMOS_GAMMA_S gstIspGamma;

#define SC223A_LINES 1125   /* VTS at every frame rate; HTS sets the rate */
#define SC223A_EXP_OFFSET 5 /* the vendor keeps exposure 5 lines short */

/* What was last written, so a repeat is skipped. A sensor start (its table)
 * resets them, so getlist and cmos_get_ae_default clear them. */
static XM_U8 su8Fps = 0xFF;
static XM_U32 su32AGainDb = 0xFFFFFFFF;
static XM_U32 su32DGainDb = 0xFFFFFFFF;
static XM_U16 su16FullLines = 0xFFFF;

static XM_VOID sc223a_clear_cache(XM_VOID) {
  su8Fps = 0xFF;
  su32AGainDb = 0xFFFFFFFF;
  su32DGainDb = 0xFFFFFFFF;
  su16FullLines = 0xFFFF;
  gu32ShutNow = 0;
  gu16FullLines = SC223A_LINES;
}

static const ISP_CMOS_AGC_TABLE_S g_stIspAgcTable_sc223a = {
    /* bvalid */
    1,
    /* sharpen_D */
    {0x30, 0x30, 0x2C, 0x2C, 0x24, 0x20, 0x1C, 0x10, 0x04, 0x04, 0x04, 0x04,
     0x04, 0x04, 0x04, 0x04},
    /* sharpen_Ud */
    {0x30, 0x30, 0x30, 0x2C, 0x28, 0x24, 0x18, 0x10, 0x04, 0x04, 0x04, 0x04,
     0x04, 0x04, 0x04, 0x04},
    /* sharpen_Kd */
    {0x38, 0x38, 0x2E, 0x2C, 0x24, 0x20, 0x1C, 0x10, 0x08, 0x08, 0x08, 0x08,
     0x08, 0x08, 0x08, 0x08},
    /* snr_thresh 2DNr */
    {0x01, 0x02, 0x03, 0x06, 0x09, 0x0D, 0x0F, 0x1C, 0x30, 0x40, 0x40, 0x40,
     0x40, 0x40, 0x40, 0x40},
    /* snr_thresh 3DNr Tf */
    {0x04, 0x05, 0x08, 0x0A, 0x11, 0x14, 0x18, 0x20, 0x20, 0x19, 0x18, 0x18,
     0x18, 0x18, 0x18, 0x18},
    /* snr_thresh 3DNr Sf */
    {0x00, 0x00, 0x01, 0x04, 0x0C, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10,
     0x10, 0x10, 0x10, 0x10},
    /* DyDpc_thresh */
    {0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0xD0, 0xD8, 0xD8, 0xD8, 0xD8, 0xD8,
     0xD8, 0xD8, 0xD8, 0xD8},
    /* saturation_strength */
    {0xAC, 0xAC, 0xA6, 0xA3, 0xA0, 0x9E, 0x8C, 0x7C, 0x20, 0x20, 0x20, 0x20,
     0x20, 0x20, 0x20, 0x20},
    /* Blc */
    {0x104, 0x104, 0x104, 0x104, 0x104, 0x104, 0x104, 0x104, 0x104, 0x104,
     0x104, 0x104, 0x104, 0x104, 0x104, 0x104},
    /* Y_Tran gamma */
    {0x32, 0x32, 0x32, 0x32, 0x32, 0x32, 0x38, 0x38, 0x38, 0x38, 0x28, 0x28,
     0x28, 0x28, 0x28, 0x28}};
static const ISP_COLORMATRIX_AUTO_S g_stAwbCcm_sc223a = {
    5000,
    {0x0, 0x148, 0xFFBB, 0xFFFD, 0x0, 0xFF9F, 0x1AE, 0xFFD1, 0x0, 0xFFFC,
     0xFFC5, 0x13F},
    4000,
    {0x0, 0x16F, 0xFF8D, 0x4, 0x0, 0xFF9A, 0x19E, 0xFFC8, 0x0, 0x14, 0xFF57,
     0x195},
    2800,
    {0x0, 0x11E, 0x6, 0xFFDC, 0x0, 0xFF5C, 0x219, 0xFF8B, 0x0, 0xFFB1, 0xFFC5,
     0x176}};
static const ISP_AWB_CALIBRATION_V2_S gstAwbCal_sc223a = {
    {0, 0, 4096, 3109, 4096, 2350, 801, 4096},
    {4096, 4096, 0, 0, 2952, 3023, 4096, 695},
    {-183, -3745, -1141, -4096, -2374, -4096, -1042, -1614},
    213,
    0,
    1371,
    0,
    2368,
    {0, 558, 703, 1021, 1139, 1268, 1450, 1463, 2368, 0, 0, 0, 0, 0, 0, 0},
    {2000, 2150, 2800, 4000, 4150, 5000, 6500, 7500, 12000, 0, 0, 0, 0, 0, 0,
     0},
    {1789, 1024, 2172, 0}};

static XM_S32 cmos_get_isp_default(ISP_CMOS_DEFAULT_S *pstDef) {
  if (XM_NULL == pstDef) {
    ERR("null pointer when get isp default value!\n");
    return -1;
  }
  pstDef->stGamma.bValid = XM_TRUE;
  XM_MPI_ISP_Memncpy((XM_U8 *)&pstDef->stGamma, (XM_U8 *)&gstIspGamma,
                     sizeof(ISP_CMOS_GAMMA_S));
  XM_MPI_ISP_Memncpy((XM_U8 *)&pstDef->stAgcTbl,
                     (XM_U8 *)&g_stIspAgcTable_sc223a,
                     sizeof(ISP_CMOS_AGC_TABLE_S));
  return 0;
}

static XM_S32
cmos_get_sensor_max_resolution(ISP_CMOS_SENSOR_MAX_RESOLUTION *pstRes) {
  if (XM_NULL == pstRes) {
    ERR("null pointer when get sensor max resolution \n");
    return -1;
  }
  pstRes->u32MaxWidth = 1920;
  pstRes->u32MaxHeight = 1080;
  return 0;
}

static XM_VOID cmos_set_pixel_detect(XM_BOOL bEnable) { return; }

/* 0x3221 bits 2:1 mirror, bits 7:5 flip; VI moves its window by a pixel
 * across for a mirrored picture and a line down for a flipped one. */
static XM_S32 cmos_set_mirror_flip(XM_U8 u8Mirror, XM_U8 u8Flip) {
  XM_U32 u32Val;

  u32Val = sensor_read_register(0x3221);
  if (u8Mirror)
    u32Val |= 0x06;
  else
    u32Val &= ~0x06;
  if (u8Flip)
    u32Val |= 0xE0;
  else
    u32Val &= ~0xE0;
  /* move the window only once the sensor has the new orientation */
  if (sensor_write_register(0x3221, u32Val) != XM_SUCCESS)
    return XM_FAILURE;
  VI_WinSet(1, u8Mirror, u8Flip, u8Mirror ? 1 : 0, u8Flip ? 1 : 0);
  XM_MPI_MIPI_RefreshFV(100, 0);
  return XM_SUCCESS;
}

static XM_S32 cmos_get_ae_default(AE_SENSOR_DEFAULT_S *pstAeSnsDft) {
  if (XM_NULL == pstAeSnsDft) {
    ERR("null pointer when get ae default value!\n");
    return -1;
  }
  pstAeSnsDft->u8AeCompensation = 0x39;
  pstAeSnsDft->u32FlickerFreq = 0;
  pstAeSnsDft->u32FullLinesStd = SC223A_LINES;
  pstAeSnsDft->u32LinesPer500ms = SC223A_LINES * 25 / 2;
  pstAeSnsDft->u32MaxIntTime = SC223A_LINES - SC223A_EXP_OFFSET;
  pstAeSnsDft->u32MinIntTime = 1;

  pstAeSnsDft->u32MaxAgain = 1854; /* 57.9x */
  pstAeSnsDft->u32MinAgain = 32;
  pstAeSnsDft->u32MaxDgain = 64; /* 2x */
  pstAeSnsDft->u32MinDgain = 32;

  pstAeSnsDft->u32ISPDgainShift = 8;
  pstAeSnsDft->u32MaxISPDgain = 8 << pstAeSnsDft->u32ISPDgainShift;
  pstAeSnsDft->u32MinISPDgain = 1 << pstAeSnsDft->u32ISPDgainShift;

  pstAeSnsDft->bDelayCfg = XM_TRUE;

  sc223a_clear_cache();
  return 0;
}

/* Analog gain: seven steps, each a code in 0x3e09. */
static const XM_U32 gau32AgainTimes_sc223a[7] = {32,  57,  115, 231,
                                                 463, 926, 1853};
static const XM_U8 gau8AgainReg_sc223a[7] = {0x00, 0x40, 0x48, 0x49,
                                             0x4b, 0x4f, 0x5f};

static XM_VOID cmos_again_calc_table(XM_U32 u32InTimes,
                                     AE_SENSOR_GAININFO_S *pstAeSnsGainInfo) {
  XM_U32 i;

  if (XM_NULL == pstAeSnsGainInfo)
    return;
  if (u32InTimes < 32)
    u32InTimes = 32;
  else if (u32InTimes > 1854)
    u32InTimes = 1854;
  for (i = 1; i < 7; i++)
    if (u32InTimes < gau32AgainTimes_sc223a[i])
      break;
  pstAeSnsGainInfo->u32GainDb = i - 1;
  pstAeSnsGainInfo->u32SnsTimes = gau32AgainTimes_sc223a[i - 1];
}

/* Digital gain: 0x3e06 coarse doublings (0, 1, 3), 0x3e07 fine 0x80-0xfc. */
static XM_VOID cmos_dgain_calc_table(XM_U32 u32InTimes,
                                     AE_SENSOR_GAININFO_S *pstAeSnsGainInfo) {
  XM_U32 i = 0, u32Coarse = 0;

  if (XM_NULL == pstAeSnsGainInfo)
    return;
  if (u32InTimes < 32)
    u32InTimes = 32;
  else if (u32InTimes > 128)
    u32InTimes = 128;
  while (u32InTimes > 63 && i < 6) {
    u32InTimes >>= 1;
    u32Coarse = (u32Coarse << 1) | 1;
    i++;
  }
  pstAeSnsGainInfo->u32GainDb = (u32Coarse << 16) | (u32InTimes << 2);
  pstAeSnsGainInfo->u32SnsTimes = u32InTimes << i;
}

/* Each setter records what it wrote only once every write of it went
 * through, so a failed or partly applied update is sent again in full. */

/* Exposure in half lines in 0x3e00 (bits 19:16), 0x3e01, 0x3e02 [7:4]. */
static XM_VOID cmos_inttime_update(XM_U32 u32IntTime) {
  XM_U32 u32Half;
  XM_S32 s32Ret = XM_SUCCESS;

  if (gu32ShutNow == u32IntTime)
    return;
  u32Half = u32IntTime * 2;
  s32Ret |= sensor_write_register(0x3e00, (u32Half >> 12) & 0xFF);
  s32Ret |= sensor_write_register(0x3e01, (u32Half >> 4) & 0xFF);
  s32Ret |= sensor_write_register(0x3e02, (u32Half << 4) & 0xFF);
  gu32ShutNow = (s32Ret == XM_SUCCESS) ? u32IntTime : 0;
}

static XM_VOID cmos_gains_update(XM_U32 u32Again, XM_U32 u32Dgain) {
  XM_S32 s32Ret = XM_SUCCESS;

  if (su32AGainDb == u32Again && su32DGainDb == u32Dgain)
    return;
  s32Ret |= sensor_write_register(
      0x3e09, gau8AgainReg_sc223a[u32Again > 6 ? 6 : u32Again]);
  s32Ret |= sensor_write_register(0x3e06, (u32Dgain >> 16) & 0xFF);
  s32Ret |= sensor_write_register(0x3e07, u32Dgain & 0xFF);
  if (s32Ret == XM_SUCCESS) {
    su32AGainDb = u32Again;
    su32DGainDb = u32Dgain;
  } else {
    su32AGainDb = 0xFFFFFFFF;
    su32DGainDb = 0xFFFFFFFF;
  }
}

/* 1125 lines at every rate, the line length in 0x320c/0x320d (74.25 MHz).
 * The vendor sets 3300 for 30 fps, which runs at 20; 2200 is 30. A new rate
 * also puts the frame back to 1125 lines, which slow shutter may have
 * lengthened (the vendor leaves it). A repeat of the rate in place does
 * nothing, so it doesn't undo AE's slow shutter. */
static XM_VOID cmos_fps_set(XM_U8 u8Fps, AE_SENSOR_DEFAULT_S *pstAeSnsDft) {
  XM_U32 u32Pixs;
  XM_S32 s32Ret = XM_SUCCESS;

  switch (u8Fps) {
  case 12:
    u32Pixs = 5280;
    break;
  case 15:
    u32Pixs = 4400;
    break;
  case 25:
    u32Pixs = 2640;
    break;
  case 30:
    u32Pixs = 2200;
    break;
  default:
    return;
  }
  if (su8Fps == u8Fps)
    return;
  if (pstAeSnsDft != NULL) {
    pstAeSnsDft->u32FullLinesStd = SC223A_LINES;
    pstAeSnsDft->u32MaxIntTime = SC223A_LINES - SC223A_EXP_OFFSET;
    pstAeSnsDft->u32LinesPer500ms = SC223A_LINES * u8Fps / 2;
  }
  /* shorten the exposure before the frame */
  if (gu32ShutNow > SC223A_LINES - SC223A_EXP_OFFSET)
    cmos_inttime_update(SC223A_LINES - SC223A_EXP_OFFSET);
  s32Ret |= sensor_write_register(0x320c, (u32Pixs >> 8) & 0xFF);
  s32Ret |= sensor_write_register(0x320d, u32Pixs & 0xFF);
  s32Ret |= sensor_write_register(0x320e, (SC223A_LINES >> 8) & 0xFF);
  s32Ret |= sensor_write_register(0x320f, SC223A_LINES & 0xFF);
  if (s32Ret != XM_SUCCESS) {
    su8Fps = 0xFF; /* send it all again next time */
    su16FullLines = 0xFFFF;
    return;
  }
  su8Fps = u8Fps;
  su16FullLines = SC223A_LINES;
  gu16FullLines = SC223A_LINES;
  gu8Fps = u8Fps;
  /* bit 31: a line length, in the receiver's clocks; then the frame */
  XM_MPI_MIPI_RefreshFV(0, u32Pixs | 0x80000000);
  XM_MPI_MIPI_RefreshFV(0, SC223A_LINES);
}

static XM_VOID cmos_slow_framerate_set(XM_U16 u16FullLines,
                                       AE_SENSOR_DEFAULT_S *pstAeSnsDft) {
  XM_U32 u32Lines = u16FullLines;
  XM_S32 s32Ret = XM_SUCCESS;

  if (su16FullLines == u16FullLines)
    return;
  if (u32Lines >= 4096)
    u32Lines = 4000;
  pstAeSnsDft->u32MaxIntTime = u32Lines - SC223A_EXP_OFFSET;
  SysDelay_ms(100);
  if (gu32ShutNow > pstAeSnsDft->u32MaxIntTime)
    cmos_inttime_update(pstAeSnsDft->u32MaxIntTime);
  s32Ret |= sensor_write_register(0x320e, (u32Lines >> 8) & 0xFF);
  s32Ret |= sensor_write_register(0x320f, u32Lines & 0xFF);
  if (s32Ret != XM_SUCCESS) {
    su16FullLines = 0xFFFF;
    return;
  }
  su16FullLines = u16FullLines;
  gu16FullLines = u32Lines;
  XM_MPI_MIPI_RefreshFV(0, u32Lines);
}

static XM_S32 cmos_get_awb_default(AWB_SENSOR_DEFAULT_S *pstAwbSnsDft) {
  if (XM_NULL == pstAwbSnsDft) {
    ERR("null pointer when get awb default value!\n");
    return XM_FAILURE;
  }
  pstAwbSnsDft->pstRbTable = (const AWB_COEF_TABLE_S *)(&gstAwbCal_sc223a);
  XM_MPI_ISP_Memncpy((XM_U8 *)&(pstAwbSnsDft->stCcm),
                     (XM_U8 *)&g_stAwbCcm_sc223a,
                     sizeof(ISP_COLORMATRIX_AUTO_S));
  return XM_SUCCESS;
}

/* 1928x1088, HTS and VTS left at their reset values until fps_set; the
 * vendor's list ends in a 50 ms wait (the 0xF5/0x5A marker, then the time).
 * The vendor's list doesn't reset the sensor (its probe does): the soft
 * reset first is ours, so a start without a probe doesn't keep the frame
 * length, exposure and gains of the last run while the driver assumes
 * reset values. */
static const XM_U16 gau16SnsInit_sc223a[][2] = {
    {0x0103, 0x01}, {0x0100, 0x00}, {0x36e9, 0x80}, {0x37f9, 0x80},
    {0x301f, 0x19}, {0x30b8, 0x44}, {0x3200, 0x00}, {0x3201, 0x00},
    {0x3202, 0x00}, {0x3203, 0x00}, {0x3204, 0x07}, {0x3205, 0x87},
    {0x3206, 0x04}, {0x3207, 0x3f}, {0x3208, 0x07}, {0x3209, 0x88},
    {0x320a, 0x04}, {0x320b, 0x40}, {0x3210, 0x00}, {0x3211, 0x00},
    {0x3212, 0x00}, {0x3213, 0x08}, {0x3227, 0x00}, {0x3250, 0x40},
    {0x3253, 0x0c}, {0x3281, 0x80}, {0x3301, 0x06}, {0x3302, 0x12},
    {0x3306, 0x80}, {0x3309, 0x60}, {0x330a, 0x00}, {0x330b, 0xe0},
    {0x330d, 0x20}, {0x3314, 0x15}, {0x331e, 0x41}, {0x331f, 0x51},
    {0x3320, 0x0a}, {0x3326, 0x0e}, {0x3333, 0x10}, {0x3334, 0x40},
    {0x335d, 0x60}, {0x335e, 0x06}, {0x335f, 0x08}, {0x3364, 0x56},
    {0x337a, 0x06}, {0x337b, 0x0e}, {0x337c, 0x02}, {0x337d, 0x0a},
    {0x3390, 0x03}, {0x3391, 0x0f}, {0x3392, 0x1f}, {0x3393, 0x06},
    {0x3394, 0x06}, {0x3395, 0x06}, {0x3396, 0x48}, {0x3397, 0x4b},
    {0x3398, 0x5f}, {0x3399, 0x06}, {0x339a, 0x06}, {0x339b, 0x92},
    {0x339c, 0x92}, {0x33a2, 0x04}, {0x33a3, 0x0a}, {0x33ad, 0x1c},
    {0x33af, 0x40}, {0x33b1, 0x80}, {0x33b3, 0x20}, {0x349f, 0x02},
    {0x34a6, 0x48}, {0x34a7, 0x4b}, {0x34a8, 0x20}, {0x34a9, 0x20},
    {0x34f8, 0x5f}, {0x34f9, 0x10}, {0x3616, 0xac}, {0x3630, 0xc0},
    {0x3631, 0x86}, {0x3632, 0x26}, {0x3633, 0x32}, {0x3637, 0x29},
    {0x363a, 0x84}, {0x363b, 0x04}, {0x363c, 0x08}, {0x3641, 0x3a},
    {0x364f, 0x39}, {0x3670, 0xce}, {0x3674, 0xc0}, {0x3675, 0xc0},
    {0x3676, 0xc0}, {0x3677, 0x86}, {0x3678, 0x8b}, {0x3679, 0x8c},
    {0x367c, 0x4b}, {0x367d, 0x5f}, {0x367e, 0x4b}, {0x367f, 0x5f},
    {0x3690, 0x42}, {0x3691, 0x43}, {0x3692, 0x63}, {0x3699, 0x86},
    {0x369a, 0x92}, {0x369b, 0xa4}, {0x369c, 0x48}, {0x369d, 0x4b},
    {0x36a2, 0x4b}, {0x36a3, 0x4f}, {0x370f, 0x01}, {0x3721, 0x6c},
    {0x3722, 0x09}, {0x3725, 0xa4}, {0x37b0, 0x09}, {0x37b1, 0x09},
    {0x37b2, 0x05}, {0x37b3, 0x48}, {0x37b4, 0x5f}, {0x3900, 0x19},
    {0x3901, 0x02}, {0x3905, 0xb8}, {0x391b, 0x82}, {0x391c, 0x00},
    {0x391f, 0x04}, {0x3928, 0xc3}, {0x3933, 0x81}, {0x3934, 0x4c},
    {0x393f, 0xff}, {0x3940, 0x73}, {0x3942, 0x01}, {0x3943, 0x4d},
    {0x3946, 0x20}, {0x3957, 0x86}, {0x3e01, 0x8c}, {0x3e28, 0xc4},
    {0x440e, 0x02}, {0x4501, 0xc0}, {0x4509, 0x14}, {0x4518, 0x00},
    {0x451b, 0x0a}, {0x4800, 0x44}, {0x501c, 0x00}, {0x501d, 0x60},
    {0x501e, 0x00}, {0x501f, 0x40}, {0x5799, 0x06}, {0x5ae0, 0xfe},
    {0x5ae1, 0x40}, {0x5ae2, 0x38}, {0x5ae3, 0x30}, {0x5ae4, 0x28},
    {0x5ae5, 0x38}, {0x5ae6, 0x30}, {0x5ae7, 0x28}, {0x5ae8, 0x3f},
    {0x5ae9, 0x34}, {0x5aea, 0x2c}, {0x5aeb, 0x3f}, {0x5aec, 0x34},
    {0x5aed, 0x2c}, {0x5aee, 0xfe}, {0x5aef, 0x40}, {0x5af4, 0x38},
    {0x5af5, 0x30}, {0x5af6, 0x28}, {0x5af7, 0x38}, {0x5af8, 0x30},
    {0x5af9, 0x28}, {0x5afa, 0x3f}, {0x5afb, 0x34}, {0x5afc, 0x2c},
    {0x5afd, 0x3f}, {0x5afe, 0x34}, {0x5aff, 0x2c}, {0x36e9, 0x20},
    {0x37f9, 0x27}, {0x0100, 0x01}, {0xF5, 0xA5}, /* sleep marker */
    {0x5A, 0x5F},   {0x00, 50},                   /* 50 ms */
};

XM_U32 sensor_getlist_sc223a(XM_U16 *pu16Num) {
  /* sensor_init() writes this list, which resets the sensor */
  sc223a_clear_cache();
  DEBUG("------------- SC223A (@202107_mipi) ----------------\n");
  *pu16Num = sizeof(gau16SnsInit_sc223a) / sizeof(gau16SnsInit_sc223a[0]);
  return (XM_U32)gau16SnsInit_sc223a;
}

XM_S32
cmos_init_sensor_exp_function_sc223a(ISP_SENSOR_EXP_FUNC_S *pstSensorExpFunc) {
  pstSensorExpFunc->pfn_cmos_sensor_init = NULL;
  pstSensorExpFunc->pfn_cmos_get_isp_default = cmos_get_isp_default;
  pstSensorExpFunc->pfn_cmos_get_sensor_max_resolution =
      cmos_get_sensor_max_resolution;
  pstSensorExpFunc->pfn_cmos_set_pixel_detect = cmos_set_pixel_detect;
  pstSensorExpFunc->pfn_cmos_set_mirror_flip = cmos_set_mirror_flip;
  return 0;
}

XM_S32 cmos_init_ae_exp_function_sc223a(AE_SENSOR_EXP_FUNC_S *pstExpFuncs) {
  pstExpFuncs->pfn_cmos_get_ae_default = cmos_get_ae_default;
  pstExpFuncs->pfn_cmos_fps_set = cmos_fps_set;
  pstExpFuncs->pfn_cmos_fps_get = NULL;
  pstExpFuncs->pfn_cmos_slow_framerate_set = cmos_slow_framerate_set;
  pstExpFuncs->pfn_cmos_inttime_update = cmos_inttime_update;
  pstExpFuncs->pfn_cmos_gains_update = cmos_gains_update;
  pstExpFuncs->pfn_cmos_shut_calc_table = NULL;
  pstExpFuncs->pfn_cmos_again_calc_table = cmos_again_calc_table;
  pstExpFuncs->pfn_cmos_dgain_calc_table = cmos_dgain_calc_table;
  return 0;
}

XM_S32 cmos_init_awb_exp_function_sc223a(AWB_SENSOR_EXP_FUNC_S *pstExpFuncs) {
  pstExpFuncs->pfn_cmos_get_awb_default = cmos_get_awb_default;
  return 0;
}
