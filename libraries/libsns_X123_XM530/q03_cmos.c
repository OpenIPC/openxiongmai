/*
 * SOI (JX) Q03, 2304x1296 over 2-lane 10-bit MIPI, chip ID 0x0507 at 0x0a/0x0b
 * (7-bit address 0x40). The vendor's XM530 driver, as its isp daemon in the
 * XM530 50X30-WG firmware (V5.00.R02.20220321, "q03 25fps(@20200610)") has it:
 * the start-up table, the AE/AWB callbacks and the tuning tables are the
 * vendor's. Only its 25 fps product is here; the vendor's 15 fps one (a
 * product info field this SDK's XM_PRODUCT_INFO does not have) is not.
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

#define Q03_LINES 1350   /* VTS at every frame rate; HTS sets the rate */
#define Q03_RX_PIXS 4320 /* the receiver's line, as GetProductInfo sets it */

/* What was last written, so a repeat is skipped. A sensor start (its table)
 * leaves the registers at 25 fps and the gain and exposure at the sensor's
 * reset values, so cmos_get_ae_default, which AE calls after it, clears the
 * sensor's; the receiver's line length is set only at process start. */
static XM_U8 su8Fps = 0xFF;
static XM_U32 su32AGain = 0xFFFF;
static XM_U32 su32IntTime = 0xFFFFFFFF;
static XM_U16 su16FullLines = 0xFFFF;
static XM_U32 su32RxPixs = Q03_RX_PIXS;

static const ISP_CMOS_AGC_TABLE_S g_stIspAgcTable_q03 = {
    /* bvalid */
    1,
    /* 100, 200, 400, 800, 1600, 3200, 6400, 12800, 25600, 51200, 102400,
       204800, 409600, 819200, 1638400, 3276800 */
    /* sharpen_D */
    {0x41, 0x41, 0x40, 0x3C, 0x3A, 0x36, 0x2E, 0x2E, 0x04, 0x04, 0x04, 0x04,
     0x04, 0x04, 0x04, 0x04},
    /* sharpen_Ud */
    {0x40, 0x40, 0x3E, 0x3A, 0x34, 0x30, 0x28, 0x28, 0x04, 0x04, 0x04, 0x04,
     0x04, 0x04, 0x04, 0x04},
    /* sharpen_Kd */
    {0x32, 0x32, 0x30, 0x2E, 0x2C, 0x2C, 0x2A, 0x28, 0x08, 0x08, 0x08, 0x08,
     0x08, 0x08, 0x08, 0x08},
    /* snr_thresh 2DNr */
    {0x01, 0x04, 0x04, 0x08, 0x32, 0x3C, 0x50, 0x64, 0x30, 0x40, 0x40, 0x40,
     0x40, 0x40, 0x40, 0x40},
    /* snr_thresh 3DNr Tf */
    {0x04, 0x05, 0x08, 0x0A, 0x11, 0x18, 0x1A, 0x20, 0x20, 0x19, 0x18, 0x18,
     0x18, 0x18, 0x18, 0x18},
    /* snr_thresh 3DNr Sf */
    {0x00, 0x00, 0x01, 0x04, 0x0C, 0x10, 0x14, 0x18, 0x18, 0x18, 0x18, 0x18,
     0x18, 0x18, 0x10, 0x10},
    /* DyDpc_thresh */
    {0xA0, 0xA0, 0xB4, 0xB4, 0xB6, 0xBC, 0xD0, 0xD8, 0xD8, 0xD8, 0xD8, 0xD8,
     0xD8, 0xD8, 0xD8, 0xD8},
    /* saturation_strength */
    {0xC4, 0xC0, 0xB4, 0xB4, 0xA8, 0x98, 0x50, 0x50, 0x10, 0x10, 0x10, 0x10,
     0x10, 0x10, 0x10, 0x10},
    /* Blc */
    {0x043, 0x043, 0x043, 0x043, 0x043, 0x043, 0x043, 0x043, 0x043, 0x043,
     0x043, 0x043, 0x043, 0x043, 0x043, 0x043},
    /* Y_Tran gamma */
    {0x32, 0x30, 0x30, 0x30, 0x2E, 0x2C, 0x2C, 0x2A, 0x32, 0x32, 0x32, 0x32,
     0x32, 0x32, 0x32, 0x32}};

static const ISP_COLORMATRIX_AUTO_S g_stAwbCcm_q03 = {
    5000,
    {0x0, 0x108, 0xFF99, 0x5F, 0x0, 0xFFEF, 0xB8, 0x59, 0x0, 0x2F, 0xFF50,
     0x177},
    4000,
    {0x0, 0xE8, 0xFFA0, 0x78, 0x0, 0xFFDA, 0xA8, 0x7E, 0x0, 0x6, 0xFF16, 0x1E4},
    2800,
    {0x0, 0xB4, 0xFFC1, 0x8B, 0x0, 0xFFA5, 0xA8, 0xB3, 0x0, 0xFFB1, 0xFE7D,
     0x2D2}};
static const ISP_AWB_CALIBRATION_V2_S gstAwbCal_q03 = {
    {0, 0, 4096, 2728, 4096, 2347, 2434, 4096},
    {4096, 3982, 0, 0, 3997, 2600, 4096, 1187},
    {-694, -4096, -1263, -4096, -3496, -4096, -2686, -2193},
    0xD5,
    0x0,
    0x5AB,
    0x0,
    0xA36,
    {0x0, 0x307, 0x430, 0x4EE, 0x531, 0x59F, 0x63A, 0x671, 0xA36, 0x0, 0x0, 0x0,
     0x0, 0x0, 0x0, 0x0},
    {0x7D0, 0x866, 0xAF0, 0xFA0, 0x1036, 0x1388, 0x1964, 0x1D4C, 0x2EE0, 0x0,
     0x0, 0x0, 0x0, 0x0, 0x0, 0x0},
    {0x6A5, 0x400, 0x6C7, 0x0}};

/* 2304x1296, 25 fps: HTS 1080 (0x20/0x21) x VTS 1350 (0x22/0x23) */
static const XM_U8 gau8SnsInit_q03[][2] = {
    {0x12, 0x40}, {0x48, 0x96}, {0x48, 0x16}, {0x0E, 0x11}, {0x0F, 0x14},
    {0x10, 0x36}, {0x11, 0x80}, {0x0D, 0xB2}, {0x5F, 0x42}, {0x60, 0x2B},
    {0x58, 0x1A}, {0x57, 0x60}, {0x20, 0x38}, {0x21, 0x04}, {0x22, 0x46},
    {0x23, 0x05}, {0x24, 0x42}, {0x25, 0x10}, {0x26, 0x52}, {0x27, 0xAD},
    {0x28, 0x15}, {0x29, 0x03}, {0x2A, 0xA8}, {0x2B, 0x13}, {0x2C, 0x00},
    {0x2D, 0x00}, {0x2E, 0x4A}, {0x2F, 0x64}, {0x41, 0x8A}, {0x42, 0x14},
    {0x47, 0x42}, {0x76, 0x4A}, {0x77, 0x0B}, {0x80, 0x00}, {0xAF, 0x22},
    {0xAB, 0x00}, {0x46, 0x00}, {0x1D, 0x00}, {0x1E, 0x04}, {0x6C, 0x40},
    {0x6E, 0x2C}, {0x70, 0xD9}, {0x71, 0xD0}, {0x72, 0xD5}, {0x73, 0x59},
    {0x74, 0x02}, {0x78, 0x96}, {0x89, 0x01}, {0x6B, 0x20}, {0x86, 0x40},
    {0x31, 0x0A}, {0x32, 0x21}, {0x33, 0x5C}, {0x34, 0x44}, {0x35, 0x40},
    {0x3A, 0xA0}, {0x3B, 0x38}, {0x3C, 0x50}, {0x3D, 0x5B}, {0x3E, 0xFF},
    {0x3F, 0x54}, {0x40, 0xFF}, {0x56, 0xB2}, {0x59, 0x50}, {0x5A, 0x04},
    {0x85, 0x34}, {0x8A, 0x04}, {0x91, 0x08}, {0xA9, 0x08}, {0x9C, 0xE1},
    {0x5B, 0xA0}, {0x5C, 0x80}, {0x5D, 0xEF}, {0x5E, 0x14}, {0x64, 0xE0},
    {0x66, 0x04}, {0x67, 0x77}, {0x68, 0x00}, {0x69, 0x41}, {0x7A, 0xA0},
    {0x8F, 0x91}, {0x9D, 0x70}, {0xAE, 0x30}, {0x13, 0x81}, {0x96, 0x04},
    {0x4A, 0x01}, {0x7E, 0xC9}, {0x50, 0x02}, {0x49, 0x10}, {0x7B, 0x4A},
    {0x7C, 0x0F}, {0x7F, 0x57}, {0x62, 0x21}, {0x90, 0x00}, {0x8C, 0xFF},
    {0x8D, 0xC7}, {0x8E, 0x00}, {0x8B, 0x01}, {0x0C, 0x00}, {0xBB, 0x11},
    {0x6A, 0x12}, {0x65, 0x32}, {0x82, 0x01}, {0xA3, 0x20}, {0xA0, 0x01},
    {0x81, 0x74}, {0xA2, 0xFF}, {0x19, 0x20}, {0x12, 0x00}, {0x48, 0x96},
    {0x48, 0x16}};

static XM_S32 cmos_get_isp_default(ISP_CMOS_DEFAULT_S *pstDef) {
  if (XM_NULL == pstDef) {
    ERR("null pointer when get isp default value!\n");
    return -1;
  }
  pstDef->stGamma.bValid = XM_TRUE;
  XM_MPI_ISP_Memncpy((XM_U8 *)&pstDef->stGamma, (XM_U8 *)&gstIspGamma,
                     sizeof(ISP_CMOS_GAMMA_S));
  XM_MPI_ISP_Memncpy((XM_U8 *)&pstDef->stAgcTbl, (XM_U8 *)&g_stIspAgcTable_q03,
                     sizeof(ISP_CMOS_AGC_TABLE_S));
  return 0;
}

static XM_S32
cmos_get_sensor_max_resolution(ISP_CMOS_SENSOR_MAX_RESOLUTION *pstRes) {
  if (XM_NULL == pstRes) {
    ERR("null pointer when get sensor max resolution \n");
    return -1;
  }
  pstRes->u32MaxWidth = 2304 + 8;
  pstRes->u32MaxHeight = 1296;
  return 0;
}

static XM_VOID cmos_set_pixel_detect(XM_BOOL bEnable) { return; }

/* 0x12 bit 5 mirrors, bit 4 flips; VI moves its window by 5 pixels across
 * for a mirrored picture and 1 line down for a flipped one. */
static XM_S32 cmos_set_mirror_flip(XM_U8 u8Mirror, XM_U8 u8Flip) {
  XM_U32 u32Val;
  XM_U16 u16OfstH = 0, u16OfstV = 0;

  u32Val = sensor_read_register(0x12) & 0xCF;
  if (u8Mirror) {
    u32Val |= 0x20;
    u16OfstH = 5;
  }
  if (u8Flip) {
    u32Val |= 0x10;
    u16OfstV = 1;
  }
  sensor_write_register(0x12, u32Val);
  VI_WinSet(1, u8Mirror, u8Flip, u16OfstH, u16OfstV);
  return XM_SUCCESS;
}

static XM_S32 cmos_get_ae_default(AE_SENSOR_DEFAULT_S *pstAeSnsDft) {
  if (XM_NULL == pstAeSnsDft) {
    ERR("null pointer when get ae default value!\n");
    return -1;
  }
  pstAeSnsDft->u8AeCompensation = 0x39;
  pstAeSnsDft->u32FlickerFreq = 0;
  pstAeSnsDft->u32FullLinesStd = Q03_LINES;
  pstAeSnsDft->u32LinesPer500ms = pstAeSnsDft->u32FullLinesStd * 25 / 2;
  pstAeSnsDft->u32MaxIntTime = pstAeSnsDft->u32FullLinesStd - 4;
  pstAeSnsDft->u32MinIntTime = 2;

  pstAeSnsDft->u32MaxAgain = 15872; /* 15.5x */
  pstAeSnsDft->u32MinAgain = 1024;
  pstAeSnsDft->u32MaxDgain = 1024;
  pstAeSnsDft->u32MinDgain = 1024;

  pstAeSnsDft->u32ISPDgainShift = 8;
  pstAeSnsDft->u32MaxISPDgain = 8 << pstAeSnsDft->u32ISPDgainShift;
  pstAeSnsDft->u32MinISPDgain = 1 << pstAeSnsDft->u32ISPDgainShift;

  pstAeSnsDft->bDelayCfg = XM_TRUE;

  su8Fps = 0xFF;
  su32AGain = 0xFFFF;
  su32IntTime = 0xFFFFFFFF;
  su16FullLines = 0xFFFF;
  return 0;
}

/* Analog gain in 0x00: 2^[6:4] x (1 + [3:0]/16), 1x to 15.5x. */
static XM_VOID cmos_again_calc_table(XM_U32 u32InTimes,
                                     AE_SENSOR_GAININFO_S *pstAeSnsGainInfo) {
  XM_U32 i;
  if (XM_NULL == pstAeSnsGainInfo) {
    ERR("null pointer when get ae sensor gain info value!\n");
    return;
  }
  u32InTimes = u32InTimes >> 6;
  if (u32InTimes < 16)
    u32InTimes = 16;
  for (i = 0; i < 5 && u32InTimes > 31; i++)
    u32InTimes >>= 1;
  pstAeSnsGainInfo->u32GainDb = (i << 4) + u32InTimes - 16;
  pstAeSnsGainInfo->u32SnsTimes = (u32InTimes << i) << 6;
}

static XM_VOID cmos_dgain_calc_table(XM_U32 u32InTimes,
                                     AE_SENSOR_GAININFO_S *pstAeSnsGainInfo) {
  if (XM_NULL == pstAeSnsGainInfo) {
    ERR("cmos_dgain_calc_table failed!\n");
    return;
  }
  pstAeSnsGainInfo->u32SnsTimes = 1024;
  pstAeSnsGainInfo->u32GainDb = 0;
}

static XM_VOID cmos_inttime_update(XM_U32 u32IntTime) {
  if (su32IntTime == u32IntTime)
    return;
  su32IntTime = u32IntTime;
  gu32ShutNow = u32IntTime;
  sensor_write_register(0x01, u32IntTime & 0xFF);
  sensor_write_register(0x02, (u32IntTime >> 8) & 0xFF);
}

static XM_VOID cmos_gains_update(XM_U32 u32Again, XM_U32 u32Dgain) {
  if (su32AGain == u32Again)
    return;
  su32AGain = u32Again;
  sensor_write_register(0x00, u32Again);
}

/* 25 and 30 fps (and 20) at 1350 lines, the line length in 0x20/0x21 with
 * the sensor's timing registers that go with it. */
static XM_VOID cmos_fps_set(XM_U8 u8Fps, AE_SENSOR_DEFAULT_S *pstAeSnsDft) {
  XM_U32 u32Pixs;

  if (su8Fps == u8Fps)
    return;
  su8Fps = u8Fps;
  switch (u8Fps) {
  case 20:
    sensor_write_register(0x20, 0x46);
    sensor_write_register(0x21, 0x05);
    sensor_write_register(0x27, 0x34);
    sensor_write_register(0x29, 0x04);
    sensor_write_register(0x2a, 0x2f);
    sensor_write_register(0x2b, 0x14);
    sensor_write_register(0x4a, 0xe1);
    u32Pixs = 5400;
    break;
  case 25:
    sensor_write_register(0x20, 0x38);
    sensor_write_register(0x21, 0x04);
    sensor_write_register(0x27, 0xad);
    sensor_write_register(0x29, 0x03);
    sensor_write_register(0x2a, 0xa8);
    sensor_write_register(0x2b, 0x13);
    sensor_write_register(0x4a, 0x01);
    u32Pixs = 4320;
    break;
  default:
    sensor_write_register(0x20, 0x84);
    sensor_write_register(0x21, 0x03);
    sensor_write_register(0x27, 0x53);
    sensor_write_register(0x29, 0x03);
    sensor_write_register(0x2a, 0x4e);
    sensor_write_register(0x2b, 0x13);
    sensor_write_register(0x4a, 0x01);
    u32Pixs = 3600;
    u8Fps = 30;
    break;
  }
  gu8Fps = u8Fps;
  if (pstAeSnsDft != NULL) {
    pstAeSnsDft->u32FullLinesStd = Q03_LINES;
    pstAeSnsDft->u32MaxIntTime = Q03_LINES - gu8MaxShutterOfst;
    pstAeSnsDft->u32LinesPer500ms = Q03_LINES * u8Fps / 2;
    gu16FullLines = Q03_LINES;
  }
  /* The vendor tells the MIPI receiver the longer line only at 20 fps (bit
   * 31: a line length, in its clocks, rather than a frame length); 30 fps
   * keeps the 25 fps one. Leaving 20 fps puts that back. */
  if (u8Fps != 20)
    u32Pixs = Q03_RX_PIXS;
  if (su32RxPixs != u32Pixs) {
    su32RxPixs = u32Pixs;
    XM_MPI_MIPI_RefreshFV(0, u32Pixs | 0x80000000);
  }
}

static XM_VOID cmos_slow_framerate_set(XM_U16 u16FullLines,
                                       AE_SENSOR_DEFAULT_S *pstAeSnsDft) {
  XM_U32 u32Lines = u16FullLines;

  if (su16FullLines == u16FullLines)
    return;
  su16FullLines = u16FullLines;
  if (u32Lines >= 4096)
    u32Lines = 4000;
  /* the vendor allows the whole frame here; keep the 4 lines fps_set keeps */
  pstAeSnsDft->u32MaxIntTime = u32Lines - gu8MaxShutterOfst;
  gu16FullLines = u32Lines;
  SysDelay_ms(5);
  if (gu32ShutNow > pstAeSnsDft->u32MaxIntTime)
    cmos_inttime_update(pstAeSnsDft->u32MaxIntTime);
  sensor_write_register(0x23, (u32Lines >> 8) & 0xFF);
  sensor_write_register(0x22, u32Lines & 0xFF);
  XM_MPI_MIPI_RefreshFV(0, u32Lines);
}

static XM_S32 cmos_get_awb_default(AWB_SENSOR_DEFAULT_S *pstAwbSnsDft) {
  if (XM_NULL == pstAwbSnsDft) {
    ERR("null pointer when get awb default value!\n");
    return XM_FAILURE;
  }
  pstAwbSnsDft->pstRbTable = (const AWB_COEF_TABLE_S *)(&gstAwbCal_q03);
  XM_MPI_ISP_Memncpy((XM_U8 *)&(pstAwbSnsDft->stCcm), (XM_U8 *)&g_stAwbCcm_q03,
                     sizeof(ISP_COLORMATRIX_AUTO_S));
  return XM_SUCCESS;
}

XM_U32 sensor_getlist_q03(XM_U16 *pu16Num) {
  DEBUG("------------- q03 25fps(@20200610) ----------------\n");
  *pu16Num = sizeof(gau8SnsInit_q03) / sizeof(gau8SnsInit_q03[0]);
  return (XM_U32)gau8SnsInit_q03;
}

XM_S32
cmos_init_sensor_exp_function_q03(ISP_SENSOR_EXP_FUNC_S *pstSensorExpFunc) {
  pstSensorExpFunc->pfn_cmos_sensor_init = NULL;
  pstSensorExpFunc->pfn_cmos_get_isp_default = cmos_get_isp_default;
  pstSensorExpFunc->pfn_cmos_get_sensor_max_resolution =
      cmos_get_sensor_max_resolution;
  pstSensorExpFunc->pfn_cmos_set_pixel_detect = cmos_set_pixel_detect;
  pstSensorExpFunc->pfn_cmos_set_mirror_flip = cmos_set_mirror_flip;
  return 0;
}

XM_S32 cmos_init_ae_exp_function_q03(AE_SENSOR_EXP_FUNC_S *pstExpFuncs) {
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

XM_S32 cmos_init_awb_exp_function_q03(AWB_SENSOR_EXP_FUNC_S *pstExpFuncs) {
  pstExpFuncs->pfn_cmos_get_awb_default = cmos_get_awb_default;
  return 0;
}
