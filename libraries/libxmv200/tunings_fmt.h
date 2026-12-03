/* SPDX-License-Identifier: MIT */
/*
 * The sensor tunings of a chip family as a file (<family>.bin), which
 * libxmv200 loads at run time (tunings.c) instead of carrying every
 * family's in its code. tools/xmv200-tunings makes the files from the
 * generated sns_*_tuning.c, and checks that one loads back to exactly them.
 *
 * Little endian, every item 4-byte aligned. An offset is from the start of
 * the file, 0 for none; a string is NUL-terminated.
 *
 *   header       XMV200_TF_HDR words
 *   entries      n_entries x XMV200_TF_ENT words: the sensors (the
 *                registry's) and the DVP pairs (flag XMV200_TF_DVP_PAIR)
 *   tunings      XMV200_TF_T words each (the T_ indices below)
 *   their items  regs (struct xmv200_reg: two words), sensor registers (a
 *                halfword register, a byte value, a zero byte), buffers
 *                (XMV200_TF_BUF words), runs (XMV200_TF_RUN), blocks
 *                (XMV200_TF_BLK), the program (halfwords), blobs; an item
 *                the same as one before it is stored once
 */
#ifndef XMV200_TUNINGS_FMT_H
#define XMV200_TUNINGS_FMT_H

#define XMV200_TF_MAGIC0 0x30324d58u /* "XM20" */
#define XMV200_TF_MAGIC1 0x4e555430u /* "0TUN" */
#define XMV200_TF_VERSION 1

/* header words */
enum {
  XMV200_TF_H_MAGIC0,
  XMV200_TF_H_MAGIC1,
  XMV200_TF_H_VERSION,
  XMV200_TF_H_FAMILY, /* string */
  XMV200_TF_H_SIZE,   /* the file's */
  XMV200_TF_H_N_ENTRIES,
  XMV200_TF_H_ENTRIES,
  XMV200_TF_HDR
};

/* an entry */
enum {
  XMV200_TF_E_CHIP_ID,
  XMV200_TF_E_NAME, /* string */
  XMV200_TF_E_TUNING,
  XMV200_TF_E_FLAGS,
  XMV200_TF_ENT
};
#define XMV200_TF_DVP_PAIR 1

/* the most buffers a tuning's ISP program can allocate (isp.c MAX_BUFS) */
#define XMV200_TF_MAX_BUFS 16

/* a buffer: name (string), size */
#define XMV200_TF_BUF 2
/* a sensor run: its registers, their count */
#define XMV200_TF_RUN 2
/* a block: cmd, data, size, raw, then 16 patches of two words (off | buf
 * << 16 | shift << 24, rel) */
#define XMV200_TF_BLK (4 + 2 * 16)

/* a tuning: struct xmv200_sns_tuning, field by field */
enum {
  XMV200_TF_T_CHIP, /* string */
  XMV200_TF_T_WIDTH,
  XMV200_TF_T_HEIGHT,
  XMV200_TF_T_SNS_CLK,                     /* 2 */
  XMV200_TF_T_PLL = XMV200_TF_T_SNS_CLK + 2, /* 2 offsets */
  XMV200_TF_T_N_PLL = XMV200_TF_T_PLL + 2,   /* 2 */
  XMV200_TF_T_MIPI = XMV200_TF_T_N_PLL + 2,
  XMV200_TF_T_N_MIPI,
  XMV200_TF_T_MIPI_CTRL,
  XMV200_TF_T_VI_SYNC,
  XMV200_TF_T_COMM,                                 /* 14 */
  XMV200_TF_T_CHN_INIT = XMV200_TF_T_COMM + 14,     /* 20 */
  XMV200_TF_T_N_CHN_INIT = XMV200_TF_T_CHN_INIT + 20,
  XMV200_TF_T_CHN_ATTR,                             /* 7 */
  XMV200_TF_T_CHN_SIZE = XMV200_TF_T_CHN_ATTR + 7,  /* 12 */
  XMV200_TF_T_N_CHN_SIZE = XMV200_TF_T_CHN_SIZE + 12,
  XMV200_TF_T_DGAIN,
  XMV200_TF_T_GAIN, /* 4 */
  XMV200_TF_T_LDC = XMV200_TF_T_GAIN + 4, /* 12 */
  XMV200_TF_T_SEL = XMV200_TF_T_LDC + 12, /* 7 */
  XMV200_TF_T_BUFS = XMV200_TF_T_SEL + 7,
  XMV200_TF_T_N_BUFS,
  XMV200_TF_T_RUNS,
  XMV200_TF_T_N_RUNS,
  XMV200_TF_T_EXP_LINES,
  XMV200_TF_T_PROGRAM,
  XMV200_TF_T_N_PROGRAM,
  XMV200_TF_T_BLOCKS,
  XMV200_TF_T_N_BLOCKS, /* the program's highest block + 1 */
  XMV200_TF_T_PAGE,
  XMV200_TF_T_PAGE_SIZE,
  XMV200_TF_T_LDC_TABLE,
  XMV200_TF_T_LDC_SIZE,
  XMV200_TF_T
};

#endif
