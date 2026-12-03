// SPDX-License-Identifier: GPL-2.0
/*
 * The DVR's decoder runs without VCMD (command buffers), as xm_h265d.ko does
 * by default: what hantro_dec.c and subsys.c reach of hantro_vcmd.c, inert.
 */
#include <linux/errno.h>
#include <linux/fs.h>
#include "hantrodec.h"
#include "subsys.h"

struct vcmd_config vcmd_core_array[MAX_SUBSYS_NUM];
int total_vcmd_core_num;

long hantrovcmd_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
  return -ENOTTY;
}

int hantrovcmd_open(struct inode *inode, struct file *filp)
{
  return 0;
}

int hantrovcmd_release(struct inode *inode, struct file *filp)
{
  return 0;
}
