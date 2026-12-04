// SPDX-License-Identifier: GPL-2.0-or-later
/*****************************************************************************
 *    The GPL License (GPL)
 *
 *    Copyright (c) 2015-2017, VeriSilicon Inc.
 *    Copyright (c) 2011-2014, Google Inc.
 *
 *    This program is free software; you can redistribute it and/or
 *    modify it under the terms of the GNU General Public License
 *    as published by the Free Software Foundation; either version 2
 *    of the License, or (at your option) any later version.
 *
 *    This program is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU General Public License for more details.
 *
 *    You may obtain a copy of the GNU General Public License
 *    Version 2 or later at the following locations:
 *    http://www.opensource.org/licenses/gpl-license.html
 *    http://www.gnu.org/copyleft/gpl.html
 *****************************************************************************/
/*
 * The XM8520D DVR's HEVC/H.264/JPEG decoder (a VeriSilicon VC8000D with its
 * post-processor), /dev/h265d: a drop-in replacement for its xm_h265d.ko
 * (built as open_h265d.ko with H265D_CHIP=xm8520d).
 *
 * This is VeriSilicon's hantrodec driver as NXP publishes it under the GPL
 * in linux-imx (drivers/mxc/hantro/hantrodec.c, imx_4.9.88_2.0.0_ga), the
 * generation xm_h265d.ko was built from (its default core base is NXP's
 * 0x38300000). The VC8000D parts xm_h265d.ko adds follow VeriSilicon's
 * later driver (MIT / GPL-2.0-or-later, see hantro_dec.c here): the ID
 * 0x8001, its configuration registers, and the post-processor at +0x800
 * taken as a second ("aux") core of the first ("main"), each hidden while
 * the other is reserved.
 *
 * What changed from NXP's file, for the DVR and Linux 3.10: a module (no
 * platform device, clocks, regulator, thermal or runtime power management)
 * with the misc device "h265d"; the decoder's clock enabled in the CRG
 * (0x20000120 bit 1) at load; base_port (0x21100000), multicorebase and irq
 * (108) as parameters; 437 registers a core (1748 bytes); and, as
 * xm_h265d.ko has them, struct core_desc with a register index and three
 * ioctls more (22, 23 one register written / read, 24 the build ID).
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/sched.h>
#include <linux/semaphore.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

/* the ioctls, as xm_h265d.ko's hantrodec.h */
struct core_desc {
	__u32 id;	/* id of the core */
	__u32 *regs;	/* pointer to user registers */
	__u32 size;	/* size of register space */
	__u32 reg_id;	/* the register read or written alone */
};

#define HANTRODEC_IOC_MAGIC  'k'
#define HANTRODEC_PP_INSTANCE		_IO(HANTRODEC_IOC_MAGIC, 1)
#define HANTRODEC_HW_PERFORMANCE	_IO(HANTRODEC_IOC_MAGIC, 2)
#define HANTRODEC_IOCGHWOFFSET		_IOR(HANTRODEC_IOC_MAGIC, 3, unsigned long *)
#define HANTRODEC_IOCGHWIOSIZE		_IOR(HANTRODEC_IOC_MAGIC, 4, unsigned int *)
#define HANTRODEC_IOC_CLI		_IO(HANTRODEC_IOC_MAGIC, 5)
#define HANTRODEC_IOC_STI		_IO(HANTRODEC_IOC_MAGIC, 6)
#define HANTRODEC_IOC_MC_OFFSETS	_IOR(HANTRODEC_IOC_MAGIC, 7, unsigned long *)
#define HANTRODEC_IOC_MC_CORES		_IOR(HANTRODEC_IOC_MAGIC, 8, unsigned int *)
#define HANTRODEC_IOCS_DEC_PUSH_REG	_IOW(HANTRODEC_IOC_MAGIC, 9, struct core_desc *)
#define HANTRODEC_IOCS_PP_PUSH_REG	_IOW(HANTRODEC_IOC_MAGIC, 10, struct core_desc *)
#define HANTRODEC_IOCH_DEC_RESERVE	_IO(HANTRODEC_IOC_MAGIC, 11)
#define HANTRODEC_IOCT_DEC_RELEASE	_IO(HANTRODEC_IOC_MAGIC, 12)
#define HANTRODEC_IOCQ_PP_RESERVE	_IO(HANTRODEC_IOC_MAGIC, 13)
#define HANTRODEC_IOCT_PP_RELEASE	_IO(HANTRODEC_IOC_MAGIC, 14)
#define HANTRODEC_IOCX_DEC_WAIT		_IOWR(HANTRODEC_IOC_MAGIC, 15, struct core_desc *)
#define HANTRODEC_IOCX_PP_WAIT		_IOWR(HANTRODEC_IOC_MAGIC, 16, struct core_desc *)
#define HANTRODEC_IOCS_DEC_PULL_REG	_IOWR(HANTRODEC_IOC_MAGIC, 17, struct core_desc *)
#define HANTRODEC_IOCS_PP_PULL_REG	_IOWR(HANTRODEC_IOC_MAGIC, 18, struct core_desc *)
#define HANTRODEC_IOCG_CORE_WAIT	_IOR(HANTRODEC_IOC_MAGIC, 19, int *)
#define HANTRODEC_IOX_ASIC_ID		_IOWR(HANTRODEC_IOC_MAGIC, 20, __u32 *)
#define HANTRODEC_IOCG_CORE_ID		_IOR(HANTRODEC_IOC_MAGIC, 21, unsigned long)
#define HANTRODEC_IOCS_DEC_WRITE_REG	_IOW(HANTRODEC_IOC_MAGIC, 22, struct core_desc *)
#define HANTRODEC_IOCS_DEC_READ_REG	_IOWR(HANTRODEC_IOC_MAGIC, 23, struct core_desc *)
#define HANTRODEC_IOX_ASIC_BUILD_ID	_IOWR(HANTRODEC_IOC_MAGIC, 24, __u32 *)
#define HANTRODEC_DEBUG_STATUS		_IO(HANTRODEC_IOC_MAGIC, 29)
#define HANTRODEC_IOC_MAXNR 29

/* the registers */
#define DEC_REGS		437	/* a core's, pushed and pulled */
#define DEC_PULL_REGS		337	/* what a pull hands back */
#define DEC_IO_SIZE		(DEC_REGS * 4)
#define PP_FIRST_REG		60
#define PP_REGS			41	/* 60..100 */
#define REG_IRQ_STAT_DEC	1
#define REG_SYNTH_CFG		50
#define REG_SYNTH_CFG_2		54
#define REG_SYNTH_CFG_3		56
#define REG_G2_CFG		23
#define REG_G2_PP_CFG		60
#define REG_G1_PP_CFG		100
#define REG_VC8000D_PP_CFG	260
#define REG_BUILD_ID		309
#define DEC_E			0x01
#define DEC_IRQ_DISABLE		0x10
#define DEC_ABORT		0x20
#define DEC_IRQ			0x100
#define PP_E			0x01

#define IS_G1(id)		((id) == 0x6731)
#define IS_G2(id)		((id) == 0x6732)
#define IS_VC8000D(id)		((id) == 0x8001)

/* the formats, bits of a core's configuration */
#define DWL_CLIENT_TYPE_H264_DEC	1U
#define DWL_CLIENT_TYPE_MPEG4_DEC	2U
#define DWL_CLIENT_TYPE_JPEG_DEC	3U
#define DWL_CLIENT_TYPE_PP		4U
#define DWL_CLIENT_TYPE_VC1_DEC		5U
#define DWL_CLIENT_TYPE_MPEG2_DEC	6U
#define DWL_CLIENT_TYPE_VP6_DEC		7U
#define DWL_CLIENT_TYPE_AVS_DEC		8U
#define DWL_CLIENT_TYPE_RV_DEC		9U
#define DWL_CLIENT_TYPE_VP8_DEC		10U
#define DWL_CLIENT_TYPE_VP9_DEC		11U
#define DWL_CLIENT_TYPE_HEVC_DEC	12U

#define HXDEC_MAX_CORES		4
#define CRG_DEC_CLK		0x20000120 /* bit 1 the decoder's clock */
#define PP_AUX_OFFSET		0x800

static ulong base_port = 0x21100000;
module_param(base_port, ulong, 0);
/* NXP's default, as theirs */
static ulong multicorebase[HXDEC_MAX_CORES] = { 0x38300000, -1, -1, -1 };
static int elements = 2;
module_param_array(multicorebase, ulong, &elements, 0);
static int irq[HXDEC_MAX_CORES] = { 108, -1, -1, -1 };
module_param_array(irq, int, NULL, 0);

/* here's all the must remember stuff */
typedef struct {
	unsigned int iosize[HXDEC_MAX_CORES];
	u32 __iomem *hwregs[HXDEC_MAX_CORES];
	int irq[HXDEC_MAX_CORES];
	int hw_id[HXDEC_MAX_CORES];
	int cores;
} hantrodec_t;

static hantrodec_t hantrodec_data;
static ulong multicorebase_actual[HXDEC_MAX_CORES];
static unsigned int iosize[HXDEC_MAX_CORES] = { DEC_IO_SIZE, -1, -1, -1 };

static struct {
	u32 cfg[HXDEC_MAX_CORES];		/* the formats it has */
	u32 cfg_backup[HXDEC_MAX_CORES];
	int its_main_core_id[HXDEC_MAX_CORES];	/* an aux core's main */
	int its_aux_core_id[HXDEC_MAX_CORES];	/* a main core's aux */
} config;

static u32 dec_regs[HXDEC_MAX_CORES][DEC_REGS];
static struct semaphore dec_core_sem;
static struct semaphore pp_core_sem;

static int dec_irq;
static int pp_irq;

static atomic_t irq_rx = ATOMIC_INIT(0);
static atomic_t irq_tx = ATOMIC_INIT(0);

static struct file *dec_owner[HXDEC_MAX_CORES];
static struct file *pp_owner[HXDEC_MAX_CORES];

static DEFINE_SPINLOCK(owner_lock);

static DECLARE_WAIT_QUEUE_HEAD(dec_wait_queue);
static DECLARE_WAIT_QUEUE_HEAD(pp_wait_queue);
static DECLARE_WAIT_QUEUE_HEAD(hw_queue);

static u32 rd(hantrodec_t *dev, int c, int reg)
{
	return ioread32(dev->hwregs[c] + reg);
}

static void wr(hantrodec_t *dev, int c, int reg, u32 v)
{
	iowrite32(v, dev->hwregs[c] + reg);
}

/* bit b's field of width mask set: format f */
#define HAS(reg, b, mask, f, what)					\
	do {								\
		if (((reg) >> (b)) & (mask)) {				\
			pr_info("hantrodec: core[%d] has %s\n", c, what); \
			config.cfg[c] |= 1 << (f);			\
		}							\
	} while (0)

/* the formats of a G1 or VC8000D: the same registers */
static void read_dec_formats(hantrodec_t *dev, int c, bool vc8000d)
{
	u32 reg = rd(dev, c, REG_SYNTH_CFG);

	HAS(reg, 24, 3, DWL_CLIENT_TYPE_H264_DEC, "H264");
	if (vc8000d)
		HAS(reg, 20, 1, DWL_CLIENT_TYPE_H264_DEC, "H264HIGH10");
	HAS(reg, 28, 1, DWL_CLIENT_TYPE_JPEG_DEC, "JPEG");
	HAS(reg, 17, 1, DWL_CLIENT_TYPE_JPEG_DEC, "HJPEG");
	HAS(reg, 26, 3, DWL_CLIENT_TYPE_MPEG4_DEC, "MPEG4");
	HAS(reg, 29, 3, DWL_CLIENT_TYPE_VC1_DEC, "VC1");
	HAS(reg, 31, 1, DWL_CLIENT_TYPE_MPEG2_DEC, "MPEG2");
	HAS(reg, 23, 1, DWL_CLIENT_TYPE_VP6_DEC, "VP6");

	reg = rd(dev, c, REG_SYNTH_CFG_2);
	/* VP7 and WebP are part of VP8 */
	if (reg & (1 << 23))
		pr_info("hantrodec: core[%d] has VP8\n", c);
	if (reg & (1 << 24))
		pr_info("hantrodec: core[%d] has VP7\n", c);
	if (reg & (1 << 19))
		pr_info("hantrodec: core[%d] has WebP\n", c);
	if (reg & 0x1880000)
		config.cfg[c] |= 1 << DWL_CLIENT_TYPE_VP8_DEC;
	HAS(reg, 22, 1, DWL_CLIENT_TYPE_AVS_DEC, "AVS");
	HAS(reg, 26, 3, DWL_CLIENT_TYPE_RV_DEC, "RV");
}

static void ReadCoreConfig(hantrodec_t *dev)
{
	int c;
	u32 reg;

	memset(config.cfg, 0, sizeof(config.cfg));
	for (c = 0; c < dev->cores; c++) {
		if (IS_G1(dev->hw_id[c])) {
			read_dec_formats(dev, c, false);
			reg = rd(dev, c, REG_G1_PP_CFG);
			HAS(reg, 16, 1, DWL_CLIENT_TYPE_PP, "PP");
		} else if (IS_G2(dev->hw_id[c])) {
			reg = rd(dev, c, REG_G2_CFG);
			HAS(reg, 0, 1, DWL_CLIENT_TYPE_HEVC_DEC, "HEVC");
			HAS(reg, 1, 1, DWL_CLIENT_TYPE_VP9_DEC, "VP9");
			reg = rd(dev, c, REG_G2_PP_CFG);
			HAS(reg, 31, 1, DWL_CLIENT_TYPE_PP, "PP");
		} else if (IS_VC8000D(dev->hw_id[c]) &&
			   config.its_main_core_id[c] < 0) {
			int aux = config.its_aux_core_id[c];

			read_dec_formats(dev, c, true);
			reg = rd(dev, c, REG_SYNTH_CFG_3);
			HAS(reg, 26, 7, DWL_CLIENT_TYPE_HEVC_DEC, "HEVC");
			HAS(reg, 29, 7, DWL_CLIENT_TYPE_VP9_DEC, "VP9");
			reg = rd(dev, c, REG_VC8000D_PP_CFG);
			HAS(reg, 31, 1, DWL_CLIENT_TYPE_PP, "PP");
			if (aux >= 0) {
				/* the post-processor's own H.264 / JPEG */
				reg = rd(dev, c, REG_SYNTH_CFG_2);
				if (reg & (1u << 31)) {
					pr_info("hantrodec: core[%d] has pipeline H264\n", c);
					config.cfg[aux] |= 1 << DWL_CLIENT_TYPE_H264_DEC;
				}
				if (reg & (1 << 30)) {
					pr_info("hantrodec: core[%d] has pipeline JPEG\n", c);
					config.cfg[aux] |= 1 << DWL_CLIENT_TYPE_JPEG_DEC;
				}
			}
		}
	}
	memcpy(config.cfg_backup, config.cfg, sizeof(config.cfg));
}

static int CoreHasFormat(const u32 *cfg, int Core, u32 format)
{
	return (cfg[Core] & (1 << format)) ? 1 : 0;
}

static int GetDecCore(long Core, hantrodec_t *dev, struct file *filp,
		      unsigned long format)
{
	int success = 0;
	unsigned long flags;

	spin_lock_irqsave(&owner_lock, flags);
	if (CoreHasFormat(config.cfg, Core, format) && !dec_owner[Core]) {
		int aux = config.its_aux_core_id[Core];
		int main = config.its_main_core_id[Core];

		dec_owner[Core] = filp;
		success = 1;
		/* the main core taken: its aux only for what it has too; an
		 * aux core taken: its main no more than it */
		if (aux >= 0 && !CoreHasFormat(config.cfg, aux, format))
			config.cfg[aux] = 0;
		else if (main >= 0)
			config.cfg[main] = config.cfg[Core];
	}
	spin_unlock_irqrestore(&owner_lock, flags);
	return success;
}

static int GetDecCoreAny(long *Core, hantrodec_t *dev, struct file *filp,
			 unsigned long format)
{
	long c;

	*Core = -1;
	for (c = 0; c < dev->cores; c++) {
		/* a free Core that has format */
		if (GetDecCore(c, dev, filp, format)) {
			*Core = c;
			return 1;
		}
	}
	return 0;
}

static int GetDecCoreID(hantrodec_t *dev, struct file *filp,
			unsigned long format)
{
	unsigned long flags;
	long c;

	for (c = 0; c < dev->cores; c++) {
		int has;

		/* a Core that has format */
		spin_lock_irqsave(&owner_lock, flags);
		has = CoreHasFormat(config.cfg, c, format);
		spin_unlock_irqrestore(&owner_lock, flags);
		if (has)
			return c;
	}
	return -1;
}

static long ReserveDecoder(hantrodec_t *dev, struct file *filp,
			   unsigned long format)
{
	long Core = -1;

	/* reserve a Core */
	if (down_interruptible(&dec_core_sem))
		return -ERESTARTSYS;

	/* lock a Core that has specific format */
	if (wait_event_interruptible(hw_queue,
				     GetDecCoreAny(&Core, dev, filp, format) != 0)) {
		/* the semaphore's slot back, or later reservations block */
		up(&dec_core_sem);
		return -ERESTARTSYS;
	}

	return Core;
}

static void ReleaseDecoder(hantrodec_t *dev, long Core)
{
	u32 status;
	unsigned long flags;

	status = rd(dev, Core, REG_IRQ_STAT_DEC);

	/* make sure HW is disabled */
	if (status & DEC_E) {
		pr_info("hantrodec: DEC[%li] still enabled -> reset\n", Core);

		/* abort decoder */
		status |= DEC_ABORT | DEC_IRQ_DISABLE;
		wr(dev, Core, REG_IRQ_STAT_DEC, status);
	}

	spin_lock_irqsave(&owner_lock, flags);
	/* the linked core's formats back */
	if (config.its_main_core_id[Core] >= 0)
		config.cfg[config.its_main_core_id[Core]] =
			config.cfg_backup[config.its_main_core_id[Core]];
	dec_owner[Core] = NULL;
	if (config.its_aux_core_id[Core] >= 0)
		config.cfg[config.its_aux_core_id[Core]] =
			config.cfg_backup[config.its_aux_core_id[Core]];
	spin_unlock_irqrestore(&owner_lock, flags);

	up(&dec_core_sem);

	wake_up_interruptible_all(&hw_queue);
}

static long ReservePostProcessor(hantrodec_t *dev, struct file *filp)
{
	unsigned long flags;
	long Core = 0;

	/* single Core PP only */
	if (down_interruptible(&pp_core_sem))
		return -ERESTARTSYS;

	spin_lock_irqsave(&owner_lock, flags);
	pp_owner[Core] = filp;
	spin_unlock_irqrestore(&owner_lock, flags);

	return Core;
}

static void ReleasePostProcessor(hantrodec_t *dev, long Core)
{
	unsigned long flags;
	u32 status = rd(dev, Core, PP_FIRST_REG);

	/* make sure HW is disabled */
	if (status & PP_E) {
		pr_info("hantrodec: PP[%li] still enabled -> reset\n", Core);

		/* disable IRQ and the post-processor */
		wr(dev, Core, PP_FIRST_REG, 0x10);
	}

	spin_lock_irqsave(&owner_lock, flags);
	pp_owner[Core] = NULL;
	spin_unlock_irqrestore(&owner_lock, flags);

	up(&pp_core_sem);
}

/* a core of this module: a reserved one's id from user space */
static bool core_ok(hantrodec_t *dev, u32 id)
{
	return id < dev->cores;
}

static long DecFlushRegs(hantrodec_t *dev, struct core_desc *Core)
{
	u32 id = Core->id;
	int i;

	if (!core_ok(dev, id))
		return -EFAULT;
	if (copy_from_user(dec_regs[id], Core->regs, DEC_IO_SIZE)) {
		pr_err("copy_from_user failed\n");
		return -EFAULT;
	}

	/* write all regs but the status reg[1] to hardware */
	wr(dev, id, REG_IRQ_STAT_DEC, 0);
	for (i = 2; i < DEC_REGS; i++)
		wr(dev, id, i, dec_regs[id][i]);

	/* write the status register, which may start the decoder */
	wr(dev, id, REG_IRQ_STAT_DEC, dec_regs[id][REG_IRQ_STAT_DEC]);
	return 0;
}

static long DecRefreshRegs(hantrodec_t *dev, struct core_desc *Core)
{
	u32 id = Core->id;
	int i;

	if (!core_ok(dev, id))
		return -EFAULT;
	for (i = 0; i < DEC_REGS; i++)
		dec_regs[id][i] = rd(dev, id, i);
	if (copy_to_user(Core->regs, dec_regs[id], DEC_PULL_REGS * 4)) {
		pr_err("copy_to_user failed\n");
		return -EFAULT;
	}
	return 0;
}

/* one register, Core->reg_id */
static long DecWriteRegs(hantrodec_t *dev, struct core_desc *Core)
{
	u32 id = Core->id, r = Core->reg_id;

	if (!core_ok(dev, id) || r >= DEC_REGS)
		return -EFAULT;
	if (copy_from_user(&dec_regs[id][r], Core->regs + r, 4))
		return -EFAULT;
	wr(dev, id, r, dec_regs[id][r]);
	return 0;
}

static long DecReadRegs(hantrodec_t *dev, struct core_desc *Core)
{
	u32 id = Core->id, r = Core->reg_id;
	long ret;

	if (!core_ok(dev, id) || r >= DEC_REGS)
		return -EFAULT;
	dec_regs[id][r] = rd(dev, id, r);
	ret = copy_to_user(Core->regs + r, &dec_regs[id][r], 4);
	if (ret) {
		pr_err("copy_to_user failed, returned %li\n", ret);
		return -EFAULT;
	}
	return 0;
}

static int CheckDecIrq(hantrodec_t *dev, int id)
{
	unsigned long flags;
	int rdy = 0;
	const u32 irq_mask = (1 << id);

	spin_lock_irqsave(&owner_lock, flags);
	if (dec_irq & irq_mask) {
		/* reset the wait condition(s) */
		dec_irq &= ~irq_mask;
		rdy = 1;
	}
	spin_unlock_irqrestore(&owner_lock, flags);

	return rdy;
}

static long WaitDecReadyAndRefreshRegs(hantrodec_t *dev,
				       struct core_desc *Core)
{
	u32 id = Core->id;
	long ret;

	if (!core_ok(dev, id))
		return -EFAULT;
	/* wait for the decoder's interrupt, 2 s at most */
	ret = wait_event_interruptible_timeout(dec_wait_queue,
					       CheckDecIrq(dev, id),
					       msecs_to_jiffies(2000));
	if (ret < 0)
		return -ERESTARTSYS;
	if (!ret) {
		u32 status = rd(dev, id, REG_IRQ_STAT_DEC);

		if (status & DEC_E) {
			pr_info("hantrodec: DEC[%d] reset becuase of timeout\n",
				id);
			wr(dev, id, REG_IRQ_STAT_DEC,
			   status | DEC_ABORT | DEC_IRQ_DISABLE);
		}
	}

	atomic_inc(&irq_tx);

	/* refresh registers */
	return DecRefreshRegs(dev, Core);
}

static long PPFlushRegs(hantrodec_t *dev, struct core_desc *Core)
{
	u32 id = Core->id;
	int i;

	if (!core_ok(dev, id))
		return -EFAULT;
	if (copy_from_user(dec_regs[id] + PP_FIRST_REG,
			   Core->regs + PP_FIRST_REG, PP_REGS * 4)) {
		pr_err("copy_from_user failed\n");
		return -EFAULT;
	}

	/* write all regs but the status reg[60] to hardware */
	for (i = PP_FIRST_REG + 1; i < PP_FIRST_REG + PP_REGS; i++)
		wr(dev, id, i, dec_regs[id][i]);

	/* write the stat reg, which may start the PP */
	wr(dev, id, PP_FIRST_REG, dec_regs[id][PP_FIRST_REG]);
	return 0;
}

static long PPRefreshRegs(hantrodec_t *dev, struct core_desc *Core)
{
	u32 id = Core->id;
	int i;

	if (!core_ok(dev, id) || Core->size != PP_REGS * 4)
		return -EFAULT;
	for (i = PP_FIRST_REG; i < PP_FIRST_REG + PP_REGS; i++)
		dec_regs[id][i] = rd(dev, id, i);
	if (copy_to_user(Core->regs + PP_FIRST_REG,
			 dec_regs[id] + PP_FIRST_REG, PP_REGS * 4)) {
		pr_err("copy_to_user failed\n");
		return -EFAULT;
	}
	return 0;
}

static int CheckPPIrq(hantrodec_t *dev, int id)
{
	unsigned long flags;
	int rdy = 0;
	const u32 irq_mask = (1 << id);

	spin_lock_irqsave(&owner_lock, flags);
	if (pp_irq & irq_mask) {
		/* reset the wait condition(s) */
		pp_irq &= ~irq_mask;
		rdy = 1;
	}
	spin_unlock_irqrestore(&owner_lock, flags);

	return rdy;
}

static long WaitPPReadyAndRefreshRegs(hantrodec_t *dev,
				      struct core_desc *Core)
{
	u32 id = Core->id;

	if (!core_ok(dev, id))
		return -EFAULT;
	/* wait for the post-processor's interrupt */
	if (wait_event_interruptible(pp_wait_queue, CheckPPIrq(dev, id)))
		return -ERESTARTSYS;

	atomic_inc(&irq_tx);

	/* refresh registers */
	return PPRefreshRegs(dev, Core);
}

static int CheckCoreIrq(hantrodec_t *dev, const struct file *filp, int *id)
{
	unsigned long flags;
	int rdy = 0, n = 0;

	do {
		u32 irq_mask = (1 << n);

		spin_lock_irqsave(&owner_lock, flags);
		if (dec_irq & irq_mask) {
			if (dec_owner[n] == filp) {
				/* we have an IRQ for our client */

				/* reset the wait condition(s) */
				dec_irq &= ~irq_mask;

				/* signal ready Core no. for our client */
				*id = n;

				rdy = 1;

				spin_unlock_irqrestore(&owner_lock, flags);
				break;
			} else if (dec_owner[n] == NULL) {
				/* zombie IRQ */
				pr_info("IRQ on core[%d], but no owner!!!\n", n);

				/* reset the wait condition(s) */
				dec_irq &= ~irq_mask;
			}
		}
		spin_unlock_irqrestore(&owner_lock, flags);

		n++; /* next Core */
	} while (n < dev->cores);

	return rdy;
}

static long WaitCoreReady(hantrodec_t *dev, const struct file *filp,
			  int *id)
{
	long ret;

	*id = -1;
	ret = wait_event_interruptible_timeout(dec_wait_queue,
					       CheckCoreIrq(dev, filp, id),
					       msecs_to_jiffies(1000));
	if (ret < 0) {
		pr_err("CORE  wait_event_interruptible interrupted\n");
		return -ERESTARTSYS;
	}
	if (!ret) {
		pr_err("CORE  wait_event_interruptible timeout\n");
		return -ERESTARTSYS;
	}

	atomic_inc(&irq_tx);
	return 0;
}

static long core_desc_from(struct core_desc *Core, unsigned long arg)
{
	if (copy_from_user(Core, (void __user *)arg, sizeof(*Core)))
		return -EFAULT;
	return 0;
}

/* a word from / to user space (3.10's get_user() and put_user() trip
 * -Wdiscarded-qualifiers) */
static int get_u32(u32 *v, const void __user *p)
{
	return copy_from_user(v, p, sizeof(*v)) ? -EFAULT : 0;
}

static int put_u32(u32 v, void __user *p)
{
	return copy_to_user(p, &v, sizeof(v)) ? -EFAULT : 0;
}

static long hantrodec_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	hantrodec_t *dev = &hantrodec_data;
	u32 __user *up = (u32 __user *)arg;
	struct core_desc Core;
	u32 id, v;
	long tmp;
	int err = 0;

	/*
	 * extract the type and number bitfields, and don't decode
	 * wrong cmds: return ENOTTY (inappropriate ioctl) before access_ok()
	 */
	if (_IOC_TYPE(cmd) != HANTRODEC_IOC_MAGIC ||
	    _IOC_NR(cmd) > HANTRODEC_IOC_MAXNR)
		return -ENOTTY;

	if (_IOC_DIR(cmd) & _IOC_READ)
		err = !access_ok(VERIFY_WRITE, (void *)arg, _IOC_SIZE(cmd));
	else if (_IOC_DIR(cmd) & _IOC_WRITE)
		err = !access_ok(VERIFY_READ, (void *)arg, _IOC_SIZE(cmd));
	if (err)
		return -EFAULT;

	switch (cmd) {
	case HANTRODEC_IOC_CLI:
	case HANTRODEC_IOC_STI:
		if (get_u32(&id, up) || !core_ok(dev, id))
			return -EFAULT;
		if (dev->irq[id] > 0) {
			if (cmd == HANTRODEC_IOC_CLI)
				disable_irq(dev->irq[id]);
			else
				enable_irq(dev->irq[id]);
		}
		return 0;
	case HANTRODEC_IOCGHWOFFSET:
		if (get_u32(&id, up) || !core_ok(dev, id))
			return -EFAULT;
		return put_u32(multicorebase_actual[id], up);
	case HANTRODEC_IOCGHWIOSIZE:
		if (get_u32(&id, up) || !core_ok(dev, id))
			return -EFAULT;
		return put_u32(dev->iosize[id], up);
	case HANTRODEC_IOC_MC_OFFSETS:
		if (copy_to_user(up, multicorebase_actual,
				 sizeof(multicorebase_actual)))
			return -EFAULT;
		return 0;
	case HANTRODEC_IOC_MC_CORES:
		return put_u32(dev->cores, up);
	case HANTRODEC_IOCS_DEC_PUSH_REG:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : DecFlushRegs(dev, &Core);
	case HANTRODEC_IOCS_PP_PUSH_REG:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : PPFlushRegs(dev, &Core);
	case HANTRODEC_IOCS_DEC_WRITE_REG:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : DecWriteRegs(dev, &Core);
	case HANTRODEC_IOCS_DEC_PULL_REG:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : DecRefreshRegs(dev, &Core);
	case HANTRODEC_IOCS_DEC_READ_REG:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : DecReadRegs(dev, &Core);
	case HANTRODEC_IOCS_PP_PULL_REG:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : PPRefreshRegs(dev, &Core);
	case HANTRODEC_IOCH_DEC_RESERVE:
		return ReserveDecoder(dev, filp, arg);
	case HANTRODEC_IOCT_DEC_RELEASE:
		if (arg >= dev->cores || dec_owner[arg] != filp) {
			pr_err("bogus DEC release, Core = %li\n", arg);
			return -EFAULT;
		}
		ReleaseDecoder(dev, arg);
		return 0;
	case HANTRODEC_IOCQ_PP_RESERVE:
		return ReservePostProcessor(dev, filp);
	case HANTRODEC_IOCT_PP_RELEASE:
		if (arg != 0 || pp_owner[arg] != filp) {
			pr_err("bogus PP release %li\n", arg);
			return -EFAULT;
		}
		ReleasePostProcessor(dev, arg);
		return 0;
	case HANTRODEC_IOCX_DEC_WAIT:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : WaitDecReadyAndRefreshRegs(dev, &Core);
	case HANTRODEC_IOCX_PP_WAIT:
		tmp = core_desc_from(&Core, arg);
		return tmp ? tmp : WaitPPReadyAndRefreshRegs(dev, &Core);
	case HANTRODEC_IOCG_CORE_WAIT: {
		int n;

		tmp = WaitCoreReady(dev, filp, &n);
		if (put_u32(n, (void __user *)arg))
			return -EFAULT;
		return tmp;
	}
	case HANTRODEC_IOX_ASIC_ID:
		if (get_u32(&id, up) || !core_ok(dev, id))
			return -EFAULT;
		return put_u32(rd(dev, id, 0), up);
	case HANTRODEC_IOX_ASIC_BUILD_ID:
		if (get_u32(&id, up) || !core_ok(dev, id))
			return -EFAULT;
		/* a G1's or G2's ID, else the build register */
		v = rd(dev, id, 0);
		if (!IS_G1(v >> 16) && !IS_G2(v >> 16))
			v = rd(dev, id, REG_BUILD_ID);
		return put_u32(v, up);
	case HANTRODEC_IOCG_CORE_ID:
		return GetDecCoreID(dev, filp, arg);
	case HANTRODEC_DEBUG_STATUS:
		pr_info("hantrodec: dec_irq     = 0x%08x\n", dec_irq);
		pr_info("hantrodec: pp_irq      = 0x%08x\n", pp_irq);
		pr_info("hantrodec: IRQs received/sent2user = %d / %d\n",
			atomic_read(&irq_rx), atomic_read(&irq_tx));
		for (tmp = 0; tmp < dev->cores; tmp++) {
			pr_info("hantrodec: dec_core[%li] %s\n", tmp,
				dec_owner[tmp] ? "RESERVED" : "FREE");
			pr_info("hantrodec: pp_core[%li]  %s\n", tmp,
				pp_owner[tmp] ? "RESERVED" : "FREE");
		}
		return 0;
	}
	return -ENOTTY;
}

static int hantrodec_open(struct inode *inode, struct file *filp)
{
	return 0;
}

static int hantrodec_release(struct inode *inode, struct file *filp)
{
	hantrodec_t *dev = &hantrodec_data;
	int n;

	for (n = 0; n < dev->cores; n++) {
		if (dec_owner[n] == filp) {
			pr_info("hantrodec: releasing dec Core %i lock\n", n);
			ReleaseDecoder(dev, n);
		}
	}
	if (pp_owner[0] == filp) {
		pr_info("hantrodec: releasing pp Core %i lock\n", 0);
		ReleasePostProcessor(dev, 0);
	}
	return 0;
}

static const struct file_operations hantrodec_fops = {
	.owner = THIS_MODULE,
	.open = hantrodec_open,
	.release = hantrodec_release,
	.unlocked_ioctl = hantrodec_ioctl,
};

static struct miscdevice hantrodec_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "h265d",
	.fops = &hantrodec_fops,
};

static irqreturn_t hantrodec_isr(int irq, void *dev_id)
{
	hantrodec_t *dev = dev_id;
	unsigned long flags;
	unsigned int handled = 0;
	u32 irq_status_dec = 0;
	int i;

	spin_lock_irqsave(&owner_lock, flags);
	for (i = 0; i < dev->cores; i++) {
		/* interrupt status register read */
		irq_status_dec = rd(dev, i, REG_IRQ_STAT_DEC);
		if (irq_status_dec & DEC_IRQ) {
			/* clear dec IRQ */
			irq_status_dec &= ~DEC_IRQ;
			wr(dev, i, REG_IRQ_STAT_DEC, irq_status_dec);

			atomic_inc(&irq_rx);

			dec_irq |= (1 << i);

			wake_up_interruptible_all(&dec_wait_queue);
			handled++;
		}
	}
	spin_unlock_irqrestore(&owner_lock, flags);

	if (!handled)
		pr_info("IRQ received, but not hantrodec's! irq_status_dec=%x\n",
			irq_status_dec);

	return IRQ_RETVAL(handled);
}

static void ResetAsic(hantrodec_t *dev)
{
	int i, j;

	for (j = 0; j < dev->cores; j++) {
		u32 status = rd(dev, j, REG_IRQ_STAT_DEC);

		if (status & DEC_E) {
			/* abort with IRQ disabled */
			wr(dev, j, REG_IRQ_STAT_DEC,
			   DEC_ABORT | DEC_IRQ_DISABLE);
		}

		if (IS_G1(dev->hw_id[j]))
			/* reset PP */
			wr(dev, j, PP_FIRST_REG, 0);

		for (i = 1; i < dev->iosize[j] / 4; i++)
			wr(dev, j, i, 0);
	}
}

static void ReleaseIO(void)
{
	hantrodec_t *dev = &hantrodec_data;
	int i;

	for (i = 0; i < dev->cores; i++) {
		if (dev->hwregs[i])
			iounmap(dev->hwregs[i]);
		release_mem_region(multicorebase_actual[i], dev->iosize[i]);
		dev->hwregs[i] = NULL;
	}
}

/* map core i (at multicorebase_actual[i]) */
static int map_core(hantrodec_t *dev, int i)
{
	if (!request_mem_region(multicorebase_actual[i], dev->iosize[i],
				"hantrodec0")) {
		pr_info("hantrodec: failed to reserve HW regs\n");
		return -EBUSY;
	}
	dev->hwregs[i] = ioremap_nocache(multicorebase_actual[i],
					 dev->iosize[i]);
	if (!dev->hwregs[i]) {
		pr_info("hantrodec: failed to ioremap HW regs\n");
		release_mem_region(multicorebase_actual[i], dev->iosize[i]);
		return -EBUSY;
	}
	return 0;
}

/*
 * The cores at multicorebase, and a VC8000D's post-processor (its build
 * register 54, bits 31 and 30: pipeline H.264 or JPEG) at +0x800 as an aux
 * core after it.
 */
static int ReserveIO(void)
{
	hantrodec_t *dev = &hantrodec_data;
	int i, n = 0;

	for (i = 0; i < HXDEC_MAX_CORES; i++) {
		config.its_main_core_id[i] = -1;
		config.its_aux_core_id[i] = -1;
	}
	for (i = 0; i < HXDEC_MAX_CORES && n < HXDEC_MAX_CORES; i++) {
		u32 id, cfg2;

		if (multicorebase[i] == (ulong)-1)
			continue;
		multicorebase_actual[n] = multicorebase[i];
		dev->iosize[n] = iosize[i] == (unsigned int)-1 ?
				 DEC_IO_SIZE : iosize[i];
		dev->irq[n] = irq[i];
		if (map_core(dev, n))
			goto err;
		dev->cores = ++n;
		id = ioread32(dev->hwregs[n - 1]) >> 16;
		if (!IS_VC8000D(id) || n == HXDEC_MAX_CORES)
			continue;
		cfg2 = rd(dev, n - 1, REG_SYNTH_CFG_2);
		if (!(cfg2 & 0xc0000000))
			continue;
		multicorebase_actual[n] = multicorebase_actual[n - 1] +
					  PP_AUX_OFFSET;
		dev->iosize[n] = dev->iosize[n - 1];
		dev->irq[n] = -1;
		config.its_aux_core_id[n - 1] = n;
		config.its_main_core_id[n] = n - 1;
		if (map_core(dev, n))
			goto err;
		dev->cores = ++n;
	}
	for (i = 0; i < dev->cores; i++) {
		u32 hwid = ioread32(dev->hwregs[i]);

		/* theirs prints these 16 wide */
		pr_info("hantrodec: core %d HW ID=0x%16x\n", i, hwid);
		hwid >>= 16;
		if (!IS_G1(hwid) && !IS_G2(hwid) && !IS_VC8000D(hwid)) {
			pr_info("hantrodec: Unknown HW found at 0x%16lx\n",
				multicorebase_actual[i]);
			goto err;
		}
		pr_info("hantrodec: Supported HW found at 0x%16lx\n",
			multicorebase_actual[i]);
		dev->hw_id[i] = hwid;
	}
	return 0;
err:
	ReleaseIO();
	dev->cores = 0;
	return -EBUSY;
}

static void crg_dec_clock(void)
{
	void __iomem *crg = ioremap(CRG_DEC_CLK, 4);

	if (crg) {
		iowrite32(ioread32(crg) | 2, crg);
		iounmap(crg);
	}
}

static int __init hantrodec_init(void)
{
	hantrodec_t *dev = &hantrodec_data;
	int result, i, n_irq = 0;

	if (base_port != (ulong)-1) {
		multicorebase[0] = base_port;
		elements = 1;
	}
	for (i = elements; i < HXDEC_MAX_CORES; i++)
		multicorebase[i] = -1;
	memset(dev, 0, sizeof(*dev));
	dec_irq = 0;
	pp_irq = 0;

	pr_info("hantrodec: dec/pp kernel module.\n");
	if (elements <= 1)
		pr_info("hantrodec: Init single core at 0x%08lx IRQ=%i\n",
			multicorebase[0], irq[0]);
	else
		pr_info("hantrodec: Init multi core[0] at 0x%16lx\n"
			"                     core[1] at 0x%16lx\n"
			"                     core[2] at 0x%16lx\n"
			"                     core[3] at 0x%16lx\n"
			"          IRQ_0=%i\n"
			"          IRQ_1=%i\n",
			multicorebase[0], multicorebase[1], multicorebase[2],
			multicorebase[3], irq[0], irq[1]);

	result = misc_register(&hantrodec_misc);
	if (result) {
		pr_info("h265d: misc_register fail\n");
		return result;
	}
	crg_dec_clock();

	result = ReserveIO();
	if (result < 0)
		goto err;

	memset(dec_owner, 0, sizeof(dec_owner));
	memset(pp_owner, 0, sizeof(pp_owner));
	sema_init(&dec_core_sem, dev->cores);
	sema_init(&pp_core_sem, 1);

	/* read configuration fo all cores */
	ReadCoreConfig(dev);

	/* reset hardware */
	ResetAsic(dev);

	/* the decoders' interrupts, as theirs the first two */
	for (n_irq = 0; n_irq < 2; n_irq++) {
		if (irq[n_irq] <= 0) {
			pr_info("hantrodec: IRQ not in use!\n");
			continue;
		}
		result = request_irq(irq[n_irq], hantrodec_isr, IRQF_SHARED,
				     "hantrodec", (void *)dev);
		if (result) {
			if (result == -EINVAL)
				pr_err("hantrodec: Bad irq number or handler\n");
			else if (result == -EBUSY)
				pr_err("hantrodec: IRQ <%d> busy, change your config\n",
				       irq[n_irq]);
			goto err_irq;
		}
	}

	pr_info("h265d: module inserted.\n");
	return 0;
err_irq:
	while (n_irq--)
		if (irq[n_irq] > 0)
			free_irq(irq[n_irq], (void *)dev);
	ReleaseIO();
err:
	pr_info("hantrodec: module not inserted\n");
	misc_deregister(&hantrodec_misc);
	return result ? result : -EBUSY;
}

static void __exit hantrodec_cleanup(void)
{
	hantrodec_t *dev = &hantrodec_data;
	int i;

	/* reset hardware */
	ResetAsic(dev);

	/* free the IRQ */
	for (i = 0; i < 2; i++)
		if (irq[i] > 0)
			free_irq(irq[i], (void *)dev);

	ReleaseIO();
	misc_deregister(&hantrodec_misc);
	pr_info("hantrodec: module removed\n");
}

module_init(hantrodec_init);
module_exit(hantrodec_cleanup);

/* module description */
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Google Finland Oy");
MODULE_DESCRIPTION("XM8520D DVR VC8000D decoder/post-processor (hantrodec), compatible with xm_h265d.ko");
