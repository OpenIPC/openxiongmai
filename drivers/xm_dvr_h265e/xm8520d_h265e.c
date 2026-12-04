// SPDX-License-Identifier: GPL-2.0-or-later
/*****************************************************************************
 *    The GPL License (GPL)
 *
 *    Copyright (C) 2014 - 2021 VERISILICON
 *
 *    This program is free software; you can redistribute it and/or
 *    modify it under the terms of the GNU General Public License
 *    as published by the Free Software Foundation; either version 2
 *    of the License, or (at your option) any later version.
 *
 *    This program is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 *    GNU General Public License for more details.
 *
 *    You should have received a copy of the GNU General Public License
 *    along with this program; if not, write to the Free Software Foundation,
 *    Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 *
 *****************************************************************************
 *
 * The XM8520D DVR's H.265 encoder (a Hantro H2 / VC8000E), replacing its
 * xm_h265e.ko. VeriSilicon's VC8000E "normal" (non-VCMD) kernel driver,
 * released under MIT / GPL-2.0-or-later (vc8000_normal_driver.c in
 * github.com/revyos/vpu-vc8000e-kernel, used here under the GPL), is the
 * driver xm_h265e.ko was built from, in an older release (no job IDs).
 *
 * What changed from that file, for the DVR and Linux 3.10: the misc device
 * "h265e" instead of a char device "vc8000", without mmap or fasync; one
 * subsystem at 0x21000000 of 0x27100 bytes, its VC8000E core at +0 with
 * IRQ 77; the encoder's clock enabled in the CRG (0x20000120 bit 0) at
 * load; and xm_h265e.ko's interface:
 * - core IDs 0x8000xxxx or 0x4832xxxx ("H2") accepted;
 * - a wait for a core's interrupt (19) times out after 2 s and takes the
 *   interrupt, so a second wait sleeps until the next one;
 * - the reserve ioctl's answer is the subsystem mask in its low byte;
 * - ioctl 20 (_IO 'k', 20) resets the encoder: all its registers zeroed
 *   and every reservation dropped;
 * - unknown ioctls are logged and return 0.
 */

#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

#define HANTRO_IOC_MAGIC		'k'
#define HANTRO_IOCG_HWOFFSET		_IOR(HANTRO_IOC_MAGIC, 3, unsigned long *)
#define HANTRO_IOCG_HWIOSIZE		_IOR(HANTRO_IOC_MAGIC, 4, unsigned int *)
#define HANTRO_IOCG_SRAMOFFSET		_IOR(HANTRO_IOC_MAGIC, 9, unsigned long *)
#define HANTRO_IOCG_SRAMEIOSIZE		_IOR(HANTRO_IOC_MAGIC, 10, unsigned int *)
#define HANTRO_IOCH_ENC_RESERVE		_IOR(HANTRO_IOC_MAGIC, 11, unsigned int *)
#define HANTRO_IOCH_ENC_RELEASE		_IOR(HANTRO_IOC_MAGIC, 12, unsigned int *)
#define HANTRO_IOCG_CORE_NUM		_IOR(HANTRO_IOC_MAGIC, 13, unsigned int *)
#define HANTRO_IOCG_CORE_INFO		_IOR(HANTRO_IOC_MAGIC, 14, unsigned int *)
#define HANTRO_IOCG_CORE_WAIT		_IOR(HANTRO_IOC_MAGIC, 19, unsigned int *)
#define HANTRO_IOC_SOFT_RESET		_IO(HANTRO_IOC_MAGIC, 20)
#define HANTRO_IOC_MAXNR		30

enum {
	CORE_VC8000E = 0,
	CORE_VC8000EJ = 1,
	CORE_MAX = 7,
};

typedef struct {
	u32 subsys_idx;
	u32 core_type;
	unsigned long offset;
	u32 reg_size;
	int irq;
} CORE_CONFIG;

typedef struct {
	unsigned long base_addr;
	u32 iosize;
	/* 1: the cores share resources and cannot work at the same time */
	u32 resouce_shared;
} SUBSYS_CONFIG;

/* returned by HANTRO_IOCG_CORE_INFO */
typedef struct {
	u32 type_info; /* a bit for each core type the subsystem has */
	unsigned long offset[CORE_MAX];
	unsigned long regSize[CORE_MAX];
	int irq[CORE_MAX];
} SUBSYS_CORE_INFO;

typedef struct {
	SUBSYS_CONFIG cfg;
	SUBSYS_CORE_INFO core_info;
} SUBSYS_DATA;

typedef struct {
	SUBSYS_DATA subsys_data;
	u32 hw_id;
	u32 subsys_id;
	u32 is_valid;
	int pid[CORE_MAX];		/* who holds each core */
	u32 is_reserved[CORE_MAX];
	u32 irq_received[CORE_MAX];
	u32 irq_status[CORE_MAX];
	volatile u8 *hwregs;
} hantroenc_t;

static SUBSYS_CONFIG subsys_array[] = {
	{ 0x21000000, 0x27100, 0 },
};

static CORE_CONFIG core_array[] = {
	{ 0, CORE_VC8000E, 0, 500 * 4, 77 },
};

#define CRG_ENC_CLK	0x20000120 /* bit 0 the encoder's clock */

static unsigned long sram_base;
static unsigned int sram_size;
static int total_subsys_num;
static int total_core_num;
static hantroenc_t *hantroenc_data;

static DECLARE_WAIT_QUEUE_HEAD(hw_queue);
static DECLARE_WAIT_QUEUE_HEAD(enc_wait_queue);
static DEFINE_SPINLOCK(owner_lock);
static struct semaphore enc_core_sem;

static void ReleaseIO(void);
static irqreturn_t hantroenc_isr(int irq, void *dev_id);

static inline u32 rd(hantroenc_t *dev, unsigned long off)
{
	return ioread32((void __iomem *)(dev->hwregs + off));
}

static inline void wr(hantroenc_t *dev, unsigned long off, u32 v)
{
	iowrite32(v, (void __iomem *)(dev->hwregs + off));
}

/* a core's interrupt taken: 1 once there is one (or the subsystem is bad) */
static int CheckEncIrq(hantroenc_t *dev, u32 *core_info, u32 *irq_status)
{
	unsigned long flags;
	int rdy = 0;
	u8 core_type = (u8)(*core_info & 0x0F);
	u8 subsys_idx = (u8)(*core_info >> 4);

	/* (a core type past the tables, as a bad subsystem: theirs reads past
	 * them) */
	if (subsys_idx > total_subsys_num - 1 || core_type >= CORE_MAX) {
		*core_info = -1;
		*irq_status = 0;
		return 1;
	}
	spin_lock_irqsave(&owner_lock, flags);
	if (dev[subsys_idx].irq_received[core_type]) {
		dev[subsys_idx].irq_received[core_type] = 0;
		rdy = 1;
		*core_info = subsys_idx;
		*irq_status = dev[subsys_idx].irq_status[core_type];
	}
	spin_unlock_irqrestore(&owner_lock, flags);
	return rdy;
}

static int WaitEncReady(hantroenc_t *dev, u32 *core_info, u32 *irq_status)
{
	long ret = wait_event_interruptible_timeout(enc_wait_queue,
			CheckEncIrq(dev, core_info, irq_status),
			msecs_to_jiffies(2000));

	if (ret > 0)
		return 0;
	pr_info("venc:wait_event_interruptible_timeout fail ret=%ld\n", ret);
	return -ERESTARTSYS;
}

static int CheckCoreOccupation(hantroenc_t *dev, u8 core_type)
{
	unsigned long flags;
	int ret = 0;

	core_type = core_type == CORE_VC8000EJ ? CORE_VC8000E : core_type;
	spin_lock_irqsave(&owner_lock, flags);
	if (!dev->is_reserved[core_type]) {
		dev->is_reserved[core_type] = 1;
		dev->pid[core_type] = current->pid;
		ret = 1;
	}
	spin_unlock_irqrestore(&owner_lock, flags);
	return ret;
}

/*
 * core_info in: the amount wanted - 1 in bits 28..30, the core type in the
 * low byte; out: the same with the low byte the mask of subsystems reserved.
 */
static int GetWorkableCore(hantroenc_t *dev, u32 *core_info, u32 *core_info_tmp)
{
	u32 cores = *core_info, type = cores & 0xff, i;

	if (!*core_info_tmp)
		*core_info_tmp = (cores & 0x70000000) + 0x10000000;
	else if (!(*core_info_tmp >> 28))
		return 1;
	for (i = 0; i < total_subsys_num; i++) {
		if (type >= 32 ||
		    !(dev[i].subsys_data.core_info.type_info & (1u << type)))
			continue;
		if (!dev[i].is_valid || !CheckCoreOccupation(&dev[i], type))
			continue;
		*core_info_tmp = ((*core_info_tmp & 0xf0000000) - 0x10000000) |
				 (*core_info_tmp & 0xff) | (1 << i);
		if (!(*core_info_tmp >> 28)) {
			*core_info = (*core_info_tmp & 0xff) | (cores & 0xffffff00);
			*core_info_tmp = 0;
			return 1;
		}
	}
	return 0;
}

static long ReserveEncoder(hantroenc_t *dev, u32 *core_info)
{
	u32 core_info_tmp = 0;

	/* if the cores share resources, only one may work at a time */
	if (dev[0].subsys_data.cfg.resouce_shared &&
	    down_interruptible(&enc_core_sem))
		return -ERESTARTSYS;
	if (wait_event_interruptible(hw_queue,
			GetWorkableCore(dev, core_info, &core_info_tmp)))
		return -ERESTARTSYS;
	return 0;
}

static void ReleaseEncoder(hantroenc_t *dev, u32 *core_info)
{
	unsigned long flags;
	u8 subsys_idx = (u8)(*core_info & 0xff) >> 4;
	u8 core_type = (u8)(*core_info & 0x0f);
	hantroenc_t *d;

	if (subsys_idx >= total_subsys_num)
		goto out;
	d = &dev[subsys_idx];
	if (d->subsys_data.core_info.type_info & (1 << core_type)) {
		core_type = core_type == CORE_VC8000EJ ? CORE_VC8000E : core_type;
		spin_lock_irqsave(&owner_lock, flags);
		if (d->is_reserved[core_type] &&
		    d->pid[core_type] == current->pid) {
			d->pid[core_type] = -1;
			d->is_reserved[core_type] = 0;
			d->irq_received[core_type] = 0;
			d->irq_status[core_type] = 0;
		} else if (d->pid[core_type] != current->pid) {
			pr_err("WARNING:pid(%d) is trying to release core reserved by pid(%d)\n",
			       current->pid, d->pid[core_type]);
		}
		spin_unlock_irqrestore(&owner_lock, flags);
	}
out:
	wake_up_interruptible_all(&hw_queue);
	if (dev->subsys_data.cfg.resouce_shared)
		up(&enc_core_sem);
}

/* the registers zeroed, the core's enable (+0x14) first */
static void ResetAsic(hantroenc_t *dev)
{
	int i;
	u32 n;

	for (i = 0; i < total_subsys_num; i++) {
		if (!dev[i].is_valid)
			continue;
		wr(&dev[i], 0x14, 0);
		for (n = 4; n < dev[i].subsys_data.cfg.iosize; n += 4)
			wr(&dev[i], n, 0);
	}
}

/* ioctl 20: the encoder reset and every core given up (no one woken) */
static void venc_soft_rst(hantroenc_t *dev)
{
	unsigned long flags;
	int i, k;

	ResetAsic(dev);
	for (i = 0; i < total_subsys_num; i++) {
		if (!dev[i].is_valid)
			continue;
		for (k = 0; k < CORE_MAX; k++) {
			spin_lock_irqsave(&owner_lock, flags);
			if (dev[i].is_reserved[k] == 1) {
				dev[i].pid[k] = -1;
				dev[i].is_reserved[k] = 0;
				dev[i].irq_received[k] = 0;
				dev[i].irq_status[k] = 0;
			}
			spin_unlock_irqrestore(&owner_lock, flags);
		}
	}
}

static int get_u32(unsigned long arg, u32 *v)
{
	return copy_from_user(v, (void __user *)arg, 4) ? -EFAULT : 0;
}

static int put_u32(unsigned long arg, u32 v)
{
	return copy_to_user((void __user *)arg, &v, 4) ? -EFAULT : 0;
}

static long hantroenc_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	u32 v, status;
	long ret;

	if (_IOC_TYPE(cmd) != HANTRO_IOC_MAGIC || _IOC_NR(cmd) > HANTRO_IOC_MAXNR)
		return -ENOTTY;
	if (_IOC_DIR(cmd) & _IOC_READ) {
		if (!access_ok(VERIFY_WRITE, (void __user *)arg, _IOC_SIZE(cmd)))
			return -EFAULT;
	} else if (_IOC_DIR(cmd) & _IOC_WRITE) {
		if (!access_ok(VERIFY_READ, (void __user *)arg, _IOC_SIZE(cmd)))
			return -EFAULT;
	}

	switch (cmd) {
	case HANTRO_IOCG_HWOFFSET:
	case HANTRO_IOCG_HWIOSIZE:
		if (get_u32(arg, &v))
			return -EFAULT;
		if (v >= total_subsys_num)
			return -EFAULT;
		return put_u32(arg, cmd == HANTRO_IOCG_HWOFFSET ?
			       hantroenc_data[v].subsys_data.cfg.base_addr :
			       hantroenc_data[v].subsys_data.cfg.iosize);
	case HANTRO_IOCG_SRAMOFFSET:
		return put_u32(arg, sram_base);
	case HANTRO_IOCG_SRAMEIOSIZE:
		return put_u32(arg, sram_size);
	case HANTRO_IOCG_CORE_NUM:
		return put_u32(arg, total_subsys_num);
	case HANTRO_IOCH_ENC_RESERVE:
		if (get_u32(arg, &v))
			return -EFAULT;
		ret = ReserveEncoder(hantroenc_data, &v);
		if (!ret && put_u32(arg, v))
			return -EFAULT;
		return ret;
	case HANTRO_IOCH_ENC_RELEASE:
		if (get_u32(arg, &v))
			return -EFAULT;
		ReleaseEncoder(hantroenc_data, &v);
		return 0;
	case HANTRO_IOCG_CORE_INFO: {
		/* its first word the subsystem; SUBSYS_CORE_INFO back */
		SUBSYS_CORE_INFO ci;

		if (copy_from_user(&ci, (void __user *)arg, sizeof(ci)))
			return -EFAULT;
		if (ci.type_info > total_subsys_num - 1)
			return -1;
		if (copy_to_user((void __user *)arg,
				 &hantroenc_data[ci.type_info].subsys_data.core_info,
				 sizeof(ci)))
			return -EFAULT;
		return 0;
	}
	case HANTRO_IOCG_CORE_WAIT:
		/* the core's interrupt status back; the subsystem returned */
		if (get_u32(arg, &v))
			return -EFAULT;
		if (WaitEncReady(hantroenc_data, &v, &status)) {
			put_u32(arg, 0);
			return -1;
		}
		if (put_u32(arg, status))
			return -EFAULT;
		return v;
	case HANTRO_IOC_SOFT_RESET:
		venc_soft_rst(hantroenc_data);
		return 0;
	default:
		pr_info("hx280:error cmd %d\n", cmd);
		return 0;
	}
}

static int hantroenc_open(struct inode *inode, struct file *filp)
{
	filp->private_data = hantroenc_data;
	return 0;
}

/* the cores this process still holds given back */
static int hantroenc_release(struct inode *inode, struct file *filp)
{
	hantroenc_t *dev = filp->private_data;
	unsigned long flags;
	int i, k;

	for (i = 0; i < total_subsys_num; i++)
		for (k = 0; k < CORE_MAX; k++) {
			spin_lock_irqsave(&owner_lock, flags);
			if (dev[i].is_reserved[k] == 1 &&
			    dev[i].pid[k] == current->pid) {
				dev[i].is_reserved[k] = 0;
				dev[i].pid[k] = -1;
				dev[i].irq_received[k] = 0;
				dev[i].irq_status[k] = 0;
			}
			spin_unlock_irqrestore(&owner_lock, flags);
		}
	wake_up_interruptible_all(&hw_queue);
	if (dev->subsys_data.cfg.resouce_shared)
		up(&enc_core_sem);
	return 0;
}

static const struct file_operations hantroenc_fops = {
	.owner = THIS_MODULE,
	.open = hantroenc_open,
	.release = hantroenc_release,
	.unlocked_ioctl = hantroenc_ioctl,
};

static struct miscdevice xm_h265e_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "h265e",
	.fops = &hantroenc_fops,
};

static void crg_enc_clock(void)
{
	void __iomem *crg = ioremap(CRG_ENC_CLK, 4);

	if (crg) {
		writel(readl(crg) | 1, crg);
		iounmap(crg);
	}
}

static int __init hantroenc_init(void)
{
	int result, i, k, found = 0;

	total_subsys_num = ARRAY_SIZE(subsys_array);
	for (i = 0; i < total_subsys_num; i++)
		pr_info("hantroenc: module init - subsys[%d] addr =%p\n", i,
			(void *)subsys_array[i].base_addr);

	hantroenc_data = vzalloc(sizeof(hantroenc_t) * total_subsys_num);
	if (!hantroenc_data) {
		result = -ENOMEM;
		goto err1;
	}
	for (i = 0; i < total_subsys_num; i++) {
		hantroenc_data[i].subsys_data.cfg = subsys_array[i];
		hantroenc_data[i].subsys_id = i;
		for (k = 0; k < CORE_MAX; k++) {
			hantroenc_data[i].subsys_data.core_info.irq[k] = -1;
			hantroenc_data[i].pid[k] = -1;
		}
	}
	total_core_num = ARRAY_SIZE(core_array);
	for (i = 0; i < total_core_num; i++) {
		SUBSYS_CORE_INFO *ci =
			&hantroenc_data[core_array[i].subsys_idx].subsys_data.core_info;

		ci->type_info |= 1 << core_array[i].core_type;
		ci->offset[core_array[i].core_type] = core_array[i].offset;
		ci->regSize[core_array[i].core_type] = core_array[i].reg_size;
		ci->irq[core_array[i].core_type] = core_array[i].irq;
	}

	result = misc_register(&xm_h265e_dev);
	if (result) {
		pr_info("hantroenc: misc_register fail\n");
		goto err1;
	}
	crg_enc_clock();

	for (i = 0; i < total_subsys_num; i++) {
		hantroenc_t *d = &hantroenc_data[i];
		unsigned long off;
		u32 hwid, cfg;

		if (!request_mem_region(d->subsys_data.cfg.base_addr,
					d->subsys_data.cfg.iosize, "hx280enc")) {
			pr_info("hantroenc: failed to reserve HW regs\n");
			continue;
		}
		d->hwregs = (volatile u8 *)ioremap(d->subsys_data.cfg.base_addr,
						   d->subsys_data.cfg.iosize);
		if (!d->hwregs) {
			pr_info("hantroenc: failed to ioremap HW regs\n");
			release_mem_region(d->subsys_data.cfg.base_addr,
					   d->subsys_data.cfg.iosize);
			continue;
		}
		off = d->subsys_data.core_info.offset[
			d->subsys_data.core_info.type_info & (1 << CORE_VC8000E) ?
			CORE_VC8000E : CORE_VC8000EJ];
		hwid = rd(d, off);
		pr_info("hwid=0x%08x\n", hwid);
		if ((hwid >> 16) != 0x8000 && (hwid >> 16) != 0x4832) {
			pr_info("hantroenc: HW not found at %p\n",
				(void *)d->subsys_data.cfg.base_addr);
			iounmap((void __iomem *)d->hwregs);
			d->hwregs = NULL;
			release_mem_region(d->subsys_data.cfg.base_addr,
					   d->subsys_data.cfg.iosize);
			continue;
		}
		d->hw_id = hwid;
		d->is_valid = 1;
		/* which of H.264/H.265 (VC8000E) and JPEG (VC8000EJ) it has */
		cfg = rd(d, off + 320);
		d->subsys_data.core_info.type_info &= ~3;
		if (cfg & 0x88000000)
			d->subsys_data.core_info.type_info |= 1 << CORE_VC8000E;
		if (cfg & 0x8000)
			d->subsys_data.core_info.type_info |= 1 << CORE_VC8000EJ;
		pr_info("hantroenc: HW at base <%p> with ID <0x%08x>\n",
			(void *)d->subsys_data.cfg.base_addr, hwid);
		found = 1;
	}
	if (!found) {
		pr_err("hantroenc: NO ANY HW found!!\n");
		result = -ENODEV;
		goto err;
	}

	ResetAsic(hantroenc_data);
	sema_init(&enc_core_sem, 1);

	for (i = 0; i < total_subsys_num; i++) {
		if (!hantroenc_data[i].is_valid)
			continue;
		for (k = 0; k < CORE_MAX; k++) {
			int irq = hantroenc_data[i].subsys_data.core_info.irq[k];

			if (irq == -1) {
				pr_info("hantroenc: IRQ not in use!\n");
				continue;
			}
			result = request_irq(irq, hantroenc_isr, IRQF_SHARED,
					     "hx280enc", &hantroenc_data[i]);
			if (result == -EINVAL) {
				pr_err("hantroenc: Bad irq number or handler\n");
				goto err_io;
			}
			if (result) {
				pr_err("hantroenc: IRQ <%d> busy, change your config\n",
				       irq);
				goto err_io;
			}
		}
	}
	pr_info("hantroenc: module inserted.\n");
	return 0;

err_io:
	/* (one core: nothing else was requested yet) */
	ReleaseIO();
err:
	misc_deregister(&xm_h265e_dev);
err1:
	vfree(hantroenc_data);
	hantroenc_data = NULL;
	pr_info("hantroenc: module not inserted\n");
	return result;
}

static void __exit hantroenc_cleanup(void)
{
	int i, k;

	for (i = 0; i < total_subsys_num; i++) {
		if (!hantroenc_data[i].is_valid)
			continue;
		for (k = 0; k < CORE_MAX; k++)
			if (hantroenc_data[i].subsys_data.core_info.irq[k] != -1)
				free_irq(hantroenc_data[i].subsys_data.core_info.irq[k],
					 &hantroenc_data[i]);
	}
	ReleaseIO();
	vfree(hantroenc_data);
	misc_deregister(&xm_h265e_dev);
	pr_info("hantroenc: module removed\n");
}

static void ReleaseIO(void)
{
	int i;

	for (i = 0; i < total_subsys_num; i++) {
		if (!hantroenc_data[i].is_valid)
			continue;
		if (hantroenc_data[i].hwregs)
			iounmap((void __iomem *)hantroenc_data[i].hwregs);
		release_mem_region(hantroenc_data[i].subsys_data.cfg.base_addr,
				   hantroenc_data[i].subsys_data.cfg.iosize);
	}
}

static irqreturn_t hantroenc_isr(int irq, void *dev_id)
{
	hantroenc_t *dev = dev_id;
	unsigned long flags, off = 0;
	u32 status, hwid, clr;
	int i, core = 0;

	for (i = 0; i < CORE_MAX; i++)
		if (dev->subsys_data.core_info.irq[i] == irq) {
			core = i;
			off = dev->subsys_data.core_info.offset[i];
			break;
		}

	spin_lock_irqsave(&owner_lock, flags);
	if (!dev->is_reserved[core]) {
		pr_debug("hantroenc_isr:received IRQ but core is not reserved!\n");
		status = rd(dev, off + 4);
		if (status & 1) {
			if (status & 0x20)
				wr(dev, off + 0x14, 0);
			hwid = rd(dev, off);
			clr = ((hwid >> 8) & 0xff) > 0x60 ? status : status & ~0x1fd;
			wr(dev, off + 4, clr);
		}
		spin_unlock_irqrestore(&owner_lock, flags);
		return IRQ_HANDLED;
	}
	spin_unlock_irqrestore(&owner_lock, flags);

	status = rd(dev, off + 4);
	if (status & 1) {
		/* a reset (0x20) leaves the core enabled: disabled here */
		if (status & 0x20)
			wr(dev, off + 0x14, 0);
		/* cores from 0x8000_61xx clear by writing 1, older ones by 0 */
		hwid = rd(dev, off);
		clr = ((hwid >> 8) & 0xff) > 0x60 ? status : status & ~0x1fd;
		wr(dev, off + 4, clr);
		spin_lock_irqsave(&owner_lock, flags);
		dev->irq_received[core] = 1;
		dev->irq_status[core] = status & ~1;
		spin_unlock_irqrestore(&owner_lock, flags);
		wake_up_interruptible(&enc_wait_queue);
	}
	/* (always handled, as xm_h265e.ko's, though the line is shared) */
	return IRQ_HANDLED;
}

module_init(hantroenc_init);
module_exit(hantroenc_cleanup);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("VeriSilicon; OpenIPC");
MODULE_DESCRIPTION("XM8520D DVR H.265 encoder (open xm_h265e)");
