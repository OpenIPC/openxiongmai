// SPDX-License-Identifier: GPL-2.0
/*
 * The XM530's audio codec (/dev/acodec), as its acodec.ko drives it; the
 * XM8520D DVR has the same module. Built as open_acodec.ko with
 * ACODEC_CHIP=xm530.
 *
 * The codec at 0x10068000:
 *   +0x00 power: 0, then 3
 *   +0x8c input gain       +0x98 output mute (0xc0 on, 0 muted)
 *   +0x9c output volume    +0xa0 the output's charge, ramped up at start
 *
 * ioctls, on an int:
 *   0x40044101 output volume 0..100: 0 or below mutes (volume 0x80), over 100
 *              is 100; it unmutes a muted output. Up to 50 it is
 *              0x80 | v / 2, over 50 (v - 50) / 8 + 153.
 *   0x40044103 / 0x80044104 set / get the output mute
 *   0x40044105 input gain 0..100: up to 10 it is 0x20 | v, to 50 0x20 |
 *              (v / 2 + 6), over 50 0x3f; below 0 0x20.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>

#define ACODEC_BASE 0x10068000
#define A_POWER 0x00
#define A_GAIN 0x8c
#define A_MUTE 0x98
#define A_VOLUME 0x9c
#define A_RAMP 0xa0

#define ACODEC_SET_VOLUME 0x40044101
#define ACODEC_SET_MUTE 0x40044103
#define ACODEC_GET_MUTE 0x80044104
#define ACODEC_SET_GAIN 0x40044105

/* taken, as by theirs, and not used */
static int sample_rate;
module_param(sample_rate, int, 0444);

static void __iomem *regs;
static int vo_mute;
static DEFINE_MUTEX(codec_lock);

static void wr(u32 off, u32 v)
{
	writel(v, regs + off);
}

static void set_mute(int mute)
{
	wr(A_MUTE, mute ? 0 : 0xc0);
	vo_mute = mute;
}

static void set_volume(int v)
{
	if (v <= 0) {
		set_mute(1);
		wr(A_VOLUME, 0x80);
		return;
	}
	if (v > 100)
		v = 100;
	if (vo_mute == 1)
		set_mute(0);
	if (v > 50)
		wr(A_VOLUME, (u8)(((v - 50) >> 3) - 103));
	else
		wr(A_VOLUME, ((v >> 1) & 0x7f) | 0x80);
}

static void set_gain(int v)
{
	if (v > 50)
		wr(A_GAIN, 0x3f);
	else if (v < 0)
		wr(A_GAIN, 0x20);
	else if (v <= 10)
		wr(A_GAIN, (u32)(s8)(v | 0x20));
	else
		wr(A_GAIN, (u32)(s8)(((v >> 1) + 6) | 0x20));
}

static long acodec_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int __user *p = (int __user *)arg;
	int v, ret = 0;

	switch (cmd) {
	case ACODEC_SET_VOLUME:
	case ACODEC_SET_MUTE:
	case ACODEC_SET_GAIN:
		if (copy_from_user(&v, p, sizeof(v)))
			return -EFAULT;
		break;
	case ACODEC_GET_MUTE:
		v = vo_mute;
		return copy_to_user(p, &v, sizeof(v)) ? -EFAULT : 0;
	default:
		pr_err("Error acodec Cmd!\n");
		return -1;
	}
	mutex_lock(&codec_lock);
	if (cmd == ACODEC_SET_VOLUME)
		set_volume(v);
	else if (cmd == ACODEC_SET_MUTE)
		set_mute(v);
	else
		set_gain(v);
	mutex_unlock(&codec_lock);
	return ret;
}

static void codec_init(void)
{
	int i;

	wr(A_POWER, 0);
	mdelay(25);
	wr(A_POWER, 3);
	mdelay(25);
	wr(A_VOLUME, 0x40);
	for (i = 0x81; i < 0x100; i++) {
		wr(A_RAMP, i);
		udelay(1250);
	}
	msleep(500);
	wr(A_RAMP, 0x81);
	wr(0x08, 0x10);
	wr(0x0c, 2);
	wr(0x10, 0x10);
	wr(0x14, 2);
	wr(0x84, 0xf8);
	wr(0x88, 0x1f);
	wr(A_GAIN, 0x3f);
	wr(0x90, 0xd0);
	wr(0x94, 0x2f);
	wr(A_MUTE, 0xc0);
	wr(A_VOLUME, 0x99);
}

static const struct file_operations acodec_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = acodec_ioctl,
};

static struct miscdevice acodec_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "acodec",
	.fops = &acodec_fops,
};

static int __init xm530_acodec_init(void)
{
	int ret;

	regs = ioremap(ACODEC_BASE, 0x100);
	if (!regs)
		return -ENOMEM;
	codec_init();
	ret = misc_register(&acodec_misc);
	if (ret) {
		pr_err("acodec init error!\n");
		iounmap(regs);
		return ret;
	}
	pr_info("acodec: openxiongmai xm530 acodec init ok\n");
	return 0;
}

static void __exit xm530_acodec_exit(void)
{
	misc_deregister(&acodec_misc);
	iounmap(regs);
	pr_info("remove acodec!\n");
}

module_init(xm530_acodec_init);
module_exit(xm530_acodec_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM530 audio codec, compatible with acodec.ko");
