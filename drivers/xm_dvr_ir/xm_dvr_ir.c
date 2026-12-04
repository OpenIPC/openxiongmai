// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_ir: the XM8520D and XM8521DV200 DVRs' infrared remote receiver
 * (/dev/xm_ir), a drop-in replacement for their xm_ir.ko (built as
 * open_xm_ir.ko). IR_CHIP=xm8520d (default) or xm8521dv200.
 *
 * The receiver at 0x10021000 decodes a remote's frames by itself. Its input
 * is a GPIO chosen by the gpio parameter (10..25 on the XM8520D, 6..21 on
 * the XM8521DV200; the loaders pass 23 and 10), whose pin is set to function
 * 2; its clock divider is the bus clock over 100 kHz. Each frame raises IRQ
 * 81 with bit 0 of +0x30, and leaves its 64-bit code at +0x00 (low) and
 * +0x04 (high).
 *
 * read() waits for a code, gives 8 bytes and forgets it, whatever count is
 * asked for; a signal while waiting gives whatever is there (0). write(),
 * open() and close() do nothing.
 */

#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define IR_BASE 0x10021000
#define IR_IRQ 81
#define SYS_BASE 0x20000000
#define GPIO_MUX(n) (0x10020000 + (n) * 4)

#define IR_CODE_LO 0x00
#define IR_CODE_HI 0x04
#define IR_STATUS 0x30

#ifdef IR_XM8521DV200
#define GPIO_FIRST 6
static int gpio = 9;
#else
#define GPIO_FIRST 10
static int gpio;
#endif
module_param(gpio, int, 0444);
MODULE_PARM_DESC(gpio, "the receiver's GPIO");

static void __iomem *regs;
static DEFINE_SPINLOCK(ir_lock);
static DECLARE_WAIT_QUEUE_HEAD(ir_wq);
static u64 ir_data;

/* The bus clock, in the module's own arithmetic, over 100 kHz */
static u32 ir_divider(void)
{
	void __iomem *sys = ioremap(SYS_BASE, 0x40);
	u32 f, a, b;

	if (!sys)
		return 0;
#ifdef IR_XM8521DV200
	{
		u32 n = ((readl(sys + 0x30) >> 17) & 3) + 1;

		a = readl(sys + 0x0c + n * 8);
		b = readl(sys + 0x08 + n * 8);
		/* 24 MHz x (integer + 16 + fraction), 32-bit as theirs */
		f = ((24000000u * (a & 0xffff)) >> 16) +
		    24000000u * ((a >> 16) & 0x3ff) + 384000000u;
		f /= ((b >> 9) & 0x3f) + 1;
		f /= (b & 0xf) ? 4 : 2;
		b = readl(sys + 0x30);
		f /= (b & 0xff) + 1;
		f /= (b & 0x10000) ? 2 : 1;
		f /= ((b >> 8) & 0xff) + 1;
	}
#else
	a = readl(sys + 0x08);
	b = readl(sys + 0x28);
	if (!(a & 0x3f)) { /* theirs would divide by it */
		iounmap(sys);
		return 0;
	}
	f = 24000000u / (a & 0x3f) * ((a >> 6) & 0xfff);
	f /= ((a >> 19) & 1) + 1;
	f /= (b & 0xff) + 1;
	f /= (b & 0x100000) ? 4 : 1;
#endif
	iounmap(sys);
	return (u32)(((u64)(f >> 5) * 0x0a7c5ac5) >> 39);
}

static irqreturn_t xm_ir_int(int irq, void *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&ir_lock, flags);
	if (readl(regs + IR_STATUS) & 1) {
		writel(0, regs + IR_STATUS);
		ir_data = (u64)readl(regs + IR_CODE_HI) << 32 |
			  readl(regs + IR_CODE_LO);
		wake_up_interruptible(&ir_wq);
	} else {
		writel(0, regs + IR_STATUS);
	}
	spin_unlock_irqrestore(&ir_lock, flags);
	return IRQ_HANDLED;
}

static ssize_t xm_ir_read(struct file *file, char __user *buf, size_t count,
			  loff_t *ppos)
{
	unsigned long flags;
	u64 v;

	/* a signal ends the wait, and what there is (nothing) is given */
	wait_event_interruptible(ir_wq, ir_data != 0);
	spin_lock_irqsave(&ir_lock, flags);
	v = ir_data;
	ir_data = 0;
	spin_unlock_irqrestore(&ir_lock, flags);
	if (copy_to_user(buf, &v, sizeof(v)))
		pr_err("copy_to_user faild");
	return sizeof(v);
}

static ssize_t xm_ir_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *ppos)
{
	return 0;
}

static const struct file_operations xm_ir_fops = {
	.owner = THIS_MODULE,
	.read = xm_ir_read,
	.write = xm_ir_write,
};

static struct miscdevice xm_ir_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "xm_ir",
	.fops = &xm_ir_fops,
};

static int __init xm_ir_init(void)
{
	void __iomem *mux;
	int ret;

	/* (theirs logs it and programs the pin anyway) */
	if (gpio - GPIO_FIRST < 0 || gpio - GPIO_FIRST > 15) {
		pr_info("invalid ir gpio %d\n", gpio);
		return -EINVAL;
	}
	regs = ioremap(IR_BASE, 0x40);
	if (!regs)
		return -ENOMEM;
	mux = ioremap(GPIO_MUX(gpio), 4);
	if (mux) {
		writel(2, mux); /* the pin to the receiver */
		iounmap(mux);
	}
	writel(0, regs + 0x08);
	writel(ir_divider(), regs + 0x0c);
	writel(0x1a8, regs + 0x10);
	writel(0x1a8, regs + 0x14);
	writel(1, regs + 0x18);
	writel(0x98, regs + 0x20);
	writel(0x38, regs + 0x24);
	writel(0x40, regs + 0x28);
	writel((gpio - GPIO_FIRST) | 0x10, regs + 0x2c);
	writel(0x20, regs + 0x34);
	writel(3, regs + 0x38);
	writel(0, regs + 0x3c);

	ret = misc_register(&xm_ir_misc);
	if (ret) {
		pr_err("xm_ir: register device failed!\n");
		iounmap(regs);
		return -ENODEV;
	}
	ret = request_irq(IR_IRQ, xm_ir_int, 0, "xm_ir_int", NULL);
	if (ret) {
		pr_info("xm_ir: request xm_irq failed\n");
		misc_deregister(&xm_ir_misc);
		iounmap(regs);
		return ret;
	}
	return 0;
}

static void __exit xm_ir_exit(void)
{
	misc_deregister(&xm_ir_misc);
	free_irq(IR_IRQ, NULL);
	iounmap(regs);
}

module_init(xm_ir_init);
module_exit(xm_ir_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D/XM8521DV200 infrared receiver, compatible with xm_ir.ko");
