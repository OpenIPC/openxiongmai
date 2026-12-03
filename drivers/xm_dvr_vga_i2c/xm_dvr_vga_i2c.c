// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_vga_i2c: the XM8520D DVR's second I2C bus on two GPIOs, by the
 * VGA output (/dev/vga_i2c), a drop-in replacement for its vga_i2c.ko
 * (built as open_vga_i2c.ko).
 *
 * The bus is bit-banged on the pins given as scl and sda (default 86 and
 * 88). A pin's register is 0x10020000 + 4 * pin: 0x1000 lets the line go
 * (and reads it, at bit 13), 0x400 drives it low and 0xc00 high. Every
 * step waits 25 us; a byte goes with interrupts off.
 *
 * ioctls take a u32: dev << 24 | reg << 8 | val, the register 16 bits.
 *   1 read reg into the low byte (0xff if the device did not answer)
 *   3 write val to reg (0, whether or not the device answered)
 * (2 never arrives: the kernel answers it, FIGETBSZ.)
 * A missing acknowledge ends the transfer there, without a stop, as
 * theirs.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

static unsigned int sda = 88;
module_param(sda, uint, 0444);
static unsigned int scl = 86;
module_param(scl, uint, 0444);

#define PIN_BASE 0x10020000
#define PIN_RELEASE 0x1000
#define PIN_LOW 0x400
#define PIN_HIGH 0xc00
#define PIN_LEVEL BIT(13)
#define STEP_US 25

static void __iomem *scl_reg, *sda_reg;
static DEFINE_MUTEX(vga_lock);
static DEFINE_SPINLOCK(bit_lock);

static void step(void)
{
	udelay(STEP_US);
}

static void scl_set(u32 v)
{
	writel(v, scl_reg);
}

static void sda_set(u32 v)
{
	writel(v, sda_reg);
}

static int sda_level(void)
{
	writel(PIN_RELEASE, sda_reg);
	return !!(readl(sda_reg) & PIN_LEVEL);
}

static void i2c_start(void)
{
	sda_set(PIN_HIGH);
	scl_set(PIN_HIGH);
	step();
	sda_set(PIN_LOW);
	scl_set(PIN_HIGH);
	step();
	sda_set(PIN_LOW);
	scl_set(PIN_LOW);
	step();
}

static void i2c_stop(void)
{
	sda_set(PIN_LOW);
	scl_set(PIN_LOW);
	step();
	sda_set(PIN_LOW);
	scl_set(PIN_HIGH);
	step();
	sda_set(PIN_RELEASE);
	scl_set(PIN_HIGH);
	step();
}

static void send_byte(u8 b)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&bit_lock, flags);
	for (i = 7; i >= 0; i--) {
		scl_set(PIN_LOW);
		sda_set(b >> i & 1 ? PIN_HIGH : PIN_LOW);
		scl_set(PIN_HIGH);
		step();
		scl_set(PIN_LOW);
		step();
	}
	spin_unlock_irqrestore(&bit_lock, flags);
}

/* true when the device acknowledges */
static bool recv_ack(void)
{
	int level;

	sda_set(PIN_RELEASE);
	scl_set(PIN_LOW);
	step();
	scl_set(PIN_HIGH);
	step();
	level = sda_level();
	step();
	scl_set(PIN_LOW);
	step();
	return !level;
}

static void send_nack(void)
{
	sda_set(PIN_RELEASE);
	scl_set(PIN_LOW);
	step();
	scl_set(PIN_HIGH);
	step();
	scl_set(PIN_LOW);
	step();
}

static int vga_write(u8 dev, u16 reg, u8 val)
{
	i2c_start();
	send_byte(dev);
	if (!recv_ack())
		return -1;
	send_byte(reg >> 8);
	if (!recv_ack())
		return -1;
	send_byte(reg);
	if (!recv_ack())
		return -1;
	send_byte(val);
	if (!recv_ack())
		return -1;
	i2c_stop();
	return 0;
}

static u8 vga_read(u8 dev, u16 reg)
{
	unsigned long flags;
	u8 v = 0;
	int i;

	i2c_start();
	send_byte(dev);
	if (!recv_ack())
		return 0xff;
	send_byte(reg >> 8);
	if (!recv_ack())
		return 0xff;
	send_byte(reg);
	if (!recv_ack())
		return 0xff;
	i2c_stop();
	i2c_start();
	send_byte(dev | 1);
	if (!recv_ack())
		return 0xff;
	sda_set(PIN_RELEASE);
	spin_lock_irqsave(&bit_lock, flags);
	for (i = 7; i >= 0; i--) {
		scl_set(PIN_LOW);
		step();
		scl_set(PIN_HIGH);
		step();
		if (sda_level())
			v |= 1 << i;
	}
	spin_unlock_irqrestore(&bit_lock, flags);
	send_nack();
	i2c_stop();
	return v;
}

static long vga_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	u32 __user *p = (u32 __user *)arg;
	u32 v;

	if (cmd != 1 && cmd != 3)
		return -1;
	if (copy_from_user(&v, p, sizeof(v)))
		return -EFAULT;
	mutex_lock(&vga_lock);
	if (cmd == 3)
		vga_write(v >> 24, v >> 8, v);
	else
		v = (v & ~0xffu) | vga_read(v >> 24, v >> 8);
	mutex_unlock(&vga_lock);
	if (cmd == 1 && copy_to_user(p, &v, sizeof(v)))
		return -EFAULT;
	return 0;
}

static const struct file_operations vga_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = vga_ioctl,
};

static struct miscdevice vga_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vga_i2c",
	.fops = &vga_fops,
};

static int __init vga_i2c_init(void)
{
	int ret;

	scl_reg = ioremap(PIN_BASE + scl * 4, 4);
	sda_reg = ioremap(PIN_BASE + sda * 4, 4);
	if (!scl_reg || !sda_reg) {
		ret = -ENOMEM;
		goto unmap;
	}
	sda_set(PIN_RELEASE);
	scl_set(PIN_LOW);
	ret = misc_register(&vga_misc);
	if (ret)
		goto unmap;
	pr_info("vga_i2c init ok.\n");
	return 0;
unmap:
	if (scl_reg)
		iounmap(scl_reg);
	if (sda_reg)
		iounmap(sda_reg);
	return ret;
}

static void __exit vga_i2c_exit(void)
{
	misc_deregister(&vga_misc);
	iounmap(scl_reg);
	iounmap(sda_reg);
}

module_init(vga_i2c_init);
module_exit(vga_i2c_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D VGA-side I2C on GPIOs, compatible with vga_i2c.ko");
