// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_at24c: the XM8520D and XM8521DV200 DVRs' AT24C16 EEPROM on two
 * GPIOs (/dev/at24c16), a drop-in replacement for their at24c.ko (built as
 * open_at24c.ko). Both boards carry the same module.
 *
 * The bus is bit-banged on the pins given as SCL and SDA (default 166 and
 * 167; the loaders pass 78/64 on the XM8520D, 131/130 on the XM8521DV200).
 * The XM8536D NVR's at24c.ko is this one with 166/167 built in.
 * A pin's register is 0x10020000 + 4 * pin: 0x1000 lets the line go (and
 * reads it, at bit 13), 0x400 pulls it low. Every edge waits 1 us; a byte
 * goes out or comes in with interrupts off, as theirs. A byte sent without
 * an ACK, where one is wanted, resets the bus (nine clocks, then a start).
 * Writes wait for the EEPROM by polling its address, for up to 20 ms.
 *
 * Addresses are 11 bits: the top three go in the device byte (block).
 *
 * Loading writes 0xd2 at 0 and 0xd4 at 1, and fails unless 1 reads back
 * 0xd4, as theirs does.
 *
 * ioctls (plain numbers), records as theirs lay them out:
 *   7  write a byte    {u8 dev; u32 addr; u8 val}           12 bytes
 *   8  read a byte     the same, val filled in
 *   9  page write      {u8 dev; u32 addr; u8 data[1024]; u32 len; u32} 1040
 *   10 page read       the same, data filled in
 *   11 byte writes     {u8 dev; u32 addr; u32 n; u8 data[256]}    268
 *   12 page write      {u8 dev; u32 addr; u8 *data; u32 len; u32} 20
 *   13 page read       the same, into *data
 * A page transfer takes at most 1024 bytes and must end by 1024. A page
 * write goes by single bytes to the first 16-byte boundary, then by whole
 * pages, then the rest by single bytes, as theirs.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

static unsigned int SCL = 166;
module_param(SCL, uint, 0444);
static unsigned int SDA = 167;
module_param(SDA, uint, 0444);

#define PIN_BASE 0x10020000
#define PIN_RELEASE 0x1000
#define PIN_LOW 0x400
#define PIN_LEVEL BIT(13)
#define EDGE_US 1
#define MAX_LEN 1024
#define EEPROM_SIZE 2048 /* an AT24C16 */
#define PAGE 16

static void __iomem *scl_reg, *sda_reg;
static DEFINE_MUTEX(at_lock);
static DEFINE_SPINLOCK(bit_lock);

struct at_byte {
	u8 dev;
	u32 addr;
	u8 val;
};

struct at_page {
	u8 dev;
	u32 addr;
	u8 data[MAX_LEN];
	u32 len;
	u32 pad;
};

struct at_table {
	u8 dev;
	u32 addr;
	u32 n;
	u8 data[256];
};

struct at_ptr {
	u8 dev;
	u32 addr;
	u32 data; /* a user pointer */
	u32 len;
	u32 pad;
};

static struct at_page page; /* the page calls' record, under at_lock */

/* one message for a write call, another for a read */
#define WR_MSG(w, wmsg, rmsg, ...)                \
	do {                                      \
		if (w)                            \
			pr_info(wmsg, ##__VA_ARGS__); \
		else                              \
			pr_info(rmsg, ##__VA_ARGS__); \
	} while (0)

static void scl(bool high)
{
	writel(high ? PIN_RELEASE : PIN_LOW, scl_reg);
}

static void sda(bool high)
{
	writel(high ? PIN_RELEASE : PIN_LOW, sda_reg);
}

static int sda_level(void)
{
	writel(PIN_RELEASE, sda_reg);
	return !!(readl(sda_reg) & PIN_LEVEL);
}

static void edge(void)
{
	udelay(EDGE_US);
}

static void start_bit(void)
{
	sda(1);
	edge();
	scl(1);
	edge();
	sda(0);
	edge();
	scl(0);
	edge();
	edge();
}

static void stop_bit(void)
{
	sda(0);
	edge();
	edge();
	scl(1);
	edge();
	sda(1);
	edge();
	edge();
}

static void bus_reset(void)
{
	int i;

	scl(0);
	for (i = 0; i < 9; i++) {
		sda(1);
		edge();
		scl(1);
		edge();
		scl(0);
		edge();
	}
	start_bit();
}

/* a byte out, MSB first; true when the EEPROM acknowledges it */
static bool send_byte(u8 b, bool check)
{
	unsigned long flags;
	int i, j, nack;

	spin_lock_irqsave(&bit_lock, flags);
	for (i = 7; i >= 0; i--) {
		edge();
		sda(b >> i & 1);
		edge();
		scl(1);
		for (j = 0; j < 3; j++)
			edge();
		scl(0);
	}
	edge();
	sda(1);
	scl(1);
	edge();
	nack = sda_level();
	edge();
	scl(0);
	edge();
	if (nack && check) {
		bus_reset();
		pr_info("at i2c_receive_ack() NACK, Reset <<WARNING>>\n");
	}
	spin_unlock_irqrestore(&bit_lock, flags);
	return !nack;
}

static u8 receive_byte(void)
{
	unsigned long flags;
	u8 v = 0;
	int i;

	spin_lock_irqsave(&bit_lock, flags);
	sda(1);
	for (i = 7; i >= 0; i--) {
		scl(1);
		edge();
		if (sda_level())
			v |= 1 << i;
		edge();
		scl(0);
		edge();
	}
	spin_unlock_irqrestore(&bit_lock, flags);
	return v;
}

/* the master's ACK after a byte of a sequential read */
static void master_ack(void)
{
	int i;

	sda(0);
	edge();
	scl(1);
	for (i = 0; i < 3; i++)
		edge();
	scl(0);
	edge();
}

static u8 dev_byte(u8 dev, u32 addr)
{
	return dev | ((addr >> 8) & 7) << 1;
}

/* the EEPROM is busy writing until it acknowledges its address */
static void poll_ack(u8 dev, u32 addr)
{
	unsigned long end = jiffies + msecs_to_jiffies(20);
	int count = 0;

	for (;;) {
		cond_resched();
		count++;
		start_bit();
		if (send_byte(dev_byte(dev, addr), false))
			break;
		if (time_after(jiffies, end)) {
			stop_bit();
			pr_info("at i2c_poll_ack() No ACK <TimeOut>: %dms, count: %d\n",
				20, count);
			return;
		}
	}
	stop_bit();
}

/* caller holds at_lock */
static void write_byte(u8 dev, u32 addr, u8 val)
{
	start_bit();
	send_byte(dev_byte(dev, addr), true);
	send_byte(addr, true);
	send_byte(val, true);
	stop_bit();
	poll_ack(dev, addr);
}

static void read_seq(u8 dev, u32 addr, u8 *buf, u32 n)
{
	u32 i;

	start_bit();
	send_byte(dev_byte(dev, addr), true);
	send_byte(addr, true);
	start_bit();
	send_byte(dev_byte(dev, addr) | 1, true);
	for (i = 0; n && i < n - 1; i++) {
		buf[i] = receive_byte();
		master_ack();
	}
	if (n)
		buf[n - 1] = receive_byte();
	stop_bit();
}

static void write_page(u8 dev, u32 addr, const u8 *buf, int len)
{
	int first = addr & (PAGE - 1), i, pages;

	/* theirs: to the boundary if it is crossed, else len less the
	 * offset, by single bytes */
	first = first + len > PAGE ? PAGE - first : len - first;
	for (i = 0; i < first; i++)
		write_byte(dev, addr + i, buf[i]);
	if (first > 0) {
		addr += first;
		buf += first;
		len -= first;
	}
	if (len <= 0)
		return;
	for (pages = len / PAGE; pages > 0; pages--) {
		start_bit();
		send_byte(dev_byte(dev, addr), true);
		send_byte(addr, true);
		for (i = 0; i < PAGE; i++)
			send_byte(buf[i], true);
		stop_bit();
		poll_ack(dev, addr);
		addr += PAGE;
		buf += PAGE;
	}
	for (i = 0; i < len % PAGE; i++)
		write_byte(dev, addr + i, buf[i]);
}

static long at_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	struct at_table t;
	struct at_byte b;
	struct at_ptr p;
	long ret = 0;
	u8 *buf;

	switch (cmd) {
	case 7:
	case 8:
		if (copy_from_user(&b, u, sizeof(b))) {
			pr_info("\tat24c16_ERROR: WRONG copy from user \n");
			return -1;
		}
		/* (theirs takes any address; the wire keeps 11 bits of it) */
		if (b.addr >= EEPROM_SIZE)
			return -1;
		mutex_lock(&at_lock);
		if (cmd == 7)
			write_byte(b.dev, b.addr, b.val);
		else
			read_seq(b.dev, b.addr, &b.val, 1);
		mutex_unlock(&at_lock);
		if (cmd == 8 && copy_to_user(u, &b, sizeof(b))) {
			pr_info("ERROR: copy_to_user stI2cData <READ>\n");
			return -1;
		}
		return 0;
	case 9:
	case 10:
		mutex_lock(&at_lock);
		if (copy_from_user(&page, u, sizeof(page))) {
			WR_MSG(cmd == 9, "ERROR: WRONG copy from user <PAGE_WRITE>\n",
			       "ERROR: WRONG copy from user <PAGE_READ>\n");
			ret = -1;
		} else if (page.len > MAX_LEN) {
			WR_MSG(cmd == 9, "ERROR: Too Many <PAGE_WRITE>\n",
			       "ERROR: Too Many <PAGE_READ>\n");
			ret = -1;
		} else if (page.addr > MAX_LEN - page.len) {
			WR_MSG(cmd == 9, "WARNING: May be Too Many: %d > %d <PAGE_WRITE>\n",
			       "WARNING: May be Too Many: %d > %d <PAGE_READ>\n",
				page.addr + page.len, MAX_LEN);
			ret = -1;
		} else if (cmd == 9) {
			write_page(page.dev, page.addr, page.data, page.len);
		} else {
			read_seq(page.dev, page.addr, page.data, page.len);
			if (copy_to_user(u, &page, sizeof(page))) {
				pr_info("ERROR: WRONG copy to user <PAGE_READ>\n");
				ret = -1;
			}
		}
		mutex_unlock(&at_lock);
		return ret;
	case 11:
		if (copy_from_user(&t, u, sizeof(t))) {
			pr_info("tat24c16_ERROR: WRONG copy from user \n");
			return -1;
		}
		if (t.n > 256) {
			pr_info("ERROR: Too Many: %d <TABLE_READ>\n", t.n);
			return -1;
		}
		if (t.addr >= EEPROM_SIZE || (t.n & 0xff) > EEPROM_SIZE - t.addr)
			return -1;
		mutex_lock(&at_lock);
		/* theirs counts the bytes in a u8: 256 writes none */
		for (ret = 0; ret < (t.n & 0xff); ret++)
			write_byte(t.dev, t.addr + ret, t.data[ret]);
		mutex_unlock(&at_lock);
		return 0;
	case 12:
	case 13:
		if (copy_from_user(&p, u, sizeof(p))) {
			WR_MSG(cmd == 12, "ERROR: WRONG copy from user <PAGE_WRITE>\n",
			       "ERROR: WRONG copy from user <PAGE_READ>\n");
			return -1;
		}
		if (p.len > MAX_LEN) {
			WR_MSG(cmd == 12, "ERROR: Too Many <PAGE_WRITE>\n",
			       "ERROR: Too Many <PAGE_READ>\n");
			return -1;
		}
		if (p.addr > MAX_LEN - p.len) {
			WR_MSG(cmd == 12, "WARNING: May be Too Many: %d > %d <PAGE_WRITE>\n",
			       "WARNING: May be Too Many: %d > %d <PAGE_READ>\n",
				p.addr + p.len, MAX_LEN);
			return -1;
		}
		buf = kmalloc(p.len ? p.len : 1, GFP_KERNEL);
		if (!buf) {
			pr_info("kmalloc Failed: %d <PAGE_READ>\n", p.len);
			return -1;
		}
		if (cmd == 12) {
			if (copy_from_user(buf, (void __user *)(uintptr_t)p.data,
					   p.len)) {
				pr_info("ERROR: Copy stI2cPageData.pValue from user <PAGE_WRITE>\n");
				ret = -1;
			} else {
				mutex_lock(&at_lock);
				write_page(p.dev, p.addr, buf, p.len);
				mutex_unlock(&at_lock);
			}
		} else {
			mutex_lock(&at_lock);
			read_seq(p.dev, p.addr, buf, p.len);
			mutex_unlock(&at_lock);
			if (copy_to_user(u, &p, sizeof(p))) {
				pr_info("ERROR: copy_to_user stI2cPageData <PAGE_READ>\n");
				ret = -1;
			} else if (copy_to_user((void __user *)(uintptr_t)p.data,
						buf, p.len)) {
				pr_info("ERROR: copy_to_user stI2cPageData.pValue <PAGE_READ>\n");
				ret = -1;
			}
		}
		kfree(buf);
		return ret;
	}
	pr_info("at at24c16_ioctl(), Invalid Cmd: %d.\n", cmd);
	return -1;
}

static const struct file_operations at_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = at_ioctl,
};

static struct miscdevice at_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "at24c16",
	.fops = &at_fops,
};

static int __init at24c_init(void)
{
	u8 v = 0;
	int ret;

	BUILD_BUG_ON(sizeof(struct at_byte) != 12);
	BUILD_BUG_ON(sizeof(struct at_page) != 1040);
	BUILD_BUG_ON(sizeof(struct at_table) != 268);
	BUILD_BUG_ON(sizeof(struct at_ptr) != 20);
	scl_reg = ioremap(PIN_BASE + SCL * 4, 4);
	sda_reg = ioremap(PIN_BASE + SDA * 4, 4);
	if (!scl_reg || !sda_reg) {
		ret = -ENOMEM;
		goto unmap;
	}
	mutex_lock(&at_lock);
	bus_reset();
	write_byte(0xa0, 0, 0xd2);
	read_seq(0xa0, 0, &v, 1);
	write_byte(0xa0, 1, 0xd4);
	read_seq(0xa0, 1, &v, 1);
	mutex_unlock(&at_lock);
	if (v != 0xd4) {
		pr_info("@at24c16_init() read value: 0x%X != 0xd4 <Failed>\n", v);
		ret = -1;
		goto unmap;
	}
	ret = misc_register(&at_misc);
	if (ret) {
		pr_info("\tfvideo_ERROR: could not register fvideo devices. \n");
		ret = -1;
		goto unmap;
	}
	pr_info("at24c driver init successful!\n");
	return 0;
unmap:
	if (scl_reg)
		iounmap(scl_reg);
	if (sda_reg)
		iounmap(sda_reg);
	return ret;
}

static void __exit at24c_exit(void)
{
	misc_deregister(&at_misc);
	iounmap(scl_reg);
	iounmap(sda_reg);
}

module_init(at24c_init);
module_exit(at24c_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("AT24C Driver");
