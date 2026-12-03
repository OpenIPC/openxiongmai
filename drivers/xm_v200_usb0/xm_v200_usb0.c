// SPDX-License-Identifier: GPL-2.0
/*
 * The V200 series' USB 2.0 host: a drop-in for the vendor xm_usb0.ko.
 *
 * It takes the USB PHY out of reset in the system controller (0x20000000:
 * +0x00 the register lock, +0x6c bit 15, +0x114 the PHY's control) and
 * registers the "dwc2" platform device (the controller at 0x50300000,
 * IRQ 76) that dwc2.ko (open_dwc2.ko) binds to. The XM530V200's also
 * writes 0 and then 0xf to the block at 0x100e0000. USB0_CHIP=xm535 at
 * build time for the XM535D1/D2/W1's sequence, USB0_CHIP=xm232 for the
 * XM232's (its PHY through +0x70 and +0x180, the block at 0x10018000, the
 * controller at 0x50200000, IRQ 55); the XM530V200's otherwise.
 *
 * USB0_CHIP=xm8521dv200 is the XM8521DV200 DVR's xm_usb.ko: two
 * controllers, "dwc2" 0 at 0x50300000 (IRQ 76) and 1 at 0x50400000 (IRQ
 * 45), each PHY set up the XM530V200's way (+0x6c bit 15 kept with its
 * low half, then 0x11 to +0x108 or +0x10c, 25 ms each; then 0 and 0xf to
 * 0x100e0000 or 0x100e1000).
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define SYS_BASE 0x20000000
#define SYS_LOCK 0x000
#define SYS_USB 0x06c
#define SYS_USB_PHY 0x114
#ifdef USB0_XM232
#define SYS_USB_PHY_CLK 0x070
#define SYS_USB_PHY_RST 0x180
#define USB_CTRL_BASE 0x10018000

#define DWC2_BASE 0x50200000
#define DWC2_IRQ 55
#else
#define USB_CTRL_BASE 0x100e0000

#define DWC2_BASE 0x50300000
#define DWC2_IRQ 76
#endif

static struct resource xm_usb0_resource[] = {
	{
		.start = DWC2_BASE,
		.end = DWC2_BASE + 0xfffff,
		.name = "usb_addr",
		.flags = IORESOURCE_MEM,
	},
	{
		.start = DWC2_IRQ,
		.end = DWC2_IRQ,
		.name = "usb_irq",
		.flags = IORESOURCE_IRQ,
	},
};

static void xm_usb0_release(struct device *dev)
{
}

static struct platform_device xm_usb0_dev = {
	.name = "dwc2",
	.id = 0,
	.num_resources = ARRAY_SIZE(xm_usb0_resource),
	.resource = xm_usb0_resource,
	.dev = {
		.release = xm_usb0_release,
	},
};

#ifdef USB0_XM8521DV200
static struct resource xm_usb1_resource[] = {
	{
		.start = 0x50400000,
		.end = 0x504fffff,
		.name = "usb_addr",
		.flags = IORESOURCE_MEM,
	},
	{
		.start = 45,
		.end = 45,
		.name = "usb_irq",
		.flags = IORESOURCE_IRQ,
	},
};

static struct platform_device xm_usb1_dev = {
	.name = "dwc2",
	.id = 1,
	.num_resources = ARRAY_SIZE(xm_usb1_resource),
	.resource = xm_usb1_resource,
	.dev = {
		.release = xm_usb0_release,
	},
};

/* a port's PHY: its control at sys + phy, its block at ctrl_base */
static int dvr_phy(u32 phy, u32 ctrl_base)
{
	void __iomem *sys, *ctrl;

	sys = ioremap(SYS_BASE, 0x1000);
	if (!sys)
		return -ENOMEM;
	writel(1, sys + SYS_LOCK);
	writel((readl(sys + SYS_USB) & 0xffff) | 0x8000, sys + SYS_USB);
	mdelay(25);
	writel(0x11, sys + phy);
	mdelay(25);
	writel(0, sys + SYS_LOCK);
	iounmap(sys);
	ctrl = ioremap(ctrl_base, 0x1000);
	if (!ctrl)
		return -ENOMEM;
	writel(0, ctrl);
	writel(0xf, ctrl + 4);
	iounmap(ctrl);
	return 0;
}

static int __init xm_usb0_load(void)
{
	int ret;

	ret = dvr_phy(0x108, 0x100e0000);
	if (!ret)
		ret = dvr_phy(0x10c, 0x100e1000);
	if (ret)
		return ret;
	ret = platform_device_register(&xm_usb0_dev);
	if (ret)
		return ret;
	ret = platform_device_register(&xm_usb1_dev);
	if (ret)
		platform_device_unregister(&xm_usb0_dev);
	return ret;
}

static void __exit xm_usb0_unload(void)
{
	platform_device_unregister(&xm_usb0_dev);
	platform_device_unregister(&xm_usb1_dev);
}
#else
static int __init xm_usb0_load(void)
{
	void __iomem *sys;
#ifndef USB0_XM535
	void __iomem *ctrl;
#endif

	sys = ioremap(SYS_BASE, 0x1000);
	if (!sys)
		return -ENOMEM;
	writel(1, sys + SYS_LOCK);
#if defined(USB0_XM232)
	/* the PHY's clock, then its resets released one at a time */
	writel(0x800, sys + SYS_USB_PHY_CLK);
	mdelay(10);
	writel(7, sys + SYS_USB_PHY_RST);
	mdelay(10);
	writel(3, sys + SYS_USB_PHY_RST);
	mdelay(10);
	writel(1, sys + SYS_USB_PHY_RST);
	mdelay(10);
	writel(9, sys + SYS_USB_PHY_RST);
#elif defined(USB0_XM535)
	writel(0x8000, sys + SYS_USB);
	udelay(100);
	writel(9, sys + SYS_USB_PHY);
	mdelay(1);
#else
	writel(0x8000, sys + SYS_USB);
	mdelay(10);
	writel(0x11, sys + SYS_USB_PHY);
	mdelay(10);
#endif
	writel(0, sys + SYS_LOCK);
	iounmap(sys);
#ifdef USB0_XM232
	mdelay(10);
#endif

#ifndef USB0_XM535
	ctrl = ioremap(USB_CTRL_BASE, 0x1000);
	if (!ctrl)
		return -ENOMEM;
	writel(0, ctrl);
	writel(0xf, ctrl + 4);
	iounmap(ctrl);
#ifdef USB0_XM232
	mdelay(10);
#endif
#endif

	return platform_device_register(&xm_usb0_dev);
}

static void __exit xm_usb0_unload(void)
{
	platform_device_unregister(&xm_usb0_dev);
}
#endif

module_init(xm_usb0_load);
module_exit(xm_usb0_unload);
MODULE_LICENSE("GPL");
