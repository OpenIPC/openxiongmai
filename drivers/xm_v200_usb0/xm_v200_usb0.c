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
 * low half, then 0x11 to +0x108 or +0x10c, 1 ms each; then 0 and 0xf to
 * 0x100e0000 or 0x100e1000).
 *
 * USB0_CHIP=xm8520d is the XM8520D DVR's xm_usb.ko (which registers its
 * controllers for dwc_otg.ko): "dwc2" 0 at 0x50300000 (IRQ 76) and 1 at
 * 0x50400000 (IRQ 91), each PHY's control (+0x114, +0x140) stepped 0, 2,
 * 6, 7, 10 ms apart. Its usb0_hub and usb1_hub parameters are taken and
 * not used: they set a flag in dwc_otg.ko's platform data.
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

#ifndef USB0_XM232
/*
 * A controller's VBUS-valid override (GOTGCTL bits 2 and 3). On the
 * NBD88X09S-KL (XM8536D), the XM8536E (NBD88X16S-KL-V3, this module's
 * XM8521DV200 build) and the X6E-WEQ (XM535D1, OpenIPC/firmware#3377) the
 * UTMI PHY never reports VBUS valid, so 100 ms after a port is powered
 * the core drops the power itself and latches "overcurrent changed", with
 * or without a device; nothing enumerates (on the XM8536E both ports end
 * unpowered, HPRT0's power bit clear). dwc2's core reset at probe keeps
 * these bits. No XM232 board has been checked for it.
 */
#define GOTGCTL			0x000
#define GOTGCTL_VBVALOEN	BIT(2)
#define GOTGCTL_VBVALOVAL	BIT(3)

static int vbus_valid(u32 ctrl_base)
{
	void __iomem *ctrl;

	ctrl = ioremap(ctrl_base, 0x1000);
	if (!ctrl)
		return -ENOMEM;
	writel(readl(ctrl + GOTGCTL) | GOTGCTL_VBVALOEN | GOTGCTL_VBVALOVAL,
	       ctrl + GOTGCTL);
	iounmap(ctrl);
	return 0;
}
#endif

#if defined(USB0_XM8521DV200) || defined(USB0_XM8520D)
#ifdef USB0_XM8520D
#define DWC2_IRQ1 91
#else
#define DWC2_IRQ1 45
#endif
static struct resource xm_usb1_resource[] = {
	{
		.start = 0x50400000,
		.end = 0x504fffff,
		.name = "usb_addr",
		.flags = IORESOURCE_MEM,
	},
	{
		.start = DWC2_IRQ1,
		.end = DWC2_IRQ1,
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

#ifdef USB0_XM8520D
static int usb0_hub, usb1_hub;
module_param(usb0_hub, int, 0);
MODULE_PARM_DESC(usb0_hub, "support hub (not used)");
module_param(usb1_hub, int, 0);
MODULE_PARM_DESC(usb1_hub, "support hub (not used)");

/* a port's PHY: its control at sys + phy stepped out of reset */
static int dvr_phy(u32 phy)
{
	static const u32 step[] = { 0, 2, 6, 7 };
	void __iomem *sys;
	int i;

	sys = ioremap(SYS_BASE, 0x1000);
	if (!sys)
		return -ENOMEM;
	writel(1, sys + SYS_LOCK);
	for (i = 0; i < ARRAY_SIZE(step); i++) {
		writel(step[i], sys + phy);
		mdelay(10);
	}
	writel(0, sys + SYS_LOCK);
	iounmap(sys);
	return 0;
}

#else
/* a port's PHY: its control at sys + phy, its block at ctrl_base */
static int dvr_phy(u32 phy, u32 ctrl_base)
{
	void __iomem *sys, *ctrl;

	sys = ioremap(SYS_BASE, 0x1000);
	if (!sys)
		return -ENOMEM;
	writel(1, sys + SYS_LOCK);
	writel((readl(sys + SYS_USB) & 0xffff) | 0x8000, sys + SYS_USB);
	mdelay(1);
	writel(0x11, sys + phy);
	mdelay(1);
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
#endif

static int __init xm_usb0_load(void)
{
	int ret;

#ifdef USB0_XM8520D
	ret = dvr_phy(0x114);
	if (!ret)
		ret = dvr_phy(0x140);
	if (!ret)
		ret = vbus_valid(0x50300000);
	if (!ret)
		ret = vbus_valid(0x50400000);
#else
	ret = dvr_phy(0x108, 0x100e0000);
	if (!ret)
		ret = dvr_phy(0x10c, 0x100e1000);
	if (!ret)
		ret = vbus_valid(0x50300000);
	if (!ret)
		ret = vbus_valid(0x50400000);
#endif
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
#ifndef USB0_XM232
	int ret;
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

#ifndef USB0_XM232
	ret = vbus_valid(DWC2_BASE);
	if (ret)
		return ret;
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
