// SPDX-License-Identifier: GPL-2.0
/*
 * The XM8536E's video output (/dev/vo): a drop-in for the vendor xm_vo.ko.
 *
 * Two display devices, 16 channels each, and the XM530V200's layers around
 * them: a video layer, an image layer, a cursor and colour controls, with
 * HDMI, VGA and AHD/CVBS outputs and a write-back path that captures a
 * display into vb buffers. Registers at 0x31000000 (0x90000), device 1
 * 0x20000 on from device 0; IRQ 58 and 60 once a frame, 61 write-back, 88
 * HDMI.
 *
 * ioctls take an 80-byte {dev, chn, ms, -, a[12]} block:
 *
 *   0x4f00      forget everything
 *   0x4f11      write-back on,  0x4f12 off (waits for its buffers)
 *   0x40504f01  device: a0 background, a1 interface, a2 sync (vo_sync_name;
 *               1000 user timing), a3.. the user timing
 *   0x40504f02  channel: a0 stride, a1 x, a2 y, a3 w, a4 h, a6 priority
 *   0x40504f03  channel on,  0x40504f04 off (dev 2: a picture-in-picture
 *               channel of device 0, with its own MMZ block)
 *   0x40504f05  video layer: a0 w, a1 h, a2 x, a3 y, a4 disp w, a5 disp h
 *   0x40504f06  image layer: a0 format (0 ARGB1555, else ARGB8888), a1 addr,
 *               a2 w, a3 h, a4 x, a5 y, a6 disp w, a7 disp h, a8 effect;
 *               0x40504f07 on, 0x40504f08 off
 *   0x40504f09  cursor: a1 x, a2 y, a3 w, a4 h, a5 effect; 0x40504f0a on,
 *               0x40504f0b off, 0x40504f0c its picture {a0 pointer, a1 bytes}
 *   0x40504f0d  channel shown,  0x40504f0e hidden
 *   0x40504f0f  write-back: a0 its source;  0x40504f10 size, rate
 *   0x40504f13  write-back: a0 frames queued for user space
 *   0x40504f14  write-back: the next frame (ms);  0x40504f15 give it back
 *   0x40504f16  the layer's channels forgotten (all off and hidden first)
 *   0x40504f17  write-back: a0, a1, a2 the bind its frames go on with
 *   0x40504f18  the channel's buffers black
 *   0x40504f19  colour of the first CSC, 0x40504f1a of the second: luma,
 *               saturation, contrast, hue (0..100, 50 neutral)
 *   0x40504f1b  a channel buffer for user space;  0x40504f1c shown
 *   0x824c4f1e  the HDMI sink's EDID, and what was read from it
 *
 * The channel buffers are vb descriptors as the XM535's (72 bytes: phys 4,
 * size 5, stride 6, h 8, pts 12/13), then vo's state, shared with xm_vpss
 * and xm_vdec through vo_get_buf()/vo_put_buf().
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gcd.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "vo_modes.h"

#define VO_BASE 0x31000000
#define VO_SIZE 0x90000
#define SYS_BASE 0x20000000
#define MUX_BASE 0x10020000
#define VO_IRQ0 58
#define VO_IRQ1 60
#define WBC_IRQ 61
#define HDMI_IRQ 88
#define N_DEV 2
#define N_CHN 16
#define N_BUF 3
#define PIP_DEV 2

#define INTF_CVBS 0x01
#define INTF_AHD 0x02
#define INTF_VGA 0x04
#define INTF_HDMI 0x20
#define INTF_MIPI 0x80
#define SYNC_USER 1000

#define BUF_FREE 0
#define BUF_VPSS 1 /* taken to fill */
#define BUF_FULL 2
#define BUF_SHOWN 3

#define DEV_REGS(d) ((d) * 0x20000)
#define REG_STROBE 0x0000
#define REG_HEIGHT 0x000c
#define REG_BG 0x0010
#define REG_SHOWN(n) (0x0040 + (n) * 4)
#define REG_CHN(n) (0x0080 * (n))
#define REG_RUN 0x4018
#define REG_LINE_CMP 0x4020
#define REG_LINE 0x4028
#define REG_FRAME_EN 0x4040
#define REG_FRAME_ST 0x4044
#define REG_IMG 0x6000
#define REG_IMG_SCALE 0x8000
#define IMG_LINE_MAX 4096 /* bytes the image layer reads per line */
#define REG_CUR 0x9000
#define REG_CUR_PIC 0xa000
#define REG_CSC0 0xc000
#define REG_CSC1 0x10000
#define REG_ROUTE 0x80000
#define REG_ROUTE_RESET 0x80064

#define HDMI_DDC_GO 0x45134
#define HDMI_DDC_OFFSET 0x45138
#define HDMI_DDC_SEG 0x4513c
#define HDMI_DDC_FIFO 0x45140
#define HDMI_INT_EN 0x45300
#define HDMI_INT_ST 0x45304
#define HDMI_HPD 0x45320
#define HDMI_HPD_INT BIT(1)
#define HDMI_HPD_SINK BIT(7)
#define HDMI_PLL_LOCK0 0x456a4
#define HDMI_PLL_LOCK1 0x456bc
#define HDMI_POLLS 12

#define SYS_LOCK 0x000
#define SYS_PLL 0x04c
#define SYS_HDMI_PHY 0x158
#define MUX_VGA0 0x168
#define MUX_VGA1 0x16c
#define MUX_ROUTE 0xd40

#define EDID_DELAY 50 /* jiffies from a sink appearing to reading it */

#define VO_IOC(n) (0x40504f00 | (n))
#define VO_RESET 0x4f00
#define VO_WBC_ON 0x4f11
#define VO_WBC_OFF 0x4f12
#define VO_GET_EDID 0x824c4f1e

/* A channel buffer: a vb descriptor, then vo's own state */
struct vo_buf {
	u32 w[18];
	u32 state;
	u32 frame; /* the frame it was last shown in */
};

#define W_PHYS 4
#define W_SIZE 5
#define W_STRIDE 6
#define W_WIDTH 7
#define W_HEIGHT 8
#define W_REF 9
#define W_PTS 12
#define W_BIND 14
#define W_WBC_DONE 17

struct vo_chn {
	u32 attr[7]; /* stride, x, y, w, h, -, priority */
	u32 configured, enabled, shown;
	struct vo_buf buf[N_BUF];
	void __iomem *pip_virt;
	u32 cur; /* the buffer shown */
};

struct vo_device {
	spinlock_t lock;
	u32 tot_frm, dup_frm;
	u32 recv_frm[N_CHN];
	u32 dev_attr[15]; /* bg, intf, sync, the user timing */
	u32 vl_attr[6];	  /* w, h, x, y, disp w, disp h */
	u32 img_attr[9];  /* format, addr, w, h, x, y, disp w, disp h, effect */
	u32 cur_attr[6];  /* format, x, y, w, h, effect */
	u32 vl_phys;
	void __iomem *vl_virt;
	u32 vl_size, vl_used;
	struct vo_chn chn[N_CHN];
	u32 img_en, cur_en;
	u32 frame; /* frame interrupts */
};

/* The record the EDID ioctl hands out: 0x24c bytes */
struct vo_edid {
	u8 raw[256];
	u8 pad[256];
	u32 max_clk;	/* +0x200: from the HDMI VSDB, MHz */
	u32 vsdb;	/* +0x204 */
	u32 vic_4k[4];	/* +0x208 */
	u32 vactive[4]; /* +0x218: from the detailed timings */
	u32 hactive[4]; /* +0x228 */
	u32 clock[4];	/* +0x238: 10 kHz */
	u32 plugged;	/* +0x248 */
};

/* A frame kept for user space, in the descriptor's own list links */
struct vo_wbc {
	spinlock_t lock;
	u32 attr[7]; /* -, w, h, a3, a4, rate in, rate out */
	struct timeval last_t;
	u32 frm_time, vb_ok, vb_fail, sent;
	u32 last_addr, now_addr, next_addr;
	u32 src, buf_size, enabled;
	u32 bind[3]; /* mod, dev, chn the frames go on with */
	struct list_head done;
	u32 done_n, depth;
	wait_queue_head_t wq;
	u32 *last, *now, *next;
	/* the frames user space holds */
	void *held[32];
};

/* mmz.ko */
int mmz_alloc(const char *name, u32 size, u32 *phys);
int mmz_free(u32 phys, u32 *size);
int mmz_get_addr(const char *name, u32 *size, u32 *phys);
/* vb.ko */
int vb_get_buf(u32 list, u32 size, void *buf, int ms);
int vb_put_buf(u32 list, void *buf);
int vb_flush_dcache(u32 phys, void *virt, u32 size);
/* the kernel */
void clk_get_pts(u64 *pts);

static struct vo_device vo[N_DEV];
static struct vo_wbc wbc;
static struct vo_edid edid;
static u32 vo_csc[2][4]; /* luma, saturation, contrast, hue */
static void __iomem *regs, *sys, *mux;
static atomic_t vo_dev_open;
static DEFINE_MUTEX(vo_config);
static DEFINE_SPINLOCK(hdmi_lock);
static struct timer_list edid_timer;

static int hdmi;
module_param(hdmi, int, 0444);
MODULE_PARM_DESC(hdmi, "1: the HDMI output is there");
static int lcd;
module_param(lcd, int, 0444);
MODULE_PARM_DESC(lcd, "As xm_vo.ko's, which does not use it");
static int pllclk;
module_param(pllclk, int, 0444);
MODULE_PARM_DESC(pllclk, "1: leave the display clock on its PLL");
static int mergecsc;
module_param(mergecsc, int, 0444);
MODULE_PARM_DESC(mergecsc,
		 "1: the second CSC's registers are in the merged block");

static const int sintab[181] = {
	0, 4, 9, 13, 18, 22, 27, 31, 36, 40, 44, 49, 53, 58, 62, 66, 71, 75,
	79, 83, 88, 92, 96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136,
	139, 143, 147, 150, 154, 158, 161, 165, 168, 171, 175, 178, 181, 184,
	187, 190, 193, 196, 199, 202, 204, 207, 210, 212, 215, 217, 219, 222,
	224, 226, 228, 230, 232, 234, 236, 237, 239, 241, 242, 243, 245, 246,
	247, 248, 249, 250, 251, 252, 253, 254, 254, 255, 255, 255, 256, 256,
	256, 256, 256, 256, 256, 255, 255, 255, 254, 254, 253, 252, 251, 250,
	249, 248, 247, 246, 245, 243, 242, 241, 239, 237, 236, 234, 232, 230,
	228, 226, 224, 222, 219, 217, 215, 212, 210, 207, 204, 202, 199, 196,
	193, 190, 187, 184, 181, 178, 175, 171, 168, 165, 161, 158, 154, 150,
	147, 143, 139, 136, 132, 128, 124, 120, 116, 112, 108, 104, 100, 96,
	92, 88, 83, 79, 75, 71, 66, 62, 58, 53, 49, 44, 40, 36, 31, 27, 22, 18,
	13, 9, 4, 0,
};

static const char *const vo_sync_name[] = {
	"PAL", "NTSC", "960H_PAL", "960H_NTSC", "1080P24", "1080P25",
	"1080P30", "720P50", "720P60", "720P30", "720P15", "1080P50",
	"1080P60", "576P50", "480P60", "720P25", "800x600_60", "1024x768_60",
	"1280x1024_60", "1366x768_60", "1440x900_60", "1280x800_60",
	"1680x1050_60", "1920x2160_30", "1600x1200_60", "1920x1200_60",
	"2560x1440_30", "2560x1440_60", "2560x1600_60", "3840x2160_25",
	"3840x2160_30", "3840x2160_15", "3840x2160_60", "600x1024_60",
	"800x1280_60", "1024x600_60", "USER",
};

static inline void wr(u32 off, u32 v)
{
	writel(v, regs + off);
}

static inline u32 rd(u32 off)
{
	return readl(regs + off);
}

static void sys_write(u32 off, u32 v)
{
	writel(1, sys + SYS_LOCK);
	writel(v, sys + off);
	writel(0, sys + SYS_LOCK);
}

static int sin_deg(int d)
{
	return d < 0 ? -sintab[-d] : sintab[d];
}

/* The contrast curve: 65 points, 50 a straight line */
static void vo_con(int c, int second)
{
	u32 lut[65], base;
	int k;

	memset(lut, 0, sizeof(lut));
	if (c < 50) {
		u32 u = 0x20, v;

		for (k = 0; k <= 64; k++) {
			v = (50 - c) * 2 + (u >> 6);
			u += (50 - c) * -4 + 0xff;
			lut[k] = v > 0xfe ? 0xff : v;
		}
	} else {
		u32 v;

		if (c > 99)
			c = 100;
		c -= 50;
		for (k = 0; k <= 64; k++) {
			v = 0;
			if (4 * k >= 2 * c) {
				v = (u32)(k * 0x3fc - c * 0x1fe) /
				    (0xff - c * 4);
				if (v > 0xfe)
					v = 0xff;
			}
			lut[k] = v;
		}
	}
	base = second ? 0x12000 + mergecsc * 0x40000 : 0xe000;
	for (k = 0; k <= 64; k++)
		wr(base + k * 4, lut[k]);
}

static void vo_hue(int h, int second)
{
	u32 base = second ? REG_CSC1 + mergecsc * 0x40000 : REG_CSC0;
	int d = h * 180 / 50 - 180, s, c;

	d = clamp(d, -180, 180);
	s = sin_deg(d);
	if (d + 90 < 1)
		c = sin_deg(d + 90);
	else if (d + 90 <= 180)
		c = sintab[d + 90];
	else
		c = -sintab[270 - d];
	wr(base + 0x18, c);
	wr(base + 0x1c, s);
	wr(base + 0x28, -s);
	wr(base + 0x2c, c);
}

static void vo_csc_set(int second, const u32 *a)
{
	u32 base = second ? 0x11000 + mergecsc * 0x40000 : 0xd000;
	int sat = min_t(int, (int)a[1] * 256 / 50, 0x3ff);

	memcpy(vo_csc[second], a, 16);
	wr(base, (int)a[0] * 256 / 50);
	wr(base + 4, sat);
	wr(base + 8, sat);
	vo_con(a[2], second);
	vo_hue(a[3], second);
}

static u64 buf_pts(struct vo_buf *b)
{
	return (u64)b->w[W_PTS + 1] << 32 | b->w[W_PTS];
}

int vo_get_buf(u32 d, u32 chn, void **buf)
{
	struct vo_device *v = &vo[d & 1];
	u32 off = DEV_REGS(d & 1);
	u64 best = ~0ull, pts;
	unsigned long flags;
	struct vo_chn *c;
	int i, pick = -1;

	if (chn >= N_CHN)
		return -1;
	c = &v->chn[chn];
	spin_lock_irqsave(&v->lock, flags);
	if (c->enabled) {
		*buf = NULL;
		for (i = 0; i < N_BUF; i++) {
			struct vo_buf *b = &c->buf[i];

			if (b->state != BUF_FREE)
				continue;
			/* just taken off the screen while the scan is still in
			 * the frame's second half */
			if (b->frame == v->frame &&
			    rd(off + REG_LINE_CMP) <= rd(off + REG_LINE))
				continue;
			pts = buf_pts(b);
			if (pts < best) {
				best = pts;
				pick = i;
			}
		}
		if (pick >= 0) {
			*buf = &c->buf[pick];
			c->buf[pick].state = BUF_VPSS;
			spin_unlock_irqrestore(&v->lock, flags);
			return 0;
		}
	}
	spin_unlock_irqrestore(&v->lock, flags);
	return -1;
}
EXPORT_SYMBOL(vo_get_buf);

int vo_put_buf(u32 d, u32 chn, void *buf, int show)
{
	struct vo_device *v = &vo[d & 1];
	unsigned long flags;
	struct vo_buf *b;
	int i;
	u64 pts;

	if (chn >= N_CHN)
		return -1;
	spin_lock_irqsave(&v->lock, flags);
	for (i = 0; i < N_BUF; i++)
		if (buf == &v->chn[chn].buf[i])
			break;
	if (i == N_BUF) {
		spin_unlock_irqrestore(&v->lock, flags);
		return -1;
	}
	b = &v->chn[chn].buf[i];
	if (!show) {
		b->state = BUF_FREE;
	} else {
		b->state = BUF_FULL;
		clk_get_pts(&pts);
		b->w[W_PTS] = (u32)pts;
		b->w[W_PTS + 1] = (u32)(pts >> 32);
	}
	spin_unlock_irqrestore(&v->lock, flags);
	return 0;
}
EXPORT_SYMBOL(vo_put_buf);

/* Once a frame: each channel moves on to the older of its next two filled
 * buffers */
static irqreturn_t vo_display_int(int irq, void *data)
{
	struct vo_device *v = data;
	u32 off = DEV_REGS(v - vo);
	unsigned long flags;
	u32 shown = 0;
	int n;

	spin_lock_irqsave(&v->lock, flags);
	if (!rd(off + REG_FRAME_ST)) {
		spin_unlock_irqrestore(&v->lock, flags);
		return IRQ_NONE;
	}
	v->frame++;
	wr(off + REG_FRAME_ST, 0);
	for (n = 0; n < N_CHN; n++) {
		struct vo_chn *c = &v->chn[n];
		struct vo_buf *a, *b;
		int step = 0;

		if (!c->enabled)
			continue;
		a = &c->buf[(c->cur + 1) % N_BUF];
		b = &c->buf[(c->cur + 2) % N_BUF];
		if (a->state == BUF_FULL && buf_pts(a) != ~0ull)
			step = (b->state == BUF_FULL &&
				buf_pts(b) < buf_pts(a)) ? 2 : 1;
		else if (b->state == BUF_FULL && buf_pts(b) != ~0ull)
			step = 2;
		if (!step)
			continue;
		c->buf[c->cur].state = BUF_FREE;
		c->buf[c->cur].frame = v->frame;
		c->cur = (c->cur + step) % N_BUF;
		c->buf[c->cur].state = BUF_SHOWN;
		wr(off + REG_SHOWN(n), c->cur);
		shown |= 1 << n;
		v->recv_frm[n]++;
	}
	v->tot_frm++;
	if (!shown)
		v->dup_frm++;
	spin_unlock_irqrestore(&v->lock, flags);
	return IRQ_HANDLED;
}

/* Wait for vpss to give back the buffers it holds: 0 or -1 */
static int wait_vpss_bufs(struct vo_device *v, u32 d)
{
	int n, i, tries = 0;

	for (n = 0; n < N_CHN; n++) {
		struct vo_chn *c = &v->chn[n];

		if (c->enabled || c->shown) {
			pr_err("vo: reset video layer error "
			       "dev%d chn %d enable\n", d, n);
			return -1;
		}
		for (i = 0; i < N_BUF; i++)
			while (c->buf[i].state == BUF_VPSS) {
				if (schedule_timeout_interruptible(
					    msecs_to_jiffies(10)))
					return -1;
				if (tries++ > 200)
					return -1;
			}
	}
	return 0;
}

/* a whole fraction n/d with d about 1024: what the scalers take */
static void reduce(u32 n, u32 d, u32 *rn, u32 *rd_)
{
	u32 g = gcd(n, d), k;

	d /= g;
	n /= g;
	k = max(0x400 / d, 1u);
	*rn = k * n;
	*rd_ = k * d;
}

static void line_scale(u32 in, u32 out, u32 *step, u32 *total, u32 *half,
		       u32 *phase)
{
	if (in == out) {
		*step = *total = 0x400;
		*half = 0x400;
		*phase = 0x100;
		return;
	}
	reduce(in, out, step, total);
	*half = (*total + 1) / 2;
	*phase = (*half + 0x40000) / *total;
}

static int vo_set_video_layer_attr(u32 d, const u32 *a)
{
	struct vo_device *v = &vo[d];
	u32 w = a[0], h = a[1], dw = a[4], dh = a[5];
	u32 phys = 0, size = 0, step, total, half, phase, vstep, vtotal, vhalf;
	u32 vphase;
	void __iomem *virt = NULL;
	unsigned long flags;
	char name[32];

	if (!w || !h || !dw || !dh || w > 0x1000 || h > 0x1000 ||
	    (w != dw && w > 0xa80)) {
		pr_err("vo: set_video_layer_attr error "
		       "[%d, %d][%d, %d, %d, %d]\n",
		       w, h, a[2], a[3], dw, dh);
		return -1;
	}
	snprintf(name, sizeof(name), "vo_v_layer[%d]", d);
	if (!v->vl_size) {
		size = ((w >> 4) * h * 0x33 >> 1) * 3;
		if (mmz_alloc(name, size, &phys)) {
			pr_err("vo: can't malloc memory\n");
			return -1;
		}
		virt = ioremap(phys, size);
		if (!virt) {
			mmz_free(phys, &size);
			return -ENOMEM;
		}
	} else {
		if (v->vl_size < (h * w * 3 >> 1) * 3) {
			pr_err("vo: too large size\n");
			return -1;
		}
		/* (xm_vo.ko looks up an empty name here, and fails) */
		if (mmz_get_addr(name, &size, &phys)) {
			pr_err("vo: mmz_get_addr %s error\n", name);
			return -1;
		}
	}
	if (wait_vpss_bufs(v, d)) {
		if (!v->vl_size) {
			iounmap(virt);
			mmz_free(phys, &size);
		}
		return -1;
	}
	spin_lock_irqsave(&v->lock, flags);
	memcpy(v->vl_attr, a, sizeof(v->vl_attr));
	if (!v->vl_size) {
		v->vl_phys = phys;
		v->vl_size = size;
		v->vl_virt = virt;
	}
	v->vl_used = 0;
	memset(v->chn, 0, sizeof(v->chn));
	line_scale(w, dw, &step, &total, &half, &phase);
	line_scale(h, dh, &vstep, &vtotal, &vhalf, &vphase);
	/* the scaler is device 0's alone */
	wr(0x5028, w);
	wr(0x5000, total);
	wr(0x5004, step);
	wr(0x5008, half);
	wr(0x500c, phase);
	wr(0x5010, vtotal);
	wr(0x5014, vstep);
	wr(0x5018, vhalf);
	wr(0x501c, vphase);
	wr(0x502c, 1);
	/* as xm_vo.ko: device 0's interrupt, whichever device this is */
	wr(REG_FRAME_EN, 1);
	spin_unlock_irqrestore(&v->lock, flags);
	return 0;
}

static void chn_black(void __iomem *base, struct vo_chn *c, u32 phys0, u32 n)
{
	int i;

	if (!n || !base)
		return;
	for (i = 0; i < N_BUF; i++) {
		void __iomem *p = base + (c->buf[i].w[W_PHYS] - phys0);

		memset_io(p, 0x10, n);
		if (n >> 1)
			memset_io(p + n, 0x80, n >> 1);
	}
}

static int vo_set_chn_attr(u32 d, u32 chn, const u32 *a)
{
	bool pip = d == PIP_DEV;
	struct vo_device *v = &vo[d & 1];
	struct vo_chn *c = &v->chn[chn];
	u32 stride = ALIGN(a[3], 16), h = a[4], attr[7];
	u32 size = stride * h * 3 >> 1, phys = 0, base_phys = v->vl_phys;
	u32 off = DEV_REGS(d & 1) + REG_CHN(chn);
	void __iomem *base = v->vl_virt;
	unsigned long flags;
	char name[32];
	int i, ret;

	/* the sizes and places the registers and buffers can hold */
	if (!a[3] || a[3] > 0x1000 || !h || h > 0x1000 || a[1] > 0x1000 ||
	    a[2] > 0x1000)
		return -EINVAL;
	memcpy(attr, a, sizeof(attr));
	attr[0] = stride;
	if (pip && !c->configured) {
		snprintf(name, sizeof(name), "vo_pip_chn[%d]", chn);
		if (mmz_alloc(name, size * 3, &phys)) {
			pr_err("vo: can't malloc pip chn memory\n");
			return -1;
		}
		base = ioremap(phys, size * 3);
		if (!base) {
			u32 n;

			mmz_free(phys, &n);
			return -ENOMEM;
		}
		base_phys = phys;
	}
	spin_lock_irqsave(&v->lock, flags);
	if (!memcmp(c->attr, attr, sizeof(attr)))
		goto ok;
	if (c->shown) {
		spin_unlock_irqrestore(&v->lock, flags);
		pr_err("vo: set chn attr error dev%d chn %d show\n", d, chn);
		goto drop_pip;
	}
	if (!c->configured) {
		if (pip) {
			c->pip_virt = base;
		} else if (v->vl_size - v->vl_used < size * 3) {
			spin_unlock_irqrestore(&v->lock, flags);
			pr_err("vo: chn %d out of buf\n", chn);
			return -1;
		}
		for (i = 0; i < N_BUF; i++) {
			struct vo_buf *b = &c->buf[i];

			b->w[W_STRIDE] = stride;
			b->w[W_WIDTH] = a[3];
			b->w[W_HEIGHT] = h;
			b->w[W_SIZE] = size;
			if (pip) {
				b->w[W_PHYS] = phys + i * size;
			} else {
				b->w[W_PHYS] = v->vl_phys + v->vl_used;
				v->vl_used += size;
			}
		}
	} else if (pip) {
		spin_unlock_irqrestore(&v->lock, flags);
		pr_err("vo: pip chn need reset\n");
		return -1;
	} else if (v->vl_used == c->buf[0].w[W_SIZE] * 3) {
		for (i = 0; i < N_BUF; i++) {
			struct vo_buf *b = &c->buf[i];

			b->w[W_PHYS] = v->vl_phys + i * size;
			b->w[W_STRIDE] = stride;
			b->w[W_WIDTH] = a[3];
			b->w[W_HEIGHT] = h;
			b->w[W_SIZE] = size;
		}
		v->vl_used = size * 3;
	} else if (c->buf[0].w[W_SIZE] < size) {
		spin_unlock_irqrestore(&v->lock, flags);
		pr_err("vo: chn %d need reset\n", chn);
		return -1;
	}
	chn_black(base, c, base_phys, stride * h);
	c->configured = 1;
	memcpy(c->attr, attr, sizeof(attr));
	wr(off + 0xf4, 0);
	wr(off + 0xdc, stride);
	wr(off + 0xd8, stride);
	wr(off + 0xe0, a[1]);
	wr(off + 0xe8, a[2]);
	wr(off + 0xe4, a[1] + a[3] - 1);
	wr(off + 0xec, a[2] + h - 1);
	wr(off + 0xfc, stride * h);
	for (i = 0; i < N_BUF; i++) {
		wr(off + 0xc0 + i * 4, c->buf[i].w[W_PHYS]);
		wr(off + 0xcc + i * 4, c->buf[i].w[W_PHYS] + stride * h);
	}
	wr(DEV_REGS(d & 1) + REG_SHOWN(chn), 0);
	spin_unlock_irqrestore(&v->lock, flags);
	return 0;
ok:
	spin_unlock_irqrestore(&v->lock, flags);
	ret = 0;
	goto drop;
drop_pip:
	ret = -1;
drop:
	/* a block taken here and not kept */
	if (phys) {
		u32 n;

		iounmap(base);
		mmz_free(phys, &n);
	}
	return ret;
}

static int vo_chn_off(u32 d, u32 chn)
{
	struct vo_device *v = &vo[d & 1];
	struct vo_chn *c = &v->chn[chn];
	void __iomem *virt = NULL;
	unsigned long flags;
	u32 size = 0, phys = 0;

	spin_lock_irqsave(&v->lock, flags);
	if (d == PIP_DEV) {
		if (c->shown) {
			spin_unlock_irqrestore(&v->lock, flags);
			pr_err("vo: pip chn is show\n");
			return -1;
		}
		size = c->buf[0].w[W_SIZE] * 3;
		phys = c->buf[0].w[W_PHYS];
		virt = c->pip_virt;
		memset(c, 0, sizeof(*c));
	} else {
		c->enabled = 0;
	}
	spin_unlock_irqrestore(&v->lock, flags);
	if (size) {
		if (virt)
			iounmap(virt);
		if (mmz_free(phys, &size)) {
			pr_err("vo: mmz_free pip_chn error\n");
			return -1;
		}
	}
	return 0;
}

/* a channel in or out of the picture: the strobe clears when taken up */
static int vo_chn_show(u32 d, u32 chn, u32 on)
{
	struct vo_device *v = &vo[d & 1];
	struct vo_chn *c = &v->chn[chn];
	u32 off = DEV_REGS(d & 1);
	unsigned long flags;
	int tries = HDMI_POLLS;

	if (c->shown == on)
		return 0;
	spin_lock_irqsave(&v->lock, flags);
	if (!on || c->enabled == 1) {
		c->shown = on;
		wr(off + REG_CHN(chn) + 0xf0, on);
		wr(off + REG_STROBE, 1);
	}
	spin_unlock_irqrestore(&v->lock, flags);
	do {
		if (rd(off + REG_STROBE) != 1)
			return 0;
		if (schedule_timeout_interruptible(msecs_to_jiffies(10)))
			break;
	} while (--tries);
	pr_err("vo dev[%d] chn[%d] %s timeout out\n", d & 1, chn,
	       on ? "show" : "hide");
	return -1;
}

/* What xm_vo.ko sets up for each output before the timing */
static void vo_route(u32 d, u32 intf)
{
	if (intf & INTF_HDMI) {
		wr(REG_ROUTE, d);
		writel(0, sys + SYS_HDMI_PHY);
		udelay(1);
		writel(1, sys + SYS_HDMI_PHY);
		udelay(2);
		wr(0x456c0, 4);
		wr(0x45730, 0xf);
		wr(0x4512c, 0x73);
		wr(0x45130, 1);
		wr(HDMI_INT_EN, 4);
	}
	if (intf & INTF_VGA) {
		writel(0x400, mux + MUX_VGA0);
		writel(0x400, mux + MUX_VGA1);
		wr(REG_ROUTE + 4, d);
		wr(0x57004, 0x41e);
		wr(0x80018, 0);
		wr(0x57008, 4);
		wr(0x55080, 0x10);
		wr(0x55084, 0x80);
		wr(0x55088, 0x80);
	}
	if (intf & INTF_AHD) {
		wr(REG_ROUTE + 8, d);
		wr(0x57004, rd(0x57004) | 0x411);
		wr(0x80014, 4);
		wr(0x57008, 4);
		wr(0x80020, 0);
	}
	if (intf & INTF_CVBS) {
		wr(REG_ROUTE + 8, d);
		wr(0x57004, rd(0x57004) | 0x411);
		wr(0x80014, 6);
		wr(0x57008, 4);
		wr(0x80020, 0);
	}
}

static void vo_set_pll(u32 d, u32 pll)
{
	u32 v;

	if (!pll)
		return;
	writel(1, sys + SYS_LOCK);
	v = readl(sys + SYS_PLL);
	if (d)
		v = (v & ~0x3f00u) | pll << 8;
	else
		v = (v & ~0x3fu) | pll;
	writel(v, sys + SYS_PLL);
	writel(0, sys + SYS_LOCK);
}

static bool vo_set_mode(u32 d, u32 intf, u32 sync)
{
	const struct vo_mode *m = NULL;
	u32 off = DEV_REGS(d);
	u32 i, k;

	for (i = 0; i < ARRAY_SIZE(vo_modes); i++)
		if (vo_modes[i].sync == sync)
			m = &vo_modes[i];
	if (!m)
		return false;
	vo_set_pll(d, m->pll);
	for (i = 0; i < m->n; i++) {
		const struct vo_block *b = &m->block[i];

		if (b->mask && !(intf & b->mask))
			continue;
		for (k = 0; k < b->n; k++) {
			u32 r = b->wr[k].reg, v = b->wr[k].val;

			if (r & SYS)
				sys_write(r & ~SYS, v);
			else if (r & DEV)
				wr((r & ~DEV) + off, v);
			else
				wr(r, v);
		}
	}
	return true;
}

/* sync 1000: a3 the HDMI PLL fields, a4..a14 the timing as xm_vo.ko
 * combines them (what each word means is not named there) */
static void vo_set_user_timing(u32 d, u32 intf, const u32 *a)
{
	u32 off = DEV_REGS(d), pll = a[3];

	wr(0x45680, 0);
	wr(0x45684, pll & 0x3f);
	wr(0x45688, (pll & 0xfffff) >> 16 | 0xf0);
	wr(0x4568c, pll >> 8 & 0xff);
	wr(0x45694, (pll & 0x7ffffff) >> 20);
	wr(0x45698, (pll & 0x30000000) >> 23 | 2);
	if (intf & INTF_VGA) {
		wr(0x55000, a[14] << 1 | a[12] << 2 | a[13]);
		wr(0x55034, a[7] + 1);
		wr(0x55038, a[7] + a[5] + 1);
		wr(0x5503c, a[10]);
		wr(0x55040, a[8] + a[10]);
		wr(0x55070, 0);
		wr(0x55078, 0);
		wr(0x55074, a[4]);
		wr(0x5507c, a[11]);
		wr(0x55044, a[7] + 1);
		wr(0x5505c, 0);
		wr(0x55060, 0);
	}
	wr(off + 0x4000, a[6] + a[4] - 1 + a[7]);
	wr(off + 0x4004, a[9] + a[11] - 1 + a[10]);
	wr(off + 0x4008, 0);
	wr(off + 0x4010, 0);
	wr(off + 0x400c, a[4]);
	wr(off + 0x4014, a[11]);
	wr(0x6008, a[6] + a[7] - 10);
}

static int vo_set_pub_attr(u32 d, const u32 *a)
{
	struct vo_device *v = &vo[d];
	u32 off = DEV_REGS(d), intf = a[1], sync = a[2];
	unsigned long flags;
	int n;

	if (d >= N_DEV) {
		pr_err("vo: not support dev %d\n", d);
		return -1;
	}
	if (!d) {
		wr(REG_ROUTE_RESET, 0);
		udelay(50);
		wr(REG_ROUTE_RESET, 1);
		udelay(50);
	}
	memset(vo_csc, 0, sizeof(vo_csc));
	spin_lock_irqsave(&v->lock, flags);
	spin_lock(&hdmi_lock);
	memcpy(v->dev_attr, a, sizeof(v->dev_attr));
	wr(off + REG_RUN, 0);
	vo_route(d, intf);
	if (sync == SYNC_USER)
		vo_set_user_timing(d, intf, a);
	else if (!vo_set_mode(d, intf, sync))
		pr_err("VO: not support intf_sync %d\n", sync);
	wr(off + REG_BG, a[0]);
	wr(off + REG_STROBE, 1);
	wr(off + REG_RUN, 1);
	spin_unlock(&hdmi_lock);
	spin_unlock_irqrestore(&v->lock, flags);

	/* the HDMI PHY's PLLs: a lock that does not come is only logged */
	for (n = 0; n < HDMI_POLLS; n++) {
		if ((rd(HDMI_PLL_LOCK0) & 1) && (rd(HDMI_PLL_LOCK1) & 1))
			break;
		schedule_timeout_interruptible(msecs_to_jiffies(10));
	}
	if (n == HDMI_POLLS)
		pr_err("vo: set_pub_attr timeout\n");
	wr(0x456d0, 7);
	wr(0x456f8, 0x70);
	wr(0x45338, 0);
	wr(0x456fc, 0x99);
	wr(0x45700, 0x99);
	schedule_timeout_interruptible(msecs_to_jiffies(100));
	wr(0x45338, 1);
	schedule_timeout_interruptible(msecs_to_jiffies(100));
	wr(0x456c8, 0);
	schedule_timeout_interruptible(msecs_to_jiffies(100));
	wr(0x456c8, 0xf);
	if (intf & (INTF_VGA | 0x40)) {
		writel(0xc2, mux + MUX_VGA0);
		writel(0xc2, mux + MUX_VGA1);
	}
	return 0;
}

static int vo_set_image_layer(u32 d, const u32 *a)
{
	struct vo_device *v = &vo[d];
	u32 off = DEV_REGS(d) + REG_IMG, fmt = a[0], w = a[2], h = a[3];
	u32 x = a[4], y = a[5], dw = a[6], dh = a[7], fx = a[8];
	u32 scale = off + REG_IMG_SCALE - REG_IMG;
	unsigned long flags;

	if (!dw || !dh || w * (fmt ? 4 : 2) > IMG_LINE_MAX)
		return -1;
	spin_lock_irqsave(&v->lock, flags);
	memcpy(v->img_attr, a, sizeof(v->img_attr));
	wr(off + 0x38, fmt);
	wr(off + 0x14, w * (fmt ? 4 : 2));
	wr(off + 0x10, w / (fmt ? 1 : 2));
	wr(off + 0x0c, h);
	wr(off + 0x28, a[1]);
	wr(off + 0x18, x);
	wr(off + 0x20, y);
	wr(off + 0x1c, x + dw - 1);
	wr(off + 0x24, y + dh - 1);
	wr(off + 0x44, 1);
	wr(off + 0x3c, fx >> 8 & 0xff);
	wr(off + 0x40, fx >> 16 & 0xff);
	wr(off, 1);
	wr(scale, w == dw ? 0x400 : (w << 10) / dw - 1);
	wr(scale + 4, (h << 10) / dh);
	wr(scale + 0x40, 1);
	spin_unlock_irqrestore(&v->lock, flags);
	return 0;
}

static void vo_set_layer_en(u32 d, u32 base, u32 *en, u32 on)
{
	struct vo_device *v = &vo[d];
	unsigned long flags;

	spin_lock_irqsave(&v->lock, flags);
	*en = on;
	wr(DEV_REGS(d) + base + 4, on);
	wr(DEV_REGS(d) + base, 1);
	spin_unlock_irqrestore(&v->lock, flags);
}

static void vo_set_cursor(u32 d, const u32 *a)
{
	struct vo_device *v = &vo[d];
	u32 off = DEV_REGS(d) + REG_CUR, x = a[1], y = a[2], fx = a[5];
	unsigned long flags;

	spin_lock_irqsave(&v->lock, flags);
	memcpy(v->cur_attr, a, sizeof(v->cur_attr));
	wr(off + 0x38, 0);
	wr(off + 0x10, x);
	wr(off + 0x18, y);
	wr(off + 0x14, x + a[3] - 1);
	wr(off + 0x1c, y + a[4] - 1);
	wr(off + 0x34, 1);
	wr(off + 0x2c, fx >> 8 & 0xff);
	wr(off + 0x30, 0);
	wr(off + 0x24, (fx & 0xfffffff) >> 24);
	wr(off + 0x28, fx >> 28);
	wr(off, 1);
	spin_unlock_irqrestore(&v->lock, flags);
}

static int vo_cursor_picture(u32 d, const u32 *a)
{
	u32 off = DEV_REGS(d), n = a[1], i;
	u32 *p;

	if (n > 0x800 || !a[0])
		return -1;
	p = kmalloc(n + 4, GFP_KERNEL);
	if (!p) {
		pr_err("vo: kmalloc failed\n");
		return -1;
	}
	if (copy_from_user(p, (void __user *)(uintptr_t)a[0], n)) {
		kfree(p);
		pr_err("vo: copy_from_user error.\n");
		return -1;
	}
	wr(off + REG_CUR + 8, 1);
	for (i = 0; i < n; i += 4)
		wr(off + REG_CUR_PIC + i, p[i / 4]);
	wr(off + REG_CUR + 8, 0);
	kfree(p);
	return 0;
}

static void vo_set_black(u32 d, u32 chn)
{
	struct vo_device *v = &vo[d & 1];
	struct vo_chn *c = &v->chn[chn];
	void __iomem *base = d == PIP_DEV ? c->pip_virt : v->vl_virt;
	u32 phys0 = d == PIP_DEV ? c->buf[0].w[W_PHYS] : v->vl_phys;
	unsigned long flags;

	spin_lock_irqsave(&v->lock, flags);
	if (c->buf[0].w[W_PHYS] && c->buf[0].w[W_SIZE])
		chn_black(base, c, phys0,
			  c->buf[0].w[W_STRIDE] * c->buf[0].w[W_HEIGHT]);
	spin_unlock_irqrestore(&v->lock, flags);
}

/* Write-back */

static void wbc_fraction(u32 in, u32 out, u32 *n, u32 *d, u32 *whole, u32 *rem,
			 u32 *phase, u32 *round)
{
	if (in == out) {
		*n = *d = 0x400;
		*whole = 1;
		*rem = 0;
		*phase = 0x100;
		*round = 1;
		return;
	}
	*d = out;
	*n = in;
	{
		u32 g = gcd(*n, *d);

		*d /= g;
		*n /= g;
	}
	if (*n <= 0x400) {
		u32 k = 0x400 / *n;

		*n *= k;
		*d *= k;
		if (*n < 0x400) {
			*n *= 2;
			*d *= 2;
		}
	}
	*whole = *n / *d;
	*phase = (*d / 2 + 0x40000) / *d;
	*rem = *n - *d * *whole;
	*round = *d * *phase < 0x40001;
}

static int vo_wbc_set_attr(const u32 *a)
{
	u32 w = a[1], h = a[2], need = w * h * 3 >> 1, size;
	u32 hn, hd, hw, hr, hp, hf, vn, vd, vw, vr, vp, vf, dw, dh;
	struct vo_device *v = &vo[wbc.src >> 1 & 1];
	unsigned long flags;

	if (wbc.enabled) {
		pr_err("vo: vo_wbc_set_attr need disable\n");
		return -1;
	}
	if (!w || !h || w > 0x1000 || h > 0x1000 || a[5] < 1 || a[5] > 30 ||
	    a[6] >= 30)
		return -1;
	spin_lock_irqsave(&wbc.lock, flags);
	memcpy(wbc.attr, a, sizeof(wbc.attr));
	size = wbc.buf_size ? wbc.buf_size : need;
	if (need > size) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		pr_err("vo: too large size\n");
		return -1;
	}
	wbc.buf_size = size;
	wr(0x73054, 1);
	wr(0x73038, 0);
	wr(0x73000, 0);
	wr(0x73010, 0);
	wr(0x73080, 0);
	wr(0x73090, 0);
	wr(0x73020, w >> 4);
	wr(0x73024, w >> 4);
	wr(0x73028, w >> 4);
	wr(0x7302c, w >> 4);
	wr(0x73030, a[3] << 2 | a[4] << 1 | a[3]);
	wr(0x71000, a[5] - 1);
	wr(0x71004, frtc_table[a[5] - 1][a[6]]);
	wr(0x71044, 2);
	wr(0x71040, 1);
	dw = v->vl_attr[4];
	dh = v->vl_attr[5];
	if (!dw || !dh) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		pr_err("vo: the source's video layer is not set\n");
		return -1;
	}
	if (dw > w * 16 || dh > h * 4) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		pr_err("vo: not support destsize\n");
		return -1;
	}
	wbc_fraction(dw, w, &hn, &hd, &hw, &hr, &hp, &hf);
	wbc_fraction(dh, h, &vn, &vd, &vw, &vr, &vp, &vf);
	wr(0x70008, vd);
	wr(0x7000c, vn);
	wr(0x70010, vw);
	wr(0x70014, vr);
	wr(0x70018, vp);
	wr(0x7001c, vf);
	wr(0x70020, hd);
	wr(0x70024, hn);
	wr(0x70028, hw);
	wr(0x7002c, hr);
	wr(0x70030, hp);
	wr(0x70034, hf);
	wr(0x70000, 1);
	wr(0x72000, 0);
	wr(0x72004, w);
	wr(0x72008, 0);
	wr(0x72010, h);
	spin_unlock_irqrestore(&wbc.lock, flags);
	return 0;
}

/* where a frame goes when nothing wants it: its bind's vb list */
static u32 wbc_list(const u32 *b)
{
	return b[W_BIND] == 8 ? 1 : b[W_BIND] == 7 ? 2 : 0;
}

static void wbc_drop_oldest(void)
{
	struct list_head *e = wbc.done.next;

	list_del(e);
	wbc.done_n--;
	vb_put_buf(wbc_list((u32 *)e), e);
}

static irqreturn_t vo_wbc_int(int irq, void *data)
{
	struct timeval tv;
	unsigned long flags;
	u32 *done;

	do_gettimeofday(&tv);
	spin_lock_irqsave(&wbc.lock, flags);
	if (!rd(0x7104c)) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		return IRQ_NONE;
	}
	wr(0x7104c, 0);
	done = wbc.now;
	wbc.last = wbc.now;
	wbc.now = wbc.next;
	wbc.next = NULL;
	if (done) {
		bool to_vo = wbc.bind[0] == 15;

		if (done[W_WBC_DONE] != 1) {
			if (to_vo)
				vo_put_buf(wbc.bind[1], wbc.bind[2], done, 0);
			else
				vb_put_buf(0, done);
		} else {
			done[W_BIND] = wbc.bind[0];
			done[W_BIND + 1] = wbc.bind[1];
			done[W_BIND + 2] = wbc.bind[2];
			if (to_vo) {
				vo_put_buf(wbc.bind[1], wbc.bind[2], done, 1);
			} else if (!wbc.depth) {
				vb_put_buf(wbc_list(done), done);
			} else {
				list_add_tail((struct list_head *)done,
					      &wbc.done);
				wbc.done_n++;
				if (wbc.done_n > wbc.depth)
					wbc_drop_oldest();
				wake_up(&wbc.wq);
			}
			wbc.sent++;
		}
	}
	if (wbc.now)
		wbc.now[W_WBC_DONE] = rd(0x73200) != rd(0x73208);
	if (wbc.enabled && atomic_read(&vo_dev_open) > 0) {
		int ret;

		if (wbc.bind[0] == 15)
			ret = vo_get_buf(wbc.bind[1], wbc.bind[2],
					 (void **)&wbc.next);
		else
			ret = vb_get_buf(0, wbc.buf_size, &wbc.next, 0);
		if (ret)
			wbc.vb_fail++;
		else
			wbc.vb_ok++;
	}
	if (wbc.next) {
		u32 w = wbc.attr[1], h = wbc.attr[2], n = w * h;
		u32 base = wbc.next[W_PHYS] - 0x80000000u;

		wbc.next[W_REF] = 0;
		wbc.next[W_STRIDE] = w;
		wbc.next[W_WIDTH] = w;
		wbc.next[W_HEIGHT] = h;
		wr(0x73000, base >> 4);
		wr(0x73010, (base + n) >> 4);
		wr(0x73080, (base + n - w) >> 4);
		wr(0x73090, (base + n - w + (n >> 1)) >> 4);
		wr(0x73058, n >> 4);
		wr(0x7305c, (n >> 1) >> 4);
		wr(0x73034, 1);
	} else {
		wr(0x73034, 0);
	}
	wbc.last_addr = wbc.last ? wbc.last[W_PHYS] : 0;
	wbc.now_addr = wbc.now ? wbc.now[W_PHYS] : 0;
	wbc.next_addr = wbc.next ? wbc.next[W_PHYS] : 0;
	wbc.frm_time = (tv.tv_sec - wbc.last_t.tv_sec) * 1000000 + tv.tv_usec -
		       wbc.last_t.tv_usec;
	wbc.last_t = tv;
	spin_unlock_irqrestore(&wbc.lock, flags);
	return IRQ_HANDLED;
}

static bool wbc_held_add(void *b)
{
	unsigned long flags;
	bool added = false;
	int i;

	spin_lock_irqsave(&wbc.lock, flags);
	for (i = 0; i < ARRAY_SIZE(wbc.held); i++)
		if (!wbc.held[i]) {
			wbc.held[i] = b;
			added = true;
			break;
		}
	spin_unlock_irqrestore(&wbc.lock, flags);
	return added;
}

static bool wbc_held_take(void *b)
{
	unsigned long flags;
	bool found = false;
	int i;

	spin_lock_irqsave(&wbc.lock, flags);
	for (i = 0; i < ARRAY_SIZE(wbc.held); i++)
		if (b && wbc.held[i] == b) {
			wbc.held[i] = NULL;
			found = true;
			break;
		}
	spin_unlock_irqrestore(&wbc.lock, flags);
	return found;
}

/* a descriptor into the record user space gets */
static void frame_to_user(u32 *a, const u32 *b)
{
	u32 uv = b[W_PHYS] + b[W_HEIGHT] * b[W_WIDTH];

	a[0] = b[W_PHYS];
	a[1] = uv;
	a[2] = uv;
	a[4] = b[W_STRIDE];
	a[5] = b[W_WIDTH];
	a[6] = b[W_HEIGHT];
	a[8] = b[W_PTS];
	a[9] = b[W_PTS + 1];
	a[10] = (u32)(uintptr_t)b;
}

static int vo_wbc_get_frame(u32 ms, u32 *a)
{
	u32 size = wbc.attr[2] * wbc.attr[1] * 3 >> 1;
	u32 *b, *out = NULL;
	unsigned long flags;
	long t;

	t = wait_event_interruptible_timeout(wbc.wq, wbc.done_n,
					     msecs_to_jiffies(ms));
	if (t <= 0)
		return t ? t : -ETIMEDOUT;
	spin_lock_irqsave(&wbc.lock, flags);
	if (!wbc.done_n) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		return -1;
	}
	b = (u32 *)wbc.done.next;
	list_del((struct list_head *)b);
	wbc.done_n--;
	spin_unlock_irqrestore(&wbc.lock, flags);
	if (!wbc.bind[0]) {
		out = b;
	} else {
		/* the frame goes on to its bind: user space gets a copy */
		vb_get_buf(0, size, &out, ms);
		if (out) {
			void __iomem *from = ioremap_cached(b[W_PHYS], size);
			void __iomem *to = ioremap_cached(out[W_PHYS], size);
			bool copied = from && to;

			if (copied) {
				vb_flush_dcache(b[W_PHYS], (void __force *)from,
						size);
				memcpy_fromio((void __force *)to, from, size);
			}
			if (to)
				iounmap(to);
			if (from)
				iounmap(from);
			if (!copied) {
				vb_put_buf(0, out);
				vb_put_buf(wbc_list(b), b);
				return -ENOMEM;
			}
			out[W_STRIDE] = b[W_STRIDE];
			out[W_WIDTH] = b[W_WIDTH];
			out[W_HEIGHT] = b[W_HEIGHT];
			out[W_PTS] = b[W_PTS];
			out[W_PTS + 1] = b[W_PTS + 1];
		}
		vb_put_buf(wbc_list(b), b);
	}
	if (!out)
		return -1;
	if (!wbc_held_add(out)) {
		pr_err("vo: user space holds too many frames\n");
		vb_put_buf(0, out);
		return -EBUSY;
	}
	frame_to_user(a, out);
	a[3] = wbc.attr[0];
	return 0;
}

static void vo_wbc_set_depth(u32 depth)
{
	unsigned long flags;

	spin_lock_irqsave(&wbc.lock, flags);
	while (wbc.done_n)
		wbc_drop_oldest();
	wbc.depth = depth;
	spin_unlock_irqrestore(&wbc.lock, flags);
}

static int vo_wbc_bind(const u32 *a)
{
	unsigned long flags;

	if (wbc.depth) {
		pr_err("vo: bind/unbind need depth is 0\n");
		return -1;
	}
	spin_lock_irqsave(&wbc.lock, flags);
	memcpy(wbc.bind, a, sizeof(wbc.bind));
	spin_unlock_irqrestore(&wbc.lock, flags);
	return 0;
}

static void vo_wbc_off(void)
{
	unsigned long flags;
	int n = 6;

	spin_lock_irqsave(&wbc.lock, flags);
	wbc.enabled = 0;
	spin_unlock_irqrestore(&wbc.lock, flags);
	while (n-- && (wbc.last_addr || wbc.now_addr || wbc.next_addr))
		schedule_timeout_interruptible(msecs_to_jiffies(40));
}

/* HDMI: the sink's EDID, read from the DDC block on the timer */

enum { EDID_START, EDID_BLOCK0, EDID_BLOCK1 };

static void edid_read(u8 *to)
{
	int i;

	for (i = 0; i < 128; i++)
		to[i] = readl(regs + HDMI_DDC_FIFO);
}

/* the HDMI vendor block and its 4K list in the CEA extension */
static void edid_parse_cea(void)
{
	const u8 *e = edid.raw;
	u32 max_clk = edid.max_clk, vsdb = edid.vsdb;
	bool seen = false;
	int i = 0, n;

	if (e[0x80] != 2)
		goto timings;
	for (n = 0; n < 10 && i + 0x8c + 8 < sizeof(edid.raw); n++) {
		u8 tag = e[i + 0x84];
		int skip = 0;

		if (tag >> 5 != 3) {
			i += (tag & 0x1f) + 1;
			if (seen)
				break;
			continue;
		}
		seen = true;
		if (e[i + 0x85] == 0xd8) {
			i += (tag & 0x1f) + 1;
			continue;
		}
		if (e[i + 0x85] != 3)
			continue;
		edid.max_clk = e[i + 0x8b] * 5;
		if (e[i + 0x8c] & 0x80)
			skip += 2;
		if (e[i + 0x8c] & 0x40)
			skip += 2;
		if (!(e[i + 0x8c] & 0x20)) {
			edid.vsdb = 1;
			goto timings;
		}
		skip += 2;
		if (i + 0x8c + skip < sizeof(edid.raw)) {
			const u8 *p = e + i + 0x8c + skip;
			int k, len = *p >> 5;

			for (k = 1; k <= len && p + k < e + sizeof(edid.raw);
		     k++)
				if (p[k] >= 1 && p[k] <= 4)
					edid.vic_4k[p[k] - 1] = p[k];
		}
		vsdb = 1;
		max_clk = edid.max_clk;
		i += (tag & 0x1f) + 1;
	}
	edid.vsdb = vsdb;
	edid.max_clk = max_clk;
timings:
	for (i = 0; i < 4; i++) {
		const u8 *t = e + 0x36 + i * 0x12;

		edid.clock[i] = t[0] + t[1] * 0x100;
		if (edid.clock[i]) {
			edid.hactive[i] = t[2] + (t[4] & 0xf0) * 0x10;
			edid.vactive[i] = t[5] + (t[7] & 0xf0) * 0x10;
		}
	}
}

static void edid_ask(u32 offset)
{
	wr(HDMI_DDC_SEG, 0);
	wr(HDMI_DDC_OFFSET, offset);
	wr(HDMI_DDC_GO, 0);
}

static void edid_timer_fn(unsigned long state)
{
	unsigned long flags;

	spin_lock_irqsave(&hdmi_lock, flags);
	/* a read queued before the sink went */
	if (!edid.plugged) {
		spin_unlock_irqrestore(&hdmi_lock, flags);
		return;
	}
	switch (state) {
	case EDID_START:
		edid_ask(0);
		break;
	case EDID_BLOCK0:
		edid_read(edid.raw);
		edid_ask(0x80);
		break;
	case EDID_BLOCK1:
		edid_read(edid.raw + 0x80);
		edid_parse_cea();
		break;
	}
	spin_unlock_irqrestore(&hdmi_lock, flags);
}

static void edid_timer_arm(unsigned long state, unsigned long delay)
{
	edid_timer.data = state;
	mod_timer(&edid_timer, jiffies + delay);
}

static irqreturn_t vo_hdmi_int(int irq, void *data)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&hdmi_lock, flags);
	v = rd(HDMI_HPD);
	if (v & HDMI_HPD_INT) {
		wr(HDMI_HPD, v | HDMI_HPD_INT);
		if (v & HDMI_HPD_SINK) {
			edid.plugged = 1;
			edid_timer_arm(EDID_START, EDID_DELAY);
		} else {
			del_timer(&edid_timer);
			memset(&edid, 0, sizeof(edid));
		}
	}
	if (rd(HDMI_INT_ST) & 4) {
		wr(HDMI_INT_ST, 4);
		if (!rd(HDMI_DDC_OFFSET))
			edid_timer_arm(EDID_BLOCK0, 0);
		else if (rd(HDMI_DDC_OFFSET) == 0x80)
			edid_timer_arm(EDID_BLOCK1, 0);
	}
	spin_unlock_irqrestore(&hdmi_lock, flags);
	return IRQ_HANDLED;
}

/* the write-back's frames back to where they came from, before a reset */
static void wbc_give_back(void)
{
	bool to_vo = wbc.bind[0] == 15;
	unsigned long flags;
	u32 *bufs[2];
	int i;

	vo_wbc_off();
	spin_lock_irqsave(&wbc.lock, flags);
	while (wbc.done_n)
		wbc_drop_oldest();
	for (i = 0; i < ARRAY_SIZE(wbc.held); i++)
		if (wbc.held[i]) {
			vb_put_buf(0, wbc.held[i]);
			wbc.held[i] = NULL;
		}
	bufs[0] = wbc.now;
	bufs[1] = wbc.next;
	wbc.last = wbc.now = wbc.next = NULL;
	spin_unlock_irqrestore(&wbc.lock, flags);
	for (i = 0; i < 2; i++) {
		if (!bufs[i])
			continue;
		if (to_vo)
			vo_put_buf(wbc.bind[1], wbc.bind[2], bufs[i], 0);
		else
			vb_put_buf(0, bufs[i]);
	}
}

static void vo_reset(void)
{
	unsigned long flags;
	u32 n;
	int i, k;

	wbc_give_back();
	for (i = 0; i < N_DEV; i++) {
		struct vo_device *v = &vo[i];

		/* the blocks this device took, freed as well as unmapped */
		if (v->vl_virt)
			iounmap(v->vl_virt);
		if (v->vl_size)
			mmz_free(v->vl_phys, &n);
		for (k = 0; k < N_CHN; k++) {
			struct vo_chn *c = &v->chn[k];

			if (!c->pip_virt)
				continue;
			iounmap(c->pip_virt);
			mmz_free(c->buf[0].w[W_PHYS], &n);
		}
		spin_lock_irqsave(&v->lock, flags);
		memset(&v->tot_frm, 0,
		       sizeof(*v) - offsetof(struct vo_device, tot_frm));
		spin_unlock_irqrestore(&v->lock, flags);
	}
	spin_lock_irqsave(&wbc.lock, flags);
	memset(&wbc.attr, 0, offsetof(struct vo_wbc, done) -
			     offsetof(struct vo_wbc, attr));
	INIT_LIST_HEAD(&wbc.done);
	wbc.done_n = 0;
	wbc.depth = 0;
	wbc.last = wbc.now = wbc.next = NULL;
	memset(wbc.held, 0, sizeof(wbc.held));
	spin_unlock_irqrestore(&wbc.lock, flags);
	writel(1, mux + MUX_ROUTE);
	wr(REG_ROUTE + 0x20, !pllclk);
	wr(REG_ROUTE + 0x38, 4);
}

static long vo_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct {
		u32 dev, chn, ms, pad;
		u32 a[16];
	} r;
	void __user *uarg = (void __user *)arg;
	unsigned long flags;
	u32 d, chn;
	void *b;
	int ret;

	BUILD_BUG_ON(sizeof(r) != 0x50);
	BUILD_BUG_ON(sizeof(edid) != 0x24c);
	BUILD_BUG_ON(sizeof(struct vo_buf) != 0x50);
	BUILD_BUG_ON(sizeof(struct vo_chn) != 0x120);

	memset(&r, 0, sizeof(r));
	if (arg && cmd != VO_GET_EDID && copy_from_user(&r, uarg, sizeof(r))) {
		pr_err("vo_ioctl: copy_from_user error.\n");
		return -1;
	}
	switch (cmd) {
	case VO_RESET:
		mutex_lock(&vo_config);
		vo_reset();
		mutex_unlock(&vo_config);
		return 0;
	case VO_WBC_ON:
		spin_lock_irqsave(&wbc.lock, flags);
		wbc.enabled = 1;
		spin_unlock_irqrestore(&wbc.lock, flags);
		return 0;
	case VO_WBC_OFF:
		vo_wbc_off();
		return 0;
	case VO_GET_EDID:
		return copy_to_user(uarg, &edid, sizeof(edid)) ? -1 : 0;
	case VO_IOC(0x0f):
		spin_lock_irqsave(&wbc.lock, flags);
		wbc.src = r.a[0];
		wr(REG_ROUTE + 0x10, r.a[0]);
		spin_unlock_irqrestore(&wbc.lock, flags);
		return 0;
	case VO_IOC(0x10):
		return vo_wbc_set_attr(r.a);
	case VO_IOC(0x13):
		vo_wbc_set_depth(r.a[0]);
		return 0;
	case VO_IOC(0x14):
		ret = vo_wbc_get_frame(r.ms, r.a);
		if (copy_to_user(uarg, &r, sizeof(r))) {
			b = (void *)(uintptr_t)r.a[10];
			if (!ret && wbc_held_take(b))
				vb_put_buf(0, b);
			return -1;
		}
		return ret;
	case VO_IOC(0x15):
		b = (void *)(uintptr_t)r.a[10];
		if (!wbc_held_take(b))
			return -EINVAL;
		vb_put_buf(0, b);
		return 0;
	case VO_IOC(0x17):
		return vo_wbc_bind(r.a);
	case VO_IOC(0x19):
		vo_csc_set(0, r.a);
		return 0;
	case VO_IOC(0x1a):
		vo_csc_set(1, r.a);
		return 0;
	}

	d = r.dev;
	chn = r.chn;
	if (d > PIP_DEV)
		return -EINVAL;
	/*
	 * Only the channel commands carry a channel: the library leaves the
	 * field uninitialised in the device ones (set_pub_attr, the image
	 * layer, the cursor), so it is checked here, not for every command.
	 */
	switch (cmd) {
	case VO_IOC(0x02):
	case VO_IOC(0x03):
	case VO_IOC(0x04):
	case VO_IOC(0x0d):
	case VO_IOC(0x0e):
	case VO_IOC(0x18):
	case VO_IOC(0x1b):
	case VO_IOC(0x1c):
		if (chn >= N_CHN)
			return -EINVAL;
		break;
	}
	switch (cmd) {
	case VO_IOC(0x02):
		mutex_lock(&vo_config);
		ret = vo_set_chn_attr(d, chn, r.a);
		mutex_unlock(&vo_config);
		return ret;
	case VO_IOC(0x03):
		spin_lock_irqsave(&vo[d & 1].lock, flags);
		vo[d & 1].chn[chn].enabled = 1;
		spin_unlock_irqrestore(&vo[d & 1].lock, flags);
		return 0;
	case VO_IOC(0x04):
		mutex_lock(&vo_config);
		ret = vo_chn_off(d, chn);
		mutex_unlock(&vo_config);
		return ret;
	case VO_IOC(0x0d):
	case VO_IOC(0x0e):
		return vo_chn_show(d, chn, cmd == VO_IOC(0x0d));
	case VO_IOC(0x18):
		vo_set_black(d, chn);
		return 0;
	case VO_IOC(0x1b):
		if (vo_get_buf(d, chn, &b) || !b)
			return -1;
		frame_to_user(r.a, b);
		if (copy_to_user(uarg, &r, sizeof(r))) {
			vo_put_buf(d, chn, b, 0);
			return -1;
		}
		return 0;
	case VO_IOC(0x1c):
		vo_put_buf(d, chn, (void *)(uintptr_t)r.a[10], 1);
		return 0;
	}
	if (d >= N_DEV)
		return -EINVAL;
	switch (cmd) {
	case VO_IOC(0x01):
		mutex_lock(&vo_config);
		ret = vo_set_pub_attr(d, r.a);
		mutex_unlock(&vo_config);
		return ret;
	case VO_IOC(0x05):
		mutex_lock(&vo_config);
		ret = vo_set_video_layer_attr(d, r.a);
		mutex_unlock(&vo_config);
		return ret;
	case VO_IOC(0x06):
		return vo_set_image_layer(d, r.a);
	case VO_IOC(0x07):
	case VO_IOC(0x08):
		vo_set_layer_en(d, REG_IMG, &vo[d].img_en, cmd == VO_IOC(0x07));
		return 0;
	case VO_IOC(0x09):
		vo_set_cursor(d, r.a);
		return 0;
	case VO_IOC(0x0a):
	case VO_IOC(0x0b):
		vo_set_layer_en(d, REG_CUR, &vo[d].cur_en, cmd == VO_IOC(0x0a));
		return 0;
	case VO_IOC(0x0c):
		return vo_cursor_picture(d, r.a);
	case VO_IOC(0x16):
		mutex_lock(&vo_config);
		ret = wait_vpss_bufs(&vo[d], d);
		if (!ret) {
			spin_lock_irqsave(&vo[d].lock, flags);
			memset(vo[d].chn, 0, sizeof(vo[d].chn));
			vo[d].vl_used = 0;
			spin_unlock_irqrestore(&vo[d].lock, flags);
		}
		mutex_unlock(&vo_config);
		return ret;
	}
	pr_err("vo_ioctl: cmd error\n");
	return -1;
}

static int vo_open(struct inode *inode, struct file *file)
{
	atomic_inc(&vo_dev_open);
	return 0;
}

static int vo_release(struct inode *inode, struct file *file)
{
	atomic_dec(&vo_dev_open);
	return 0;
}

static const char *sync_str(u32 s)
{
	if (s == SYNC_USER)
		return "USER";
	return s < ARRAY_SIZE(vo_sync_name) ? vo_sync_name[s] : "?";
}

static void show_dev(struct seq_file *s, int n)
{
	struct vo_device *v = &vo[n];
	u32 i = v->dev_attr[1];
	const char *m2 = i & INTF_VGA ? "VGA" : i & INTF_AHD ? "AHD" :
			 i & INTF_CVBS ? "CVBS" : "";

	seq_printf(s, "%-5d  %-5s  %-5s  %-5s  %-5s  %-12s  %-7x\n", n,
		   i ? "Y" : "N", i & INTF_HDMI ? "HDMI" : "", m2,
		   i & INTF_MIPI ? "MIPI" : "", sync_str(v->dev_attr[2]),
		   v->dev_attr[0]);
}

static int vo_show(struct seq_file *s, void *p)
{
	const char *line = "--------------------------------------"
			   "-------------------------------------\n";
	int n, c;

	seq_puts(s, "[VO] openxiongmai xm8536e_vo\n\n");
	seq_printf(s, "VO DEV ATTR\n%s"
		   "DevId  DevEn  Mux1   Mux2   Mux3   InfSync       BkColor\n",
		   line);
	for (n = 0; n < N_DEV; n++)
		show_dev(s, n);
	seq_printf(s, "VO CSC ATTR\n%s"
		   "Type  Luma  Saturation  Contrast  Hue\n",
		   line);
	for (n = 0; n < 2; n++)
		seq_printf(s, "%-4s  %-4d  %-10d  %-8d  %-3d\n",
			   n ? "VGA" : "HDMI", vo_csc[n][0], vo_csc[n][1],
			   vo_csc[n][2], vo_csc[n][3]);
	seq_printf(s, "VO IMAGE LAYER ATTR\n%s"
		   "DevId  ImgEn  ImgW  ImgH  DispX  DispY  "
		   "DispW  DispH  Addr      Format    Effect\n",
		   line);
	for (n = 0; n < N_DEV; n++) {
		u32 *a = vo[n].img_attr;

		seq_printf(s, "%-5d  %-5s  %-4d  %-4d  %-5d  %-5d  "
			   "%-5d  %-5d  %-8x  %-8s  %-6X\n",
			   n, vo[n].img_en ? "Y" : "N", a[2], a[3], a[4], a[5],
			   a[6], a[7], a[1], a[0] ? "ARGB8888" : "ARGB1555",
			   a[8]);
	}
	seq_printf(s, "VO CURSOR LAYER ATTR\n%s"
		   "DevId  X     Y     Width  Height  Format    Effect\n",
		   line);
	for (n = 0; n < N_DEV; n++) {
		u32 *a = vo[n].cur_attr;

		seq_printf(s, "%-5d  %-4d  %-4d  %-5d  %-6d  %-8s  %-6X\n", n,
			   a[1], a[2], a[3], a[4],
			   a[0] ? "ARGB8888" : "ARGB1555", a[5]);
	}
	seq_printf(s, "VO VIDEO LAYER ATTR\n%s"
		   "DevId  ImgW  ImgH  DispX  DispY  DispW  DispH  Format\n",
		   line);
	for (n = 0; n < N_DEV; n++) {
		u32 *a = vo[n].vl_attr;

		seq_printf(s, "%-5d  %-4d  %-4d  %-5d  "
			   "%-5d  %-5d  %-5d  %-6s\n",
			   n, a[0], a[1], a[2], a[3], a[4], a[5], "SP420");
	}
	seq_printf(s, "VO CHN ATTR\n%s"
		   "LayerId  ChnId  ChnEn  Show  X     Y "
		   "    Width  Height  Format  Prior  Addr\n",
		   line);
	for (n = 0; n < N_DEV; n++)
		for (c = 0; c < N_CHN; c++) {
			struct vo_chn *h = &vo[n].chn[c];

			if (!h->configured)
				continue;
			seq_printf(s, "%-7d  %-5d  %-5s  %-4s  %-4d  %-4d  "
				   "%-5d  %-6d  %-6s  %-5d  %-8x\n",
				   n, c, h->enabled ? "Y" : "N",
				   h->shown ? "Y" : "N", h->attr[1], h->attr[2],
				   h->attr[3], h->attr[4], "SP420", h->attr[6],
				   h->buf[0].w[W_PHYS]);
		}
	seq_printf(s, "VO DEV INFO\n%s"
		   "Dev  TotFrm    DupFrm\n",
		   line);
	for (n = 0; n < N_DEV; n++)
		seq_printf(s, "%-3d  %-8d  %-8d\n", n, vo[n].tot_frm,
			   vo[n].dup_frm);
	seq_printf(s, "VO CHN INFO\n%s"
		   "Dev  Chn  RevcFrm   BufState\n",
		   line);
	for (n = 0; n < N_DEV; n++)
		for (c = 0; c < N_CHN; c++) {
			struct vo_chn *h = &vo[n].chn[c];

			if (h->configured)
				seq_printf(s, "%-3d  %-3d  %-8d  "
					   "%-2d  %-2d  %-2d\n",
					   n, c, vo[n].recv_frm[c],
					   h->buf[0].state, h->buf[1].state,
					   h->buf[2].state);
		}
	seq_printf(s, "VO WBC STATUS\n%s"
		   "FrmTime  FrmRate  VBSucc  VBFail  S"
		   "endCnt  LastAddr  NowAddr   NextAddr\n",
		   line);
	seq_printf(s, "%-7d  %-7d  %-6d  %-6d  %-7d  %-8x  %-8x  %-8x\n",
		   wbc.frm_time,
		   wbc.frm_time ?
			   (wbc.frm_time / 2 + 1000000) / wbc.frm_time : 0,
		   wbc.vb_ok, wbc.vb_fail, wbc.sent, wbc.last_addr,
		   wbc.now_addr, wbc.next_addr);
	if (hdmi) {
		seq_printf(s, "VO EDID INFO\n%s", line);
		for (n = 0; n < 256; n++)
			seq_printf(s, "0x%02x,%s", edid.raw[n],
				   (n & 15) == 15 ? "\n" : "");
		seq_printf(s, "VO EDID VSDB\n%s", line);
		if (edid.vsdb == 1)
			seq_printf(s, "max_clk    %dMHz\n", edid.max_clk);
		seq_printf(s, "VO EDID DETAIL TIMEING\n%s", line);
		for (n = 0; n < 4; n++)
			if (edid.clock[n] > 30)
				seq_printf(s, "%d*%d  %d \n",
					   edid.hactive[n], edid.vactive[n],
					   edid.clock[n] / 100);
		seq_printf(s, "VO EDID PLUG DETECT\n%shdmi plug %s\n", line,
			   edid.plugged ? "in" : "out");
	}
	return 0;
}

static int vo_proc_open(struct inode *inode, struct file *file)
{
	return single_open_size(file, vo_show, NULL, 16 * PAGE_SIZE);
}

static const struct file_operations vo_proc_fops = {
	.owner = THIS_MODULE,
	.open = vo_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations vo_fops = {
	.owner = THIS_MODULE,
	.open = vo_open,
	.release = vo_release,
	.unlocked_ioctl = vo_ioctl,
};

static struct miscdevice vo_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vo",
	.fops = &vo_fops,
};

static void vo_hdmi_start(void)
{
	static const u16 pins[] = { 0x174, 0x178, 0x17c, 0x180 };
	int i, ret;

	setup_timer(&edid_timer, edid_timer_fn, EDID_START);
	for (i = 0; i < ARRAY_SIZE(pins); i++)
		writel(0x82, mux + pins[i]);
	ret = request_irq(HDMI_IRQ, vo_hdmi_int, 0, "hdmi", NULL);
	if (ret) {
		pr_err("VO: VO_DEV1_IRQ request_irq failed!\n");
		hdmi = 0;
		return;
	}
	wr(0x4512c, 0x73);
	wr(0x45130, 1);
	wr(HDMI_INT_EN, 4);
	if (rd(HDMI_HPD) & HDMI_HPD_SINK)
		edid_timer_arm(EDID_START, EDID_DELAY);
}

static int __init xm8536e_vo_init(void)
{
	int i, ret;

	spin_lock_init(&wbc.lock);
	init_waitqueue_head(&wbc.wq);
	INIT_LIST_HEAD(&wbc.done);
	for (i = 0; i < N_DEV; i++)
		spin_lock_init(&vo[i].lock);
	regs = ioremap(VO_BASE, VO_SIZE);
	sys = ioremap(SYS_BASE, 0x1000);
	mux = ioremap(MUX_BASE, 0x1000);
	if (!regs || !sys || !mux) {
		pr_err("VO: ioremap video in base failed!\n");
		ret = -ENOMEM;
		goto unmap;
	}
	if (!proc_create("umap/vo", 0644, NULL, &vo_proc_fops))
		pr_err("vo: create proc failed\n");
	ret = misc_register(&vo_misc);
	if (ret) {
		pr_err("VO: register vo device failed!\n");
		goto proc;
	}
	ret = request_irq(VO_IRQ0, vo_display_int, 0, "vo0", &vo[0]);
	if (ret) {
		pr_err("VO: VO_DEV0_IRQ request_irq failed!\n");
		goto misc;
	}
	ret = request_irq(VO_IRQ1, vo_display_int, 0, "vo1", &vo[1]);
	if (ret) {
		pr_err("VO: VO_DEV1_IRQ request_irq failed!\n");
		goto irq0;
	}
	ret = request_irq(WBC_IRQ, vo_wbc_int, 0, "wbc", NULL);
	if (ret) {
		pr_err("VO: VO_DEV1_IRQ request_irq failed!\n");
		goto irq1;
	}
	if (hdmi)
		vo_hdmi_start();
	return 0;
irq1:
	free_irq(VO_IRQ1, &vo[1]);
irq0:
	free_irq(VO_IRQ0, &vo[0]);
misc:
	misc_deregister(&vo_misc);
proc:
	remove_proc_entry("umap/vo", NULL);
unmap:
	if (mux)
		iounmap(mux);
	if (sys)
		iounmap(sys);
	if (regs)
		iounmap(regs);
	return ret;
}

static void __exit xm8536e_vo_exit(void)
{
	int i;

	if (hdmi) {
		free_irq(HDMI_IRQ, NULL);
		del_timer_sync(&edid_timer);
	}
	free_irq(WBC_IRQ, NULL);
	free_irq(VO_IRQ1, &vo[1]);
	free_irq(VO_IRQ0, &vo[0]);
	misc_deregister(&vo_misc);
	remove_proc_entry("umap/vo", NULL);
	for (i = 0; i < N_DEV; i++)
		if (vo[i].vl_virt)
			iounmap(vo[i].vl_virt);
	iounmap(mux);
	iounmap(sys);
	iounmap(regs);
}

module_init(xm8536e_vo_init);
module_exit(xm8536e_vo_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8536E video output, compatible with xm_vo.ko");
