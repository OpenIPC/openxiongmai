// SPDX-License-Identifier: GPL-2.0
/*
 * The XM8520D DVR's video output (/dev/vo): a drop-in for its xm_vo.ko
 * (built as open_vo.ko with VO_CHIP=xm8520d). The XM8521DV200's driver
 * (xm_dvr_vo.c) with the XM8520D's older block: two display devices, each
 * with a video layer of 32 channels, an image (GUI) layer, a cursor and
 * colour controls; HDMI hot-plug and EDID; write-back (WBC); and a MIPI
 * panel's command list.
 *
 * VO_CHIP=xm8536d builds it for the XM8536D NVR's xm_vo.ko, this one with:
 * hdmi=1 the default; no BT.1120 output (interface 0x40 does nothing);
 * VGA without the 0x80018 write; and the panel's command list as 0x4c044f1d,
 * 256 entries of 12 bytes {5 data bytes, type, -, -, delay ms} and the
 * count: type 5 a long packet (4 bytes to +0x56470, the 5th its length),
 * type 2 a short one of the first two bytes.
 *
 * Each channel has three NV12 buffers carved from its device's video layer
 * MMZ block. They are the XM8520D's 64-byte vb descriptors, shared with
 * vpss, vi and vdec through vo_get_buf()/vo_put_buf(); the frame interrupt
 * shows the older of the next two filled ones.
 *
 * ioctls take an 80-byte record {dev, chn, timeout, -, values from word 4},
 * as the XM8521DV200's (see xm_dvr_vo.c), with these differences:
 *   0x40504f01  interfaces also 0x80 (the MIPI panel; sync 33..35) and
 *               0x40 (the BT.1120 pins); `lcd=N` is the panel's power GPIO
 *   0x40504f02  a channel: -, x, y, w, h, -, - (the stride is w rounded up
 *               to 32); 32 channels, no picture-in-picture "dev 2"
 *   0x40504f0c  the cursor picture up to 4 KiB; ARGB1555 zeros transparent
 *   0x68044f1d  the panel's command list: 256 x {32 data bytes, length,
 *               -, -, -, delay ms} and the count, 10244 bytes
 *
 * Registers at 0x31000000 (576 KiB): device n at n * 0x20000 (+0 update
 * strobe, +4 the windows' latch, +0x10 background, +0x40 + 4 * chn the
 * buffer shown, +0x1000 + 0x80 * chn the windows: three Y / C address
 * pairs at +0xc * b, +0x30..+0x38 strides, +0x40..+0x4c x0 x1 y0 y1, +0x50
 * shown, +0x54 on; +0x4000.. timing, +0x4044 frame interrupt, +0x5000 the
 * layer's scaler, +0x6000 image layer, +0x8000 its scaler, +0x9000 cursor,
 * +0xa000 its picture); +0x40000 + 0x10000 * dev the colour (+0x18.. hue,
 * +0x1000 luma, +0x1004 saturation, +0x2000 contrast); +0x44000 / +0x45000
 * HDMI, +0x55000 / +0x57000 VGA and the DACs, +0x56400.. the MIPI panel,
 * +0x65000 CVBS, +0x70000.. WBC, +0x80000 output routing. The clock
 * dividers are at 0x20000044 (vo_timing_xm8520d.h).
 *
 * Where it differs from xm_vo.ko: setting the video layer a second time
 * works; a signal while waiting for a WBC frame returns -ERESTARTSYS; the
 * frame interrupt compares the PTS of the two buffers it chooses between
 * (xm_vo.ko compares buffers 1 and 2 whichever are next); a channel and
 * device number out of range is refused.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define VO_BASE 0x31000000
#define VO_SIZE 0x90000
#define CRG_BASE 0x20000000
#define MUX_BASE 0x10020000
#define IRQ_DEV0 58
#define IRQ_DEV1 60
#define IRQ_WBC 61
#define IRQ_HDMI 107

#define N_DEV 2
#define N_CHN 32
#define N_BUF 3

#define BUF_FREE 0
#define BUF_TAKEN 1 /* being filled */
#define BUF_FULL 2
#define BUF_SHOWN 3

#define INTF_CVBS 0x01
#define INTF_AHD 0x02
#define INTF_VGA 0x04
#define INTF_HDMI 0x20
#ifdef VO_XM8536D
#define INTF_BT1120 0 /* the XM8536D's has none */
#else
#define INTF_BT1120 0x40
#endif
#define INTF_MIPI 0x80

#define WBC_TO_VO 15

/* The XM8520D's vb descriptor (64 bytes), as its vb.ko lays it out */
struct vb_buf {
	struct list_head list;
	u32 all[2];
	u32 phys, size;
	u32 stride, width, height;
	u32 pix;
	u64 pts;
	u32 bind_id, bind_dev, bind_chn;
	u32 valid;
};

/* vb.ko, mmz.ko and the kernel */
int vb_get_buf(u32 list, u32 size, struct vb_buf **out, int ms);
int vb_put_buf(u32 list, struct vb_buf *b);
int vb_flush_dcache(u32 phys, void *virt, u32 size);
int mmz_alloc(const char *name, u32 size, u32 *phys);
int mmz_free(u32 phys, u32 *size);
void clk_get_pts(u64 *pts);

/* A channel buffer: the descriptor, then xm_vo.ko's own two words */
struct vo_buf {
	struct vb_buf d;
	u32 state;
	u32 frame; /* the frame it was last taken off the screen in */
};

struct vo_chn {
	u32 attr[7]; /* stride, x, y, w, h, -, - */
	u32 alloc, en, show;
	struct vo_buf buf[N_BUF];
	u32 cur; /* the buffer shown */
};

struct vo_dev {
	u32 tot_frm, dup_frm;
	u32 recv_frm[N_CHN];
	u32 pub[15]; /* background, interface, sync, the user timing */
	u32 vl[6]; /* w, h, x, y, display w, h */
	u32 img[9]; /* format, address, w, h, x, y, display w, h, effect */
	u32 cur_attr[6]; /* format, x, y, w, h, effect */
	u32 vl_phys, vl_virt, vl_size, vl_used;
	struct vo_chn chn[N_CHN];
	u32 img_en, cur_en;
	u32 frame; /* frame interrupts */
};

/* The EDID and what is read from it */
struct vo_edid {
	u8 raw[256];
	u32 w64[64];
	u32 max_clk; /* MHz */
	u32 vsdb; /* an HDMI vendor block seen */
	u32 uhd[4]; /* its 4K modes: 1, 2, 3, 4 */
	u32 vact[4], hact[4], pclk[4]; /* detailed timings, pclk in 10 kHz */
	u32 plug;
};

static struct vo_dev vo[N_DEV];
static spinlock_t vo_lock[N_DEV];
static DEFINE_SPINLOCK(hdmi_lock);
static struct vo_edid edid;

static struct {
	spinlock_t lock;
	struct vb_buf *last, *now, *next; /* (kept by a reset) */
	u32 attr[7]; /* -, w, h, a, b, src fps, dst fps */
	u32 last_sec, last_usec, frm_time;
	u32 vb_succ, vb_fail, send_cnt;
	u32 last_addr, now_addr, next_addr;
	u32 src;
	u32 buf_size;
	u32 en;
	u32 mode, dev, chn;
	struct list_head queue;
	u32 count, depth;
	wait_queue_head_t wq;
} wbc;

static u32 csc[2][4]; /* luma, saturation, contrast, hue: HDMI, VGA */
static atomic_t vo_dev_open;
static void __iomem *regs, *crg, *mux;
static struct timer_list hdmi_timer;

#ifdef VO_XM8536D
static int hdmi = 1; /* theirs is on unless told otherwise */
#else
static int hdmi;
#endif
module_param(hdmi, int, 0444);
MODULE_PARM_DESC(hdmi, "1: HDMI hot-plug and EDID");
static int lcd;
module_param(lcd, int, 0444);
MODULE_PARM_DESC(lcd, "the MIPI panel's power GPIO (0: none)");

/* round(256 * sin(d)), d = 0..180 degrees */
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

static inline void W(u32 off, u32 v)
{
	writel(v, regs + off);
}

static inline u32 R(u32 off)
{
	return readl(regs + off);
}

static inline void crg_w(u32 off, u32 v)
{
	writel(v, crg + off);
}

static inline void mux_w(u32 off, u32 v)
{
	writel(v, mux + off);
}

static inline u32 crg_r(u32 off)
{
	return readl(crg + off);
}

static inline u32 mux_r(u32 off)
{
	return readl(mux + off);
}

/*
 * The HDMI block for a VESA mode, as vo_set_timing() sets it up for the CEA
 * ones: hs, he, vs, ve are the sync pulses' starts and ends from the end of
 * the picture. The vendor module sets only the VGA side of those modes.
 */
static void hdmi_vesa(u32 hs, u32 he, u32 vs, u32 ve)
{
	W(0x44010, hs);
	W(0x44014, he);
	W(0x44018, vs);
	W(0x4401c, ve);
	W(0x4403c, 51);
	W(0x45000, 99);
	W(0x45004, 0);
	W(0x45008, 117);
	/* the AVI InfoFrame, with no video code (VIC 0) */
	W(0x4527c, 6);
	W(0x4529c, 0);
	W(0x45280, 130);
	W(0x45284, 2);
	W(0x45288, 13);
	W(0x45290, 64);
	W(0x45294, 8);
	W(0x45298, 112);
	W(0x452a0, 64);
	W(0x450d4, 2);
	W(0x450ec, 2);
	W(0x450e4, 0);
	W(0x450dc, 67);
	W(0x450fc, 0);
	W(0x45100, 16);
	W(0x45104, 0);
	W(0x45000, 97);
}

/*
 * The transmitter's own timing (+0x45024..0x45054), from the mode device
 * `dev` was just set to: its totals and picture (+0x4000.., +0x400c,
 * +0x4014) and HDMI's sync positions (+0x44010..1c), with external timing
 * and both syncs positive in +0x45020, as Linux's inno_hdmi programs this
 * IP. Left to itself the transmitter takes its timing from the AVI
 * InfoFrame's video code: none for the VESA modes (no signal), and for the
 * CEA ones a window a pixel left of and a line below the VO's picture. Here
 * the delays are one pixel longer and one line shorter than the standard's
 * to match it.
 */
static void hdmi_timing(u32 dev)
{
	u32 d = dev << 17;
	u32 ht = R(d + 0x4000) + 1, vt = R(d + 0x4004) + 1;
	u32 w = R(d + 0x400c), h = R(d + 0x4014);
	u32 hs = R(0x44010), he = R(0x44014), vs = R(0x44018), ve = R(0x4401c);
	u32 hd = ht - w - hs + 1, vd = vt - h - vs - 1;

	W(0x45024, ht & 0xff);
	W(0x45028, ht >> 8);
	W(0x4502c, (ht - w) & 0xff);
	W(0x45030, (ht - w) >> 8);
	W(0x45034, hd & 0xff);
	W(0x45038, hd >> 8);
	W(0x4503c, (he - hs) & 0xff);
	W(0x45040, (he - hs) >> 8);
	W(0x45044, vt & 0xff);
	W(0x45048, vt >> 8);
	W(0x4504c, vt - h);
	W(0x45050, vd);
	W(0x45054, ve - vs);
	W(0x45020, 0x0d);
}

/*
 * The AVI InfoFrame each mode's set-up has just written (packet buffer 6,
 * +0x45280 on): the IT content flag set (PB3 bit 7), as this is a recorder's
 * screen, not TV video, and its checksum, which the set-up leaves at 0.
 * Without the flag a monitor may place a CEA mode by the standard's fixed
 * timing: a Dell P2217H cut the top of 1280x720. The video code is put
 * right for 1080p25 and 1080p30; the driver's 720p30 is 720p60's raster at
 * half the clock, which no CTA video code describes, so it gets none.
 */
static void hdmi_avi_it(u32 sync)
{
	u32 o, sum = 0;

	W(0x4527c, 6);
	W(0x45298, R(0x45298) | 0x80);
	/* the set-ups give 1080p25/30 and 720p30 the 60 Hz video codes */
	if (sync == 0x5)
		W(0x4529c, 33);
	else if (sync == 0x6)
		W(0x4529c, 34);
	else if (sync == 0x9)
		W(0x4529c, 0);	/* 720p60's line at half the clock: no CTA mode */
	W(0x4528c, 0);
	for (o = 0x45280; o <= 0x452c0; o += 4)
		sum += R(o) & 0xff;
	W(0x4528c, (0x100 - (sum & 0xff)) & 0xff);
}

#include "vo_timing_xm8520d.h"

/*
 * The WBC's frame-rate pattern: n of s frames, bit s - 1 the first
 * (xm_vo.ko's frtc_table, a Euclidean rhythm)
 */
static u32 frc_mask(u32 s, u32 n)
{
	u32 q, r, g, m = 0, i = 0, k;

	if (!n || n > s)
		return 0;
	q = s / n;
	r = s % n;
	g = frc_mask(n, r);
	for (k = 0; k < n; k++) {
		m |= 1u << (s - 1 - i);
		i += q + ((g >> (n - 1 - k)) & 1);
	}
	return m;
}

static int sin_deg(int d)
{
	return d < 0 ? -sintab[-d] : sintab[d];
}

/* The contrast curve: 65 points, 50 a straight line */
static void vo_con(int c, u32 dev)
{
	u32 lut[65];
	int k;

	if (c < 50) {
		u32 u = 0x20, v;

		for (k = 0; k <= 64; k++) {
			v = (50 - c) * 2 + (u >> 6);
			u += 0xff - (50 - c) * 4;
			lut[k] = v > 0xfe ? 0xff : v;
		}
	} else {
		int v;

		if (c > 99)
			c = 100;
		c -= 50;
		for (k = 0; k <= 64; k++) {
			v = 0;
			if (4 * k >= 2 * c) {
				v = (k * 0x3fc - c * 0x1fe) / (0xff - c * 4);
				if (v > 0xfe)
					v = 0xff;
			}
			lut[k] = v;
		}
	}
	for (k = 0; k <= 64; k++)
		W(0x42000 + (dev << 16) + k * 4, lut[k]);
}

/* the hue's rotation, halved off its middle */
static void vo_hue(int hue, u32 dev)
{
	int v = 180 * hue / 50 - 180, si, co;
	u32 b = 0x40000 + (dev << 16);

	if (v > 179)
		v = 180;
	if (v < -180)
		v = -180;
	si = sin_deg(v);
	if (v + 90 <= 0)
		co = -sintab[-(v + 90)];
	else if (v + 90 <= 180)
		co = sintab[v + 90];
	else
		co = -sintab[270 - v];
	if (hue != 50) {
		si /= 2;
		co /= 2;
	}
	W(b + 0x18, co);
	W(b + 0x1c, si);
	W(b + 0x28, -si);
	W(b + 0x2c, co);
}

/* the saturation: doubled while the hue is off its middle (as theirs) */
static void vo_sat(int sat, u32 dev)
{
	u32 v = (sat << 8) / 50;

	if (csc[dev][3] != 50)
		v *= 2;
	if (v > 0x3fe)
		v = 0x3ff;
	W(0x41004 + (dev << 16), v);
	W(0x41008 + (dev << 16), v);
}

static void vo_csc(u32 dev, const u32 *a)
{
	memcpy(csc[dev], a, 4 * sizeof(u32));
	W(0x41000 + (dev << 16), (int)(a[0] << 8) / 50);
	vo_sat(a[1], dev);
	vo_con(a[2], dev);
	vo_hue(a[3], dev);
}

static inline u64 buf_pts(struct vo_buf *b)
{
	return b->d.pts;
}

static int buf_index(struct vo_chn *c, void *buf)
{
	int i;

	for (i = 0; i < N_BUF; i++)
		if (buf == &c->buf[i])
			return i;
	return -1;
}

int vo_get_buf(u32 dev, u32 chn, void **buf)
{
	struct vo_chn *c;
	unsigned long flags;
	u64 best = ~0ull;
	int i, pick = -1;

	dev &= 1;
	if (chn >= N_CHN)
		return -1;
	c = &vo[dev].chn[chn];
	spin_lock_irqsave(&vo_lock[dev], flags);
	if (!c->en)
		goto fail;
	*buf = NULL;
	for (i = 0; i < N_BUF; i++) {
		struct vo_buf *b = &c->buf[i];

		if (b->state != BUF_FREE)
			continue;
		if (buf_pts(b) < best) {
			best = buf_pts(b);
			pick = i;
		}
	}
	if (pick < 0)
		goto fail;
	*buf = &c->buf[pick];
	c->buf[pick].state = BUF_TAKEN;
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return 0;
fail:
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return -1;
}
EXPORT_SYMBOL(vo_get_buf);

int vo_put_buf(u32 dev, u32 chn, void *buf, int show)
{
	struct vo_chn *c;
	unsigned long flags;
	int i;

	dev &= 1;
	if (chn >= N_CHN)
		return -1;
	c = &vo[dev].chn[chn];
	spin_lock_irqsave(&vo_lock[dev], flags);
	i = buf_index(c, buf);
	if (i < 0) {
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return -1;
	}
	if (show) {
		c->buf[i].state = BUF_FULL;
		clk_get_pts(&c->buf[i].d.pts);
	} else {
		c->buf[i].state = BUF_FREE;
	}
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return 0;
}
EXPORT_SYMBOL(vo_put_buf);


/*
 * Once a frame: each channel moves on to the older of its next two filled
 * buffers.
 */
static irqreturn_t vo_display_int(int irq, void *id)
{
	u32 dev = (u32)(uintptr_t)id, d = dev << 17, shown = 0;
	struct vo_dev *v = &vo[dev];
	unsigned long flags;
	int n;

	spin_lock_irqsave(&vo_lock[dev], flags);
	if (!R(d + 0x4044)) {
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return IRQ_NONE;
	}
	v->frame++;
	W(d + 0x4044, 0);
	for (n = 0; n < N_CHN; n++) {
		struct vo_chn *c = &v->chn[n];
		struct vo_buf *a, *b;
		int step = 0;

		if (!c->en)
			continue;
		a = &c->buf[(c->cur + 1) % N_BUF];
		b = &c->buf[(c->cur + 2) % N_BUF];
		if (a->state == BUF_FULL && buf_pts(a) != ~0ull)
			step = (b->state == BUF_FULL && buf_pts(a) > buf_pts(b)) ? 2 : 1;
		else if (b->state == BUF_FULL && buf_pts(b) != ~0ull)
			step = 2;
		if (!step)
			continue;
		c->buf[c->cur].state = BUF_FREE;
		c->buf[c->cur].frame = v->frame;
		c->cur = (c->cur + step) % N_BUF;
		c->buf[c->cur].state = BUF_SHOWN;
		W(d + 0x40 + 4 * n, c->cur);
		shown |= 1 << n;
		v->recv_frm[n]++;
	}
	v->tot_frm++;
	if (!shown)
		v->dup_frm++;
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return IRQ_HANDLED;
}

/* A WBC buffer back to where it came from (vb_buf's bind id: 8 list 1,
 * 7 list 2, else 0) */
static void wbc_put_vb(struct vb_buf *b)
{
	vb_put_buf(b->bind_id == 8 ? 1 : b->bind_id == 7 ? 2 : 0, b);
}

static struct vb_buf *wbc_pop(void)
{
	struct vb_buf *b = list_first_entry(&wbc.queue, struct vb_buf, list);

	list_del(&b->list);
	wbc.count--;
	return b;
}

/* The WBC finished a frame: pass it on and give it the next buffer */
static irqreturn_t vo_wbc_int(int irq, void *id)
{
	struct vb_buf *done;
	unsigned long flags;
	struct timeval tv;
	u32 wh;

	do_gettimeofday(&tv);
	spin_lock_irqsave(&wbc.lock, flags);
	if (!R(0x7104c)) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		return IRQ_NONE;
	}
	W(0x7104c, 0);
	done = wbc.now;
	wbc.last = wbc.now;
	wbc.now = wbc.next;
	wbc.next = NULL;
	if (done) {
		if (done->valid == 1) {
			done->bind_id = wbc.mode;
			done->bind_dev = wbc.dev;
			done->bind_chn = wbc.chn;
			if (wbc.mode == WBC_TO_VO) {
				vo_put_buf(wbc.dev, wbc.chn, done, 1);
			} else if (wbc.depth) {
				list_add_tail(&done->list, &wbc.queue);
				if (++wbc.count > wbc.depth)
					wbc_put_vb(wbc_pop());
				wake_up_interruptible(&wbc.wq);
			} else {
				wbc_put_vb(done);
			}
			wbc.send_cnt++;
		} else if (wbc.mode == WBC_TO_VO) {
			vo_put_buf(wbc.dev, wbc.chn, done, 0);
		} else {
			vb_put_buf(0, done);
		}
	}
	if (wbc.now)
		wbc.now->valid = R(0x73200) != R(0x73208);
	if (wbc.en && atomic_read(&vo_dev_open) > 0) {
		int ret;

		if (wbc.mode == WBC_TO_VO)
			ret = vo_get_buf(wbc.dev, wbc.chn, (void **)&wbc.next);
		else
			ret = vb_get_buf(0, wbc.buf_size, &wbc.next, 0);
		if (ret)
			wbc.vb_fail++;
		else
			wbc.vb_succ++;
	}
	if (wbc.next) {
		u32 p = wbc.next->phys + 0x80000000;

		wh = wbc.attr[1] * wbc.attr[2];
		W(0x73000, p >> 4);
		W(0x73010, (p + wh) >> 4);
		W(0x73080, (p + wh - wbc.attr[1]) >> 4);
		W(0x73090, (p + wh - wbc.attr[1] + wh / 2) >> 4);
		W(0x73058, wh >> 4);
		W(0x7305c, wh >> 5);
		W(0x73034, 1);
	} else {
		W(0x73034, 0);
	}
	wbc.last_addr = wbc.last ? wbc.last->phys : 0;
	wbc.now_addr = wbc.now ? wbc.now->phys : 0;
	wbc.next_addr = wbc.next ? wbc.next->phys : 0;
	wbc.frm_time = tv.tv_usec - wbc.last_usec +
		       1000000 * (tv.tv_sec - wbc.last_sec);
	wbc.last_sec = tv.tv_sec;
	wbc.last_usec = tv.tv_usec;
	spin_unlock_irqrestore(&wbc.lock, flags);
	return IRQ_HANDLED;
}

static int vo_wbc_set_attr(const u32 *a)
{
	unsigned long flags;
	u32 dev, sw, sh, size;

	/* (8192 a side: the size stays in 32 bits) */
	if (a[1] > 8192 || a[2] > 8192)
		return -1;
	size = 3 * a[2] * a[1] / 2;
	if (wbc.en) {
		pr_err("vo: vo_wbc_set_attr need disable\n");
		return -1;
	}
	spin_lock_irqsave(&wbc.lock, flags);
	memcpy(wbc.attr, a, sizeof(wbc.attr));
	if (!wbc.buf_size) {
		wbc.buf_size = size;
	} else if (size > wbc.buf_size) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		pr_err("vo: too large size\n");
		return -1;
	}
	W(0x73054, 1);
	W(0x73038, 0);
	W(0x73000, 0);
	W(0x73010, 0);
	W(0x73080, 0);
	W(0x73090, 0);
	W(0x73020, a[1] >> 4);
	W(0x73024, a[1] >> 4);
	W(0x73028, a[1] >> 4);
	W(0x7302c, a[1] >> 4);
	W(0x73030, (4 * a[3]) | (2 * a[4]) | a[3]);
	W(0x71000, a[5] - 1);
	W(0x71004, frc_mask(a[5], a[6]));
	W(0x71044, 2);
	W(0x71040, 1);
	dev = (wbc.src >> 1) & 1;
	sw = vo[dev].vl[4];
	sh = vo[dev].vl[5];
	if (!a[1] || !a[2] || sw > 16 * a[1] || sh > 4 * a[2]) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		pr_err("vo: not support destsize\n");
		return -1;
	}
	W(0x70008, (sw << 10) / a[1]);
	W(0x7000c, (sh << 10) / a[2]);
	W(0x70000, 1);
	W(0x72000, 0);
	W(0x72004, a[1]);
	W(0x72008, 0);
	W(0x72010, a[2]);
	spin_unlock_irqrestore(&wbc.lock, flags);
	return 0;
}

/* The CEA extension's HDMI vendor block: maximum TMDS clock, 4K modes */
static void edid_cea(void)
{
	const u8 *e = edid.raw;
	u32 off = 0, after = 0, n = 10, uhd[4], vsdb = edid.vsdb;
	u32 max_clk = edid.max_clk, k;

	memcpy(uhd, edid.uhd, sizeof(uhd));
	for (;;) {
		u32 hdr, len;

		/* the header and the vendor block's fields inside edid.raw */
		if (132 + off + 9 >= sizeof(edid.raw))
			break;
		hdr = e[132 + off];
		len = (hdr & 0x1f) + 1;
		if (hdr >> 5 != 3) {
			off += len;
			if (after == 1)
				break;
			after = 0;
		} else if (e[133 + off] != 3) {
			/* (xm_vo.ko steps over other vendors' blocks only
			 * when they are HDMI Forum's) */
			after = 1;
			if (e[133 + off] == 0xd8)
				off += len;
		} else {
			u32 clk = 5 * e[139 + off], fl = e[140 + off], lat = 0;
			u32 p, cnt;

			if (fl & 0x80)
				lat += 2;
			if (fl & 0x40)
				lat += 2;
			if (!(fl & 0x20)) {
				memcpy(edid.uhd, uhd, sizeof(uhd));
				edid.max_clk = clk;
				edid.vsdb = 1;
				return;
			}
			lat += 2;
			p = off + 140 + lat;
			cnt = p < sizeof(edid.raw) ? e[p] >> 5 : 0;
			for (k = 1; k <= cnt && p + k < sizeof(edid.raw); k++)
				if (e[p + k] >= 1 && e[p + k] <= 4)
					uhd[e[p + k] - 1] = e[p + k];
			max_clk = clk;
			vsdb = 1;
			off += len;
			after = 1;
		}
		if (!--n)
			break;
	}
	memcpy(edid.uhd, uhd, sizeof(uhd));
	edid.vsdb = vsdb;
	edid.max_clk = max_clk;
}

/*
 * HDMI DDC, one step per call: 0 asks for the EDID's first block, 1 takes
 * it and asks for the second, 2 takes that and reads it.
 */
static void hdmi_timer_fn(unsigned long step)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&hdmi_lock, flags);
	if (step == 0) {
		W(0x4513c, 0);
		W(0x45138, 0);
		W(0x45134, 0);
	} else if (step == 1) {
		for (i = 0; i < 128; i++)
			edid.raw[i] = R(0x45140);
		W(0x4513c, 0);
		W(0x45138, 128);
		W(0x45134, 0);
	} else if (step == 2) {
		for (i = 128; i < 256; i++)
			edid.raw[i] = R(0x45140);
		if (edid.raw[128] == 2)
			edid_cea();
		for (i = 0; i < 4; i++) {
			const u8 *t = edid.raw + 54 + 18 * i;

			edid.pclk[i] = t[0] | t[1] << 8;
			if (edid.pclk[i]) {
				edid.hact[i] = t[2] + 16 * (t[4] & 0xf0);
				edid.vact[i] = t[5] + 16 * (t[7] & 0xf0);
			}
		}
	}
	spin_unlock_irqrestore(&hdmi_lock, flags);
}

static void hdmi_step(unsigned long step, unsigned long when)
{
	hdmi_timer.data = step;
	hdmi_timer.expires = when;
	if (!timer_pending(&hdmi_timer))
		add_timer(&hdmi_timer);
}

static irqreturn_t vo_hdmi_int(int irq, void *id)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&hdmi_lock, flags);
	v = R(0x45320);
	if (v & 2) {
		W(0x45320, v | 2);
		if (v & 0x80) {
			edid.plug = 1;
			hdmi_step(0, jiffies + 50);
		} else {
			memset(&edid, 0, sizeof(edid));
		}
	}
	if (R(0x45304) & 4) {
		W(0x45304, 4);
		if (!R(0x45138))
			hdmi_step(1, jiffies);
		else if (R(0x45138) == 128)
			hdmi_step(2, jiffies);
	}
	spin_unlock_irqrestore(&hdmi_lock, flags);
	return IRQ_HANDLED;
}

/* Wait for the device's buffers held by vpss and the others; 0 or -1 */
static int wait_taken(u32 dev)
{
	int n, i, tries = 0;

	for (n = 0; n < N_CHN; n++) {
		struct vo_chn *c = &vo[dev].chn[n];

		if (c->en || c->show) {
			pr_err("vo: reset video layer error dev%d chn %d enable\n",
			       dev, n);
			return -1;
		}
		for (i = 0; i < N_BUF; i++)
			while (c->buf[i].state == BUF_TAKEN) {
				if (schedule_timeout_interruptible(msecs_to_jiffies(10)) ||
				    tries++ > 200)
					return -1;
			}
	}
	return 0;
}

/* the MIPI panel's power pin: low while the timing changes */
static void lcd_power(u32 on)
{
	if (lcd > 0)
		mux_w(4 * lcd, on ? 0xc00 : 0x400);
}

/* the device's windows cleared, behind the latch */
static void vo_clear_regs_mem(u32 dev)
{
	u32 d = dev << 17, n, o;

	W(d + 4, 1);
	udelay(1);
	for (n = 0; n < N_CHN; n++)
		for (o = 0; o < 0x5c; o += 4)
			W(d + 0x1000 + 0x80 * n + o, 0);
	udelay(1);
	W(d + 4, 0);
	W(d, 1);
}

/*
 * The HDMI audio InfoFrame: two channels of LPCM. Sinks may stay silent
 * without one. The packet buffer's index (6: the AVI one, which the timing
 * writes; 8: audio) is at +0x4527c, its bytes from +0x45280.
 */
static void hdmi_audio_infoframe(void)
{
	static const u8 aai[14] = { 0x84, 0x01, 0x0a, 0x70, 0x01 };
	int i;

	W(0x4527c, 8);
	for (i = 0; i < ARRAY_SIZE(aai); i++)
		W(0x45280 + 4 * i, aai[i]);
}

/*
 * One set-up at a time, whichever device: both write the HDMI InfoFrames
 * through one window, whose index (+0x4527c) the other would change midway.
 */
static DEFINE_MUTEX(pub_lock);

/* 0x40504f01: a device's interface and timing */
static int vo_set_pub_attr(const u32 *r)
{
	u32 dev = r[0], d = dev << 17, intf = r[5], sync = r[6], avi_hdr = 0;
	unsigned long flags;
	int i;

#ifdef VO_XM8536D
	/* no BT.1120, in the routing or the timings */
	intf &= ~0x40u;
#endif
	if (dev > 1) {
		pr_err("vo: not support dev %d\n", dev);
		return -1;
	}
	lcd_power(0);
	vo_clear_regs_mem(dev);
	if (!dev) {
		W(0x80064, 0);
		udelay(50);
		W(0x80064, 1);
		udelay(50);
	}
	spin_lock_irqsave(&vo_lock[dev], flags);
	memcpy(vo[dev].pub, r + 4, sizeof(vo[dev].pub));
	W(d + 0x4018, 0);
	if (intf & INTF_HDMI)
		W(0x80000, dev);
	if (intf & INTF_CVBS)
		W(0x80008, dev);
	if (intf & 0x80000000)
		W(0x80004, dev);
	if (intf & INTF_BT1120) {
		mux_w(0x168, 0x400);
		mux_w(0x16c, 0x400);
		for (i = 0x108; i < 0x168; i += 4)
			mux_w(i, 0x84);
		W(0x80004, dev);
	}
	if (intf & INTF_VGA) {
		mux_w(0x168, 0x400);
		mux_w(0x16c, 0x400);
		W(0x80004, dev);
		W(0x57004, 21);
#ifndef VO_XM8536D
		W(0x80018, 0);
#endif
		W(0x57008, 4);
		W(0x55080, 0);
		W(0x55084, 128);
		W(0x55088, 128);
	}
	if (intf & INTF_AHD) {
		W(0x80014, 4);
		W(0x80018, 1);
		W(0x80008, dev);
		W(0x57004, 21);
		W(0x57008, 4);
	}
	if (intf & INTF_CVBS) {
		W(0x80014, 6);
		W(0x80018, 1);
		W(0x80008, dev);
		W(0x57004, 21);
		W(0x57008, 4);
	}
	if (intf & INTF_HDMI) {
		/* mark the AVI InfoFrame's header unwritten: only the modes
		 * that set HDMI up write it, and only those get the timing;
		 * for the others it is put back as it was */
		W(0x4527c, 6);
		avi_hdr = R(0x45280);
		W(0x45280, 0);
	}
	vo_set_timing(dev, intf, sync, r);
	if (intf & INTF_HDMI) {
		W(0x4527c, 6);
		if (R(0x45280) == 0x82) {
			hdmi_timing(dev);
			hdmi_avi_it(sync);
		} else {
			W(0x45280, avi_hdr);
			W(0x45020, 0);
		}
	}
	W(d + 0x10, r[4]);
	W(d + 0x4018, 1);
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	if (intf & INTF_HDMI) {
		/* the HDMI PHY's PLLs */
		for (i = 12; ; ) {
			if ((R(0x456a4) & 1) && (R(0x456bc) & 1))
				break;
			schedule_timeout_interruptible(msecs_to_jiffies(10));
			if (!--i) {
				pr_err("vo: set_pub_attr timeout\n");
				break;
			}
		}
		W(0x456d4, 12);
		W(0x456d8, 16);
		W(0x456dc, 16);
		W(0x456e0, 16);
		W(0x45714, 1);
		W(0x45338, 0);
		schedule_timeout_interruptible(msecs_to_jiffies(100));
		W(0x45338, 1);
		schedule_timeout_interruptible(msecs_to_jiffies(100));
		W(0x45730, 0);
		schedule_timeout_interruptible(msecs_to_jiffies(100));
		W(0x45730, 15);
		hdmi_audio_infoframe();
	}
	vo_clear_regs_mem(dev);
	if (intf & (INTF_VGA | INTF_BT1120)) {
		mux_w(0x168, 0x84);
		mux_w(0x16c, 0x84);
	}
	if (lcd > 0) {
		schedule_timeout_interruptible(msecs_to_jiffies(1000));
		lcd_power(1);
	}
	return 0;
}



/* a device's video-layer block unmapped and given back */
static void layer_free(struct vo_dev *v)
{
	u32 size;

	if (v->vl_virt)
		iounmap((void __iomem *)(uintptr_t)v->vl_virt);
	if (v->vl_phys)
		mmz_free(v->vl_phys, &size);
	v->vl_virt = v->vl_phys = v->vl_size = v->vl_used = 0;
}

/* 0x40504f05: the video layer, its block allocated the first time */
static int vo_set_layer(const u32 *r)
{
	u32 dev = r[0], w = r[4], h = r[5], dw = r[8], dh = r[9];
	u32 d = (dev & 1) << 17, phys = 0, size = 0;
	void __iomem *virt = NULL;
	struct vo_dev *v;
	unsigned long flags;
	char name[32];

	if (dev > 1)
		return -1;
	v = &vo[dev];
	if (!dw || !dh || w > 0x1000 || (dw != w && w > 0xa80)) {
		pr_err("vo: set_video_layer_attr error [%d, %d][%d, %d, %d, %d]\n",
		       r[4], r[5], r[6], r[7], r[8], r[9]);
		return -1;
	}
	if (v->vl_size) {
		if (v->vl_size < 3 * ((3 * h * w) >> 1)) {
			pr_err("vo: too large size\n");
			return -1;
		}
	} else {
		u32 a = (w + 383) & 0xfffffe80;

		snprintf(name, sizeof(name), "vo_v_layer[%d]", dev);
		size = a * 3 * h + ((a * 3 * h) >> 1);
		if (mmz_alloc(name, size, &phys)) {
			pr_err("vo: can't malloc memory\n");
			return -1;
		}
		virt = ioremap(phys, size);
	}
	if (wait_taken(dev)) {
		/* a block just allocated goes back */
		if (virt)
			iounmap(virt);
		if (phys)
			mmz_free(phys, &size);
		return -1;
	}
	spin_lock_irqsave(&vo_lock[dev], flags);
	memcpy(v->vl, r + 4, sizeof(v->vl));
	if (!v->vl_size) {
		v->vl_phys = phys;
		v->vl_size = size;
		v->vl_virt = (u32)(uintptr_t)virt;
	}
	v->vl_used = 0;
	memset(v->chn, 0, sizeof(v->chn));
	/* (+0x4020 and +0x4040 device 0's, whichever device: as xm_vo.ko) */
	W(0x4020, h >> 1);
	W(d + 0x5000, (w << 10) / dw);
	W(d + 0x5004, (h << 10) / dh);
	W(d + 0x5040, w != dw || h != dh);
	W(0x4040, 1);
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return 0;
}

static void buf_black(void *p, u32 stride, u32 h)
{
	if (!p || !stride || !h)
		return;
	memset(p, 0x10, stride * h);
	if ((stride * h) >> 1)
		memset(p + stride * h, 0x80, (stride * h) >> 1);
}

/* 0x40504f02: a channel's window and buffers */
static int vo_set_chn_attr(u32 *r)
{
	u32 dev = r[0] & 1, n = r[1], stride, h = r[8], size;
	u32 win = (dev << 17) + 0x1000 + (n << 7), i, k;
	struct vo_dev *v = &vo[dev];
	struct vo_chn *c;
	unsigned long flags;
	void *virt;
	int tries = 0;

	if (r[0] > 1 || n >= N_CHN)
		return -1;
	c = &v->chn[n];
	spin_lock_irqsave(&vo_lock[dev], flags);
	stride = (r[7] + 31) & ~31;
	r[4] = stride;
	if (!memcmp(c->attr, r + 4, sizeof(c->attr))) {
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return 0;
	}
	if (c->show) {
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		pr_err("vo: set chn attr error dev%d chn %d show\n", dev, n);
		return -1;
	}
	if (c->alloc == 1) {
		/* made over only when it is the one channel with buffers: the
		 * layer's block then starts again */
		for (k = 0; k < N_CHN; k++)
			if (k != n && v->chn[k].alloc == 1) {
				spin_unlock_irqrestore(&vo_lock[dev], flags);
				return -1;
			}
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		for (i = 0; i < N_BUF; i++)
			while (c->buf[i].state == BUF_TAKEN)
				if (schedule_timeout_interruptible(msecs_to_jiffies(10)) ||
				    tries++ > 200)
					return -1;
		spin_lock_irqsave(&vo_lock[dev], flags);
		v->vl_used = 0;
	}
	size = (3 * h * stride) >> 1;
	if (3 * size > v->vl_size - v->vl_used) {
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		pr_err("vo: chn %d out of buf\n", n);
		return -1;
	}
	virt = (void *)(uintptr_t)v->vl_virt;
	for (i = 0; i < N_BUF; i++) {
		struct vb_buf *d = &c->buf[i].d;

		d->stride = stride;
		d->height = h;
		d->phys = v->vl_phys + v->vl_used;
		d->size = size;
		if (virt)
			buf_black(virt + v->vl_used, stride, h);
		v->vl_used += size;
	}
	c->alloc = 1;
	memcpy(c->attr, r + 4, sizeof(c->attr));
	W((dev << 17) + 4, 1);
	udelay(1);
	W(win + 0x54, 1);
	W(win + 0x30, stride);
	W(win + 0x34, stride);
	W(win + 0x38, stride);
	W(win + 0x40, r[5]);
	W(win + 0x44, r[5] + r[7] - 1);
	W(win + 0x48, r[6]);
	W(win + 0x4c, r[6] + h - 1);
	for (i = 0; i < N_BUF; i++) {
		W(win + 0xc * i, c->buf[i].d.phys);
		W(win + 0xc * i + 4, c->buf[i].d.phys + stride * h);
	}
	udelay(1);
	W((dev << 17) + 4, 0);
	W((dev << 17) + 0x40 + 4 * n, 0);
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return 0;
}

/* 0x40504f04: a channel off */
static int vo_chn_disable(const u32 *r)
{
	u32 dev = r[0] & 1, n = r[1];
	unsigned long flags;

	if (n >= N_CHN)
		return -1;
	spin_lock_irqsave(&vo_lock[dev], flags);
	vo[dev].chn[n].en = 0;
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	return 0;
}

/* 0x40504f0d / 0e: shown or hidden at the next frame; waits for it */
static int vo_chn_show(const u32 *r, bool show)
{
	u32 dev = r[0] & 1, n = r[1], d = dev << 17;
	struct vo_chn *c;
	unsigned long flags;
	int tries = 12;

	if (n >= N_CHN)
		return -1;
	c = &vo[dev].chn[n];
	if (show ? c->show == 1 : !c->show)
		return 0;
	spin_lock_irqsave(&vo_lock[dev], flags);
	if (!show || c->en == 1) {
		c->show = show;
		W(d + 4, 1);
		udelay(1);
		W(d + 0x1050 + (n << 7), show);
		udelay(1);
		W(d + 4, 0);
		W(d, 1);
	}
	spin_unlock_irqrestore(&vo_lock[dev], flags);
	while (R(d) == 1) {
		if (schedule_timeout_interruptible(msecs_to_jiffies(10)) ||
		    !--tries) {
			pr_err("vo dev[%d] chn[%d] %s timeout out\n", dev, n,
			       show ? "show" : "hide");
			return -1;
		}
	}
	return 0;
}

/* 0x40504f14: a captured frame, waiting up to r[2] ms */
static int vo_wbc_get(u32 *r)
{
	struct vb_buf *b, *out = NULL;
	unsigned long flags;
	long t;

	t = msecs_to_jiffies(r[2]);
	if (!wbc.count) {
		t = wait_event_interruptible_timeout(wbc.wq, wbc.count, t);
		if (t < 0)
			return -ERESTARTSYS;
	}
	if (!t)
		return -ERESTARTSYS;
	spin_lock_irqsave(&wbc.lock, flags);
	if (!wbc.count) {
		spin_unlock_irqrestore(&wbc.lock, flags);
		return -ERESTARTSYS;
	}
	b = wbc_pop();
	spin_unlock_irqrestore(&wbc.lock, flags);
	if (wbc.mode) {
		/* a copy in a buffer of the caller's own */
		u32 size = 3 * wbc.attr[2] * wbc.attr[1] / 2;

		vb_get_buf(0, size, &out, r[2]);
		if (out) {
			void __iomem *src = ioremap(b->phys, size);
			void __iomem *dst = ioremap(out->phys, size);

			if (src && dst) {
				vb_flush_dcache(b->phys, (void __force *)src, size);
				memcpy_fromio((void __force *)dst, src, size);
			}
			if (src)
				iounmap(src);
			if (dst)
				iounmap(dst);
			out->stride = b->stride;
			out->width = b->width;
			out->height = b->height;
			out->pts = b->pts;
		}
		wbc_put_vb(b);
	} else {
		out = b;
	}
	if (!out)
		return -1;
	r[4] = out->phys;
	r[5] = out->phys + out->height * out->width;
	r[6] = r[5];
	r[7] = wbc.attr[0];
	r[8] = out->stride;
	r[9] = out->width;
	r[10] = out->height;
	r[12] = (u32)out->pts;
	r[13] = (u32)(out->pts >> 32);
	r[14] = (u32)(uintptr_t)out;
	return 0;
}

#ifndef VO_XM8536D
/*
 * 0x68044f1d: the MIPI panel's command list, sent through the DSI packet
 * FIFO: {32 data bytes, length, -, -, -, delay ms} x 256 and the count. A
 * 2-byte command is a short packet (+0x5646c), longer ones go word by word
 * to +0x56470 and then their header.
 */
struct panel_cmd {
	u8 data[32];
	u8 len, pad[3];
	u32 delay;
};

static int vo_panel_cmds(void __user *u)
{
	struct panel_cmd *cmd;
	u32 n, i, k;
	int ret = 0;

	cmd = (void *)__get_free_pages(GFP_KERNEL, 2);
	if (!cmd) {
		pr_err("vo: get_free_pages failed\n");
		return -1;
	}
	if (copy_from_user(cmd, u, 0x2804)) {
		free_pages((unsigned long)cmd, 2);
		pr_err("vo_ioctl: copy_from_user error.\n");
		return -1;
	}
	n = *(u32 *)((u8 *)cmd + 0x2800);
	if (n > 0x100) {
		ret = -1;
		goto out;
	}
	/* each no more than its 32 data bytes, checked before any is sent */
	for (i = 0; i < n; i++)
		if (cmd[i].len > sizeof(cmd[i].data)) {
			ret = -EINVAL;
			goto out;
		}
	for (i = 0; i < n; i++) {
		const struct panel_cmd *c = &cmd[i];

		if (c->len == 2) {
			W(0x5646c, ((c->data[0] + (c->data[1] << 8)) << 8) + 0x23);
		} else if (c->len) {
			for (k = 0; k < c->len; k += 4) {
				u32 w = 0, b;

				for (b = 0; b < 4 && k + b < c->len; b++)
					w |= c->data[k + b] << (8 * b);
				W(0x56470, w);
			}
			W(0x5646c, (c->len << 8) + 0x29);
		}
		udelay(10);
		if (c->delay)
			schedule_timeout_interruptible(msecs_to_jiffies(c->delay));
	}
out:
	free_pages((unsigned long)cmd, 2);
	return ret;
}
#endif

#ifdef VO_XM8536D
/*
 * 0x4c044f1d: the XM8536D's panel command list, 256 x {5 data bytes, type,
 * -, -, delay ms} and the count: type 5 a long packet (4 bytes to the
 * packet FIFO, the 5th its length), 2 a short one, others nothing.
 */
struct panel_cmd12 {
	u8 data[5];
	u8 type, pad[2];
	u32 delay;
};

static DEFINE_MUTEX(panel_lock);
#define PANEL_DELAY_MAX 1000
#define PANEL_TOTAL_MAX 5000

static int vo_panel_cmds12(void __user *u)
{
	struct panel_cmd12 *cmd;
	u32 n, i, total;
	int ret = 0;

	cmd = kmalloc(0xc04, GFP_KERNEL);
	if (!cmd) {
		pr_err("vo: kmalloc failed\n");
		return -1;
	}
	if (copy_from_user(cmd, u, 0xc04)) {
		kfree(cmd);
		pr_err("vo_ioctl: copy_from_user error.\n");
		return -1;
	}
	n = *(u32 *)((u8 *)cmd + 0xc00);
	if (n > 0x100) {
		ret = -1;
		goto out;
	}
	/* a panel's start-up waits ms, not minutes: a second each, five in
	 * all, so one list cannot hold the lock for long
	 */
	for (i = 0, total = 0; i < n; i++) {
		if (cmd[i].delay > PANEL_DELAY_MAX) {
			ret = -1;
			goto out;
		}
		total += cmd[i].delay;
	}
	if (total > PANEL_TOTAL_MAX) {
		ret = -1;
		goto out;
	}
	/* one list at a time, its delays kept whole */
	mutex_lock(&panel_lock);
	for (i = 0; i < n; i++) {
		const struct panel_cmd12 *c = &cmd[i];
		u32 v;

		if (c->type == 5) {
			W(0x56470, c->data[0] | c->data[1] << 8 |
				   c->data[2] << 16 | c->data[3] << 24);
			W(0x5646c, (c->data[4] << 8) + 0x29);
		} else if (c->type == 2) {
			v = c->data[0] + (c->data[1] << 8);
			W(0x5646c, (v << 8) + 0x23);
		}
		udelay(10);
		if (c->delay)
			msleep(c->delay);
	}
	mutex_unlock(&panel_lock);
out:
	kfree(cmd);
	return ret;
}
#endif

static long vo_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	unsigned long flags;
	u32 r[21], dev, d;
	int ret = 0, i;

	memset(r, 0, sizeof(r));
	if (u && cmd != 0x824c4f1e && copy_from_user(r, u, sizeof(r))) {
		pr_err("vo_ioctl: copy_from_user error.\n");
		return -1;
	}
	dev = r[0];
	d = (dev & 1) << 17;
	switch (cmd) {
	case 0x4f00:
		/* (theirs keeps the blocks and finds them again by name) */
		for (i = 0; i < N_DEV; i++)
			layer_free(&vo[i]);
		memset(vo, 0, sizeof(vo));
		spin_lock_init(&vo_lock[0]);
		spin_lock_init(&vo_lock[1]);
		/* (theirs forgets the WBC's buffers in flight too) */
		memset(&wbc.attr, 0, sizeof(wbc) - offsetof(typeof(wbc), attr));
		INIT_LIST_HEAD(&wbc.queue);
		init_waitqueue_head(&wbc.wq);
		W(0x80020, 1);
		W(0x80038, 4);
		W(0x80044, 4);
		return 0;
	case 0x40504f01:
		mutex_lock(&pub_lock);
		ret = vo_set_pub_attr(r);
		mutex_unlock(&pub_lock);
		return ret;
	case 0x40504f02:
		return vo_set_chn_attr(r);
	case 0x40504f03:
		if (r[1] >= N_CHN)
			return -1;
		spin_lock_irqsave(&vo_lock[dev & 1], flags);
		vo[dev & 1].chn[r[1]].en = 1;
		spin_unlock_irqrestore(&vo_lock[dev & 1], flags);
		return 0;
	case 0x40504f04:
		return vo_chn_disable(r);
	case 0x40504f05:
		return vo_set_layer(r);
	case 0x40504f06:
		if (dev > 1 || !r[10] || !r[11])
			return -1;
		d = dev << 17;
		spin_lock_irqsave(&vo_lock[dev], flags);
		memcpy(vo[dev].img, r + 4, sizeof(vo[dev].img));
		W(d + 0x6038, r[4]);
		W(d + 0x6014, r[6] * (r[4] ? 4 : 2));
		W(d + 0x6010, r[6] / (r[4] ? 1 : 2));
		W(d + 0x600c, r[7]);
		W(d + 0x6028, r[5]);
		W(d + 0x6018, r[8]);
		W(d + 0x6020, r[9]);
		W(d + 0x601c, r[8] + r[10] - 1);
		W(d + 0x6024, r[9] + r[11] - 1);
		W(d + 0x6044, 1);
		W(d + 0x603c, (r[12] >> 8) & 0xff);
		W(d + 0x6040, (r[12] >> 16) & 0xff);
		W(d + 0x6000, 1);
		W(d + 0x8000, (r[6] << 10) / r[10]);
		W(d + 0x8004, (r[7] << 10) / r[11]);
		/* at 1:1 the scaler shifts the picture a pixel left and up
		 * (column 0 and the last line repeat their neighbours), so
		 * run it only when the size really changes */
		W(d + 0x8040, r[6] != r[10] || r[7] != r[11]);
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return 0;
	case 0x40504f07:
	case 0x40504f08:
		if (dev > 1)
			return -1;
		d = dev << 17;
		spin_lock_irqsave(&vo_lock[dev], flags);
		vo[dev].img_en = cmd == 0x40504f07;
		W(d + 0x6004, vo[dev].img_en);
		W(d + 0x6000, 1);
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return 0;
	case 0x40504f09:
		if (dev > 1)
			return -1;
		d = dev << 17;
		spin_lock_irqsave(&vo_lock[dev], flags);
		memcpy(vo[dev].cur_attr, r + 4, sizeof(vo[dev].cur_attr));
		/* kept inside the active width */
		if (r[5] >= R(d + 0x400c) - r[7])
			r[5] = R(d + 0x400c) - r[7];
		W(d + 0x9038, r[4]);
		W(d + 0x9010, r[5]);
		W(d + 0x9018, r[6]);
		W(d + 0x9014, r[5] + r[7] - 1);
		W(d + 0x901c, r[6] + r[8] - 1);
		W(d + 0x9034, 1);
		W(d + 0x902c, (r[9] >> 8) & 0xff);
		W(d + 0x9030, 0);
		W(d + 0x9024, (r[9] >> 24) & 0xf);
		W(d + 0x9028, r[9] >> 28);
		W(d + 0x9000, 1);
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return 0;
	case 0x40504f0a:
	case 0x40504f0b:
		if (dev > 1)
			return -1;
		d = dev << 17;
		spin_lock_irqsave(&vo_lock[dev], flags);
		vo[dev].cur_en = cmd == 0x40504f0a;
		W(d + 0x9004, vo[dev].cur_en);
		W(d + 0x9000, 1);
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return 0;
	case 0x40504f0c: {
		u32 len = r[5], *pic;

		if (dev > 1 || !r[4] || len > 0x1000)
			return -1;
		d = dev << 17;
		pic = kzalloc(len + 4, GFP_KERNEL);
		if (!pic) {
			pr_err("vo: kmalloc failed\n");
			return -1;
		}
		if (copy_from_user(pic, (void __user *)(uintptr_t)r[4], len)) {
			kfree(pic);
			pr_err("vo: copy_from_user error.\n");
			return -1;
		}
		W(d + 0x9008, 1);
		for (i = 0; i < len; i += 4) {
			u32 px = pic[i / 4];

			/* ARGB1555: a 0 pixel transparent */
			if (!vo[dev].cur_attr[0]) {
				if (!(px & 0xffff))
					px |= 0x8000;
				if (!(px >> 16))
					px |= 0x80000000;
			}
			W(d + 0xa000 + i, px);
		}
		W(d + 0x9008, 0);
		kfree(pic);
		return 0;
	}
	case 0x40504f0d:
	case 0x40504f0e:
		return vo_chn_show(r, cmd == 0x40504f0d);
	case 0x40504f0f:
		spin_lock_irqsave(&wbc.lock, flags);
		wbc.src = r[4];
		W(0x80010, r[4]);
		spin_unlock_irqrestore(&wbc.lock, flags);
		return 0;
	case 0x40504f10:
		return vo_wbc_set_attr(r + 4);
	case 0x4f11:
	case 0x4f12:
		spin_lock_irqsave(&wbc.lock, flags);
		wbc.en = cmd == 0x4f11;
		spin_unlock_irqrestore(&wbc.lock, flags);
		/* off: until the WBC lets go of its buffers */
		for (i = 6; cmd == 0x4f12 && i; i--) {
			if (!(wbc.last_addr | wbc.now_addr | wbc.next_addr))
				break;
			schedule_timeout_interruptible(msecs_to_jiffies(40));
		}
		return 0;
	case 0x40504f13:
		spin_lock_irqsave(&wbc.lock, flags);
		while (wbc.count)
			wbc_put_vb(wbc_pop());
		wbc.depth = r[4];
		spin_unlock_irqrestore(&wbc.lock, flags);
		return 0;
	case 0x40504f14:
		ret = vo_wbc_get(r);
		break;
	case 0x40504f15:
		vb_put_buf(0, (struct vb_buf *)(uintptr_t)r[14]);
		return 0;
	case 0x40504f16:
		if (dev > 1 || wait_taken(dev))
			return -1;
		spin_lock_irqsave(&vo_lock[dev], flags);
		memset(vo[dev].chn, 0, sizeof(vo[dev].chn));
		vo[dev].vl_used = 0;
		spin_unlock_irqrestore(&vo_lock[dev], flags);
		return 0;
	case 0x40504f17:
		if (wbc.depth) {
			pr_err("vo: bind/unbind need depth is 0\n");
			return -1;
		}
		spin_lock_irqsave(&wbc.lock, flags);
		wbc.mode = r[4];
		wbc.dev = r[5];
		wbc.chn = r[6];
		spin_unlock_irqrestore(&wbc.lock, flags);
		return 0;
	case 0x40504f18: {
		struct vo_dev *v = &vo[dev & 1];
		struct vo_chn *c;

		if (r[1] >= N_CHN)
			return -1;
		c = &v->chn[r[1]];
		spin_lock_irqsave(&vo_lock[dev & 1], flags);
		for (i = 0; i < N_BUF; i++) {
			struct vb_buf *b = &c->buf[i].d;

			if (!b->phys || !b->size || !v->vl_virt)
				continue;
			buf_black((void *)(uintptr_t)v->vl_virt + b->phys -
				  v->vl_phys, b->stride, b->height);
		}
		spin_unlock_irqrestore(&vo_lock[dev & 1], flags);
		return 0;
	}
	case 0x40504f19:
	case 0x40504f1a:
		vo_csc(cmd == 0x40504f1a, r + 4);
		return 0;
	case 0x40504f1b: {
		struct vb_buf *b = NULL;

		ret = vo_get_buf(dev, r[1], (void **)&b);
		if (ret) {
			ret = -1;
			break;
		}
		r[4] = b->phys;
		/* the chroma where the display reads it (theirs multiplies the
		 * width, which these buffers never had set) */
		r[5] = b->phys + b->height * b->stride;
		r[6] = r[5];
		r[8] = b->stride;
		r[9] = b->width;
		r[10] = b->height;
		r[12] = (u32)b->pts;
		r[13] = (u32)(b->pts >> 32);
		r[14] = (u32)(uintptr_t)b;
		break;
	}
	case 0x40504f1c:
		vo_put_buf(dev, r[1], (void *)(uintptr_t)r[14], 1);
		return 0;
#ifdef VO_XM8536D
	case 0x4c044f1d:
		return vo_panel_cmds12(u);
#else
	case 0x68044f1d:
		return vo_panel_cmds(u);
#endif
	case 0x824c4f1e: {
		struct vo_edid *e = kmalloc(sizeof(*e), GFP_KERNEL);

		if (!e)
			return -1;
		spin_lock_irqsave(&hdmi_lock, flags);
		*e = edid;
		spin_unlock_irqrestore(&hdmi_lock, flags);
		ret = copy_to_user(u, e, sizeof(*e)) ? -1 : 0;
		kfree(e);
		if (ret)
			pr_err("vo_ioctl edid: copy_to_user error.\n");
		return ret;
	}
	default:
		pr_err("vo_ioctl: cmd error\n");
		return -1;
	}
	if (copy_to_user(u, r, sizeof(r))) {
		pr_err("vo_ioctl: copy_to_user error.\n");
		return -1;
	}
	return ret;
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

static const struct file_operations vo_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = vo_ioctl,
	.open = vo_open,
	.release = vo_release,
};

static struct miscdevice vo_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vo",
	.fops = &vo_fops,
};

static const char *intf_mux2(u32 intf)
{
	if (intf & INTF_VGA)
		return "VGA";
	if (intf & INTF_AHD)
		return "AHD";
	if (intf & INTF_CVBS)
		return "CVBS";
	return " ";
}

static const char *sync_name(u32 s)
{
	return s < ARRAY_SIZE(vo_sync_name) ? vo_sync_name[s] : "";
}

static int vo_proc_show(struct seq_file *m, void *p)
{
	static const char *const uhd[] = {
		"3840*2160p 29.97 30Hz, 16:9", "3840*2160p 25Hz, 16:9",
		"3840*2160p 23.98 24Hz, 16:9",
		"4096*2160p 23.98 24Hz, 256:135",
	};
	int n, c, i;

	seq_printf(m, "[VO] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_puts(m, "----------------------------VO DEV ATTR------------------------------------\n");
	seq_puts(m, "DevId  DevEn  Mux1   Mux2   Mux3   InfSync       BkColor\n");
	for (n = 0; n < N_DEV; n++)
		seq_printf(m, "%-5d  %-5s  %-5s  %-5s  %-5s  %-12s  %-7x\n", n,
			   "Y", vo[n].pub[1] & INTF_HDMI ? "HDMI" : " ",
			   intf_mux2(vo[n].pub[1]),
			   vo[n].pub[1] & INTF_MIPI ? "MIPI" : " ",
			   sync_name(vo[n].pub[2]), vo[n].pub[0]);
	seq_puts(m, "----------------------------VO CSC ATTR------------------------------------\n");
	seq_puts(m, "Type  Luma  Saturation  Contrast  Hue\n");
	seq_printf(m, "%-4s  %-4d  %-10d  %-8d  %-3d\n", "HDMI", csc[0][0],
		   csc[0][1], csc[0][2], csc[0][3]);
	seq_printf(m, "%-4s  %-4d  %-10d  %-8d  %-3d\n", "VGA", csc[1][0],
		   csc[1][1], csc[1][2], csc[1][3]);
	seq_puts(m, "----------------------------VO IMAGE LAYER ATTR----------------------------\n");
	seq_puts(m, "DevId  ImgEn  ImgW  ImgH  DispX  DispY  DispW  DispH  Addr      Format    Effect\n");
	for (n = 0; n < N_DEV; n++) {
		u32 *a = vo[n].img;

		seq_printf(m, "%-5d  %-5s  %-4d  %-4d  %-5d  %-5d  %-5d  %-5d  %-8x  %-8s  %-6X\n",
			   n, vo[n].img_en ? "Y" : "N", a[2], a[3], a[4], a[5],
			   a[6], a[7], a[1], a[0] ? "ARGB8888" : "ARGB1555",
			   a[8]);
	}
	seq_puts(m, "----------------------------VO CURSOR LAYER ATTR---------------------------\n");
	seq_puts(m, "DevId  X     Y     Width  Height  Format    Effect\n");
	/* (the image layer's effect, as xm_vo.ko shows it) */
	for (n = 0; n < N_DEV; n++) {
		u32 *a = vo[n].cur_attr;

		seq_printf(m, "%-5d  %-4d  %-4d  %-5d  %-6d  %-8s  %-6X\n", n,
			   a[1], a[2], a[3], a[4],
			   a[0] ? "ARGB8888" : "ARGB1555", vo[n].img[8]);
	}
	seq_puts(m, "----------------------------VO VIDEO LAYER ATTR----------------------------\n");
	seq_puts(m, "DevId  ImgW  ImgH  DispX  DispY  DispW  DispH  Format\n");
	for (n = 0; n < N_DEV; n++) {
		u32 *a = vo[n].vl;

		seq_printf(m, "%-5d  %-4d  %-4d  %-5d  %-5d  %-5d  %-5d  %-6s\n",
			   n, a[0], a[1], a[2], a[3], a[4], a[5], "SP420");
	}
	seq_puts(m, "----------------------------VO CHN ATTR------------------------------------\n");
	seq_puts(m, "LayerId  ChnId  ChnEn  Show  X     Y     Width  Height  Format  Prior  Addr\n");
	for (n = 0; n < N_DEV; n++)
		for (c = 0; c < N_CHN; c++) {
			struct vo_chn *ch = &vo[n].chn[c];

			if (ch->alloc != 1)
				continue;
			seq_printf(m, "%-7d  %-5d  %-5s  %-4s  %-4d  %-4d  %-5d  %-6d  %-6s  %-5d  %-8x\n",
				   n, c, ch->en ? "Y" : "N",
				   ch->show ? "Y" : "N", ch->attr[1],
				   ch->attr[2], ch->attr[3], ch->attr[4],
				   "SP420", ch->attr[6], ch->buf[0].d.phys);
		}
	seq_puts(m, "----------------------------VO DEV INFO------------------------------------\n");
	seq_puts(m, "Dev  TotFrm    DupFrm\n");
	for (n = 0; n < N_DEV; n++)
		seq_printf(m, "%-3d  %-8d  %-8d\n", n, vo[n].tot_frm,
			   vo[n].dup_frm);
	seq_puts(m, "----------------------------VO CHN INFO------------------------------------\n");
	seq_puts(m, "Dev  Chn  RevcFrm   BufState\n");
	for (n = 0; n < N_DEV; n++)
		for (c = 0; c < N_CHN; c++) {
			struct vo_chn *ch = &vo[n].chn[c];

			if (ch->alloc == 1)
				seq_printf(m, "%-3d  %-3d  %-8d  %-2d  %-2d  %-2d\n",
					   n, c, vo[n].recv_frm[c],
					   ch->buf[0].state, ch->buf[1].state,
					   ch->buf[2].state);
		}
	seq_puts(m, "----------------------------VO WBC STATUS----------------------------------\n");
	seq_puts(m, "FrmTime  FrmRate  VBSucc  VBFail  SendCnt  LastAddr  NowAddr   NextAddr\n");
	seq_printf(m, "%-7d  %-7d  %-6d  %-6d  %-7d  %-8x  %-8x  %-8x\n",
		   wbc.frm_time,
		   wbc.frm_time ? ((wbc.frm_time >> 1) + 1000000) / wbc.frm_time : 0,
		   wbc.vb_succ, wbc.vb_fail, wbc.send_cnt, wbc.last_addr,
		   wbc.now_addr, wbc.next_addr);
	if (!hdmi)
		return 0;
	seq_puts(m, "--------------------------------------VO EDID INFO---------------------------------------\n");
	seq_puts(m, "/*00H:*/ ");
	for (i = 0; i < 256; i++) {
		seq_printf(m, "0x%02x,", edid.raw[i]);
		if (!((i + 1) & 0xf)) {
			seq_puts(m, "\n");
			if (i != 255)
				seq_printf(m, "/*%x0H:*/ ", (i >> 4) + 1);
		}
	}
	seq_puts(m, "--------------------------------------VO EDID VSDB---------------------------------------\n");
	if (edid.vsdb == 1) {
		seq_printf(m, "max_clk    %dMHz\n", edid.max_clk);
		for (i = 0; i < 4; i++)
			if (edid.uhd[i] >= 1 && edid.uhd[i] <= 4)
				seq_printf(m, "%s\n", uhd[edid.uhd[i] - 1]);
	}
	seq_puts(m, "----------------------------------VO EDID DETAIL TIMEING---------------------------------\n");
	for (i = 0; i < 4; i++)
		if (edid.pclk[i] > 30)
			seq_printf(m, "%d*%d  %d \n", edid.hact[i], edid.vact[i],
				   edid.pclk[i] / 100);
	seq_puts(m, "-------------------------------------VO EDID PLUG DETECT---------------------------------\n");
	if (edid.plug == 1)
		seq_puts(m, "hdmi plug in\n");
	else if (!edid.plug)
		seq_puts(m, "hdmi plug out\n");
	return 0;
}

static int vo_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, vo_proc_show, NULL);
}

static const struct file_operations vo_proc_fops = {
	.owner = THIS_MODULE,
	.open = vo_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init xm_vo_init(void)
{
	unsigned long flags;
	int ret;

	BUILD_BUG_ON(sizeof(struct vo_edid) != 588);
	BUILD_BUG_ON(sizeof(struct vb_buf) != 64);
	spin_lock_init(&vo_lock[0]);
	spin_lock_init(&vo_lock[1]);
	spin_lock_init(&wbc.lock);
	INIT_LIST_HEAD(&wbc.queue);
	init_waitqueue_head(&wbc.wq);
	proc_create("umap/vo", 0644, NULL, &vo_proc_fops);
	regs = ioremap(VO_BASE, VO_SIZE);
	crg = ioremap(CRG_BASE, 0x1000);
	mux = ioremap(MUX_BASE, 0x1000);
	if (!regs || !crg || !mux) {
		pr_err("VO: ioremap video in base failed!\n");
		ret = -ENOMEM;
		goto err_map;
	}
	ret = misc_register(&vo_misc);
	if (ret) {
		pr_err("VO: register vo device failed!\n");
		ret = -ENODEV;
		goto err_map;
	}
	ret = request_irq(IRQ_DEV0, vo_display_int, 0, "vo", (void *)0);
	if (ret) {
		pr_err("VO: VO_DEV0_IRQ request_irq failed!\n");
		goto err_misc;
	}
	ret = request_irq(IRQ_DEV1, vo_display_int, 0, "vo1", (void *)1);
	if (ret)
		goto err_irq0;
	ret = request_irq(IRQ_WBC, vo_wbc_int, 0, "wbc", NULL);
	if (ret)
		goto err_irq1;
	if (hdmi) {
		setup_timer(&hdmi_timer, hdmi_timer_fn, 0);
		/* the DDC and hot-plug pins */
		mux_w(0x500, 0x88);
		mux_w(0x504, 0x88);
		mux_w(0x508, 0x88);
		mux_w(0x50c, 0x88);
		ret = request_irq(IRQ_HDMI, vo_hdmi_int, 0, "hdmi", NULL);
		if (ret) {
			pr_err("VO: VO_DEV1_IRQ request_irq failed!\n");
			goto err_wbc;
		}
		W(0x4512c, 0x73);
		W(0x45130, 1);
		W(0x45300, 4);
		/* a sink already there: as on a hot-plug (under the IRQ's
		 * lock, so an unplug that came first stands)
		 */
		spin_lock_irqsave(&hdmi_lock, flags);
		if (R(0x45320) & 0x80) {
			edid.plug = 1;
			hdmi_step(0, jiffies + 50);
		}
		spin_unlock_irqrestore(&hdmi_lock, flags);
	}
	return 0;

err_wbc:
	free_irq(IRQ_WBC, NULL);
err_irq1:
	free_irq(IRQ_DEV1, (void *)1);
err_irq0:
	pr_err("VO: VO_DEV1_IRQ request_irq failed!\n");
	free_irq(IRQ_DEV0, (void *)0);
err_misc:
	misc_deregister(&vo_misc);
err_map:
	if (mux)
		iounmap(mux);
	if (crg)
		iounmap(crg);
	if (regs)
		iounmap(regs);
	remove_proc_entry("umap/vo", NULL);
	return ret;
}

static void __exit xm_vo_exit(void)
{
	int i;

	misc_deregister(&vo_misc);
	free_irq(IRQ_DEV0, (void *)0);
	free_irq(IRQ_DEV1, (void *)1);
	free_irq(IRQ_WBC, NULL);
	if (hdmi) {
		free_irq(IRQ_HDMI, NULL);
		del_timer_sync(&hdmi_timer);
	}
	for (i = 0; i < N_DEV; i++)
		layer_free(&vo[i]);
	iounmap(mux);
	iounmap(crg);
	iounmap(regs);
	remove_proc_entry("umap/vo", NULL);
}

module_init(xm_vo_init);
module_exit(xm_vo_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D DVR video output (open xm_vo)");
