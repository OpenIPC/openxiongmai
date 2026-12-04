// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_vpss: the XM8521DV200 DVR's video processing (/dev/vpss), a
 * drop-in replacement for its xm_vpss.ko (built as open_vpss.ko).
 *
 * The VPSS at 0x33000000 (1 MiB, IRQ 65) is a memory-to-memory engine: one
 * input picture in, up to four scaled, cropped and mirrored outputs (with
 * 3D noise reduction through vpss_isp.ko, and up to 12 lines and 16 windows
 * per output drawn by xm_rgn.ko through vpss_set_grp_line() and
 * vpss_set_chn_win()). A kernel thread takes the pictures VI hands to VB
 * list 1 (bound to VPSS, id 8, dev = the group), works out a register image
 * for the group, writes it (vpss_update_regs()), starts the engine and
 * waits for it, and hands each output to what its channel is bound to: VO
 * (id 15), a queue user space reads (when the channel has a depth), or the
 * bound module's VB list (7 VENC, 8 VPSS, 17 var; else the free list). A
 * channel takes the pictures its frame-rate control keeps (the same masks
 * as VI's). Channel 0 may take the input itself when nothing changes it.
 * Pictures are only taken while /dev/vpss is open.
 *
 * 64 groups of 4 channels. Output formats: 0 SP420 (any channel), 1 COMP2
 * (channel 2), 2 COMP8 (channel 0), 3 RGB888 (channel 3).
 *
 * ioctls (a 4-byte group, or a 128-byte record {word 0 group, 1 chn, 2
 * timeout, 4.. the values}):
 *   0x5000      forget every group           0x40045008/9  start / stop
 *   0x40805001  create a group (attribute: 28 words, w, h, then
 *               vpss_isp.ko's; its 3D on at word 6)
 *   0x40805002  the group's attribute; 0xc0805003 the same, record back
 *   0x40805004  a channel's attribute {format, w, h, src fps, dst fps,
 *               mirror, flip}; 0xc0805005 the same, record back
 *   0x40805006/7  channel on / off
 *   0x4080500a  bind {id, dev, chn} (depth must be 0)
 *   0x4080500b  the group crop {en, x, y, w, h}
 *   0x4080500c  the channel crop {en, x, y, w, h}
 *   0x4080500d  the channel's queue depth (drops what is queued)
 *   0x4080500e  a queued picture, waiting timeout ms (a copy in a free VB
 *               buffer when the channel is bound)
 *   0x4080500f  a picture back (word 14; checked here to be a VB buffer)
 *   0x420c5010  debug: {group, on, count, offsets[64], values[64]}, written
 *               to the registers after each image
 * /proc/umap/vpss shows the settings and counters as theirs does.
 *
 * The group's words keep the vendor's layout (G_* below): the register
 * image the thread works out sits in them from word 790 (IMG), and the
 * channels' image words are interleaved four apart.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <asm/cacheflush.h>

int vb_get_buf(u32 list, u32 size, void **buf, int ms);
int vb_put_buf(u32 list, void *buf);
void *vb_find_buf(u32 addr);
int vo_get_buf(u32 dev, u32 chn, void **buf);
int vo_put_buf(u32 dev, u32 chn, void *buf, int show);
void clk_get_pts(u64 *pts);
int vpss_isp_init(void __iomem *base);
int vpss_isp_set_attr(u32 grp, int w, int h, const void *attr);
int vpss_isp_set_val(u32 grp, int w, int h);
int vpss_isp_post_deal(void);

#define VPSS_BASE 0x33000000
#define VPSS_SIZE 0x100000
#define VPSS_IRQ 65
#define N_GRP 64
#define N_CHN 4
#define N_LINE 12
#define N_WIN 16
#define MAX_FPS 30
#define BIND_VO 15
#define BIND_VPSS 8
#define BIND_VENC 7
#define VB_ERESTART (-512)

enum { PIX_SP420, PIX_COMP2, PIX_COMP8, PIX_RGB888 };

/* registers, as words */
#define R_START (0x20 / 4)
#define R_INT (0x44 / 4)
#define R_ERR0 (0x3044 / 4)
#define R_ERR1 (0x10044 / 4)
#define R_OVERR0 (0x35004 / 4)
#define R_OVERR1 (0x3502c / 4)
#define R_AXI (0x3f01c / 4)
#define R_CLK (0x80000 / 4)
#define R_AXI_IDLE 0x58000

/* the media modules' frame buffer (the XM8521DV200 vb.ko's descriptor) */
struct vb_buf {
	struct list_head list;
	u32 all[2];
	u32 phys, size;
	u32 stride, width, height;
	u32 pix;
	u32 ref, w11;
	u64 pts;
	u32 bind_id, bind_dev, bind_chn;
	u32 w17;
};

/*
 * A group's words. G_* are group words, C_* a channel's (add 160 * chn),
 * I_* the register image's (add IMG); the image's channel fields take
 * four words, one per channel (add chn).
 */
#define GRP_WORDS 1668
#define G_CREATED 0
#define G_START 1
#define G_NEW 2 /* set by start, cleared by each picture */
#define G_ATTR 9 /* 28 words: w, h, then vpss_isp.ko's 26 */
#define G_W 9
#define G_H 10
#define G_YCNR 11
#define G_SP 13
#define G_3DNR 15
#define G_RECV 38
#define G_FMT 39
#define G_TIMEOUT 40
#define G_DECERR 41
#define G_SRCS 42
#define G_SRCW 43
#define G_SRCH 44
#define G_TIME 46 /* u64 */
#define G_CROP 48 /* en, x, y, w, h */
#define G_LINE 53 /* 12 x 8 words: en, then the line */
#define G_CHN 150
#define C_STRIDE 160
#define C_EN 150
#define C_ATTR 151 /* format, w, h, src fps, dst fps, mirror, flip */
#define C_PIX 151
#define C_W 152
#define C_H 153
#define C_SRC_FPS 154
#define C_DST_FPS 155
#define C_MIRROR 156
#define C_FLIP 157
#define C_LAST_T 158 /* u64 */
#define C_LAST_N 160
#define C_FPS 161
#define C_SEND 162
#define C_VB_OK 163
#define C_VB_FAIL 164
#define C_CROP 166 /* en, x, y, w, h */
#define C_WIN 171 /* 16 x 8 words */
#define C_BIND 300 /* id, dev, chn */
#define C_DEPTH 303
#define G_DEBUG 1536 /* grp, on, count, off[64], val[64] */
#define IMG 790
#define IMG_WORDS 746

#define I(n) (IMG + (n))

/* the queue and wait of each channel, beside the words */
struct vpss_grp {
	u32 w[GRP_WORDS];
	struct mutex lock;
	struct list_head q[N_CHN];
	u32 qn[N_CHN];
	wait_queue_head_t wq[N_CHN];
};

static void __iomem *regs;
static struct vpss_grp *grps;
static atomic_t open_count = ATOMIC_INIT(0);
static DECLARE_WAIT_QUEUE_HEAD(vpss_wq);
static struct task_struct *thread;
/* the worker's frame against a reset of the groups and the ISP's
 * references */
static DEFINE_MUTEX(run_lock);
static u32 frc[MAX_FPS][MAX_FPS];

#define RW(n) (((u32 __iomem *)regs) + (n))

static u32 rd(u32 word)
{
	return readl(RW(word));
}

static void wr(u32 word, u32 v)
{
	writel(v, RW(word));
}

/* the frame-rate masks: VI's (see xm_dvr_vi) */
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

static bool frc_keep(u32 s, u32 n, u32 count)
{
	if (s < 1 || s > MAX_FPS || n < 1 || n > MAX_FPS)
		return false;
	return frc[s - 1][n - 1] & (1u << (count % s));
}

static u32 gcd(u32 a, u32 b)
{
	while (b) {
		u32 t = a % b;

		a = b;
		b = t;
	}
	return a;
}

static u32 bind_list(u32 id)
{
	switch (id) {
	case BIND_VPSS:
		return 1;
	case BIND_VENC:
		return 2;
	case 17:
		return 3;
	default:
		return 0;
	}
}

static u32 ddr(u32 phys)
{
	return phys + 0x80000000u;
}

/*
 * The input scaler's step for in to out columns (or lines): out over its
 * common divisor with in, made up to 1024ths; past 1024 the widths are
 * taken to multiples of 4 first. v: step, in step, half step, reciprocal.
 */
static void step_in(u32 in, u32 out, u32 *v)
{
	u32 g, d, n, f;

	if (in == out) {
		v[0] = v[1] = v[2] = 1024;
		v[3] = 256;
		return;
	}
	g = gcd(out, in % out);
	if (in % out == 0)
		g = out;
	d = out / g;
	n = in / g;
	if (d > 1024) {
		u32 o4 = ALIGN(out, 4);

		in &= ~3u;
		g = in % o4 ? gcd(o4, in % o4) : o4;
		d = o4 / g;
		n = in / g;
	}
	f = 1024 / d;
	v[0] = d * f;
	v[1] = n * f;
	v[2] = (v[0] + 1) >> 1;
	v[3] = (v[2] + 0x40000) / v[0];
}

/* the output scaler's: v = d, n, n / d, n % d, reciprocal, fits */
static void step_out(u32 in, u32 out, u32 *v)
{
	u32 g, d, n, rc;

	g = in % out ? gcd(out, in % out) : out;
	d = out / g;
	n = in / g;
	if (n <= 1024) {
		u32 f = 1024 / n;

		n *= f;
		d *= f;
		if (n < 1024) {
			n *= 2;
			d *= 2;
		}
	}
	rc = ((d >> 1) + 0x40000) / d;
	v[0] = d;
	v[1] = n;
	v[2] = n / d;
	v[3] = n % d;
	v[4] = rc;
	v[5] = d * rc <= 0x40000;
}

/* write a group's register image (theirs' vpss_update_regs) */
static void update_regs(const u32 *im)
{
	int c, k;

	wr(64512, im[0]);
	wr(0, im[4]);
	wr(1, im[5]);
	wr(2, im[6]);
	wr(3, im[7]);
	wr(4, im[8]);
	wr(5, im[9]);
	wr(9, im[11]);
	wr(16, im[12]);
	wr(3087, im[34]);
	wr(16399, im[34]);
	wr(64512, im[0]);
	wr(3072, 0);
	wr(3089, 0);
	wr(16401, 0);
	if (im[0]) {
		/* a compressed input */
		wr(3072, im[33]);
		for (k = 0; k < 5; k++)
			wr(3092 + k, im[35 + k]);
	} else {
		wr(1024, im[13]);
		wr(1026, im[14]);
		wr(1027, im[15]);
		wr(1028, im[16]);
		wr(1030, im[17]);
		wr(1031, im[18]);
		wr(1032, im[19]);
		wr(1040, im[20]);
		for (k = 0; k < 12; k++)
			wr(2048 + k, im[21 + k]);
	}
	for (k = 0; k < 4; k++)
		wr(20480 + k, im[40 + k]);
	for (k = 0; k < 7; k++)
		wr(23552 + k, im[154 + k]);
	for (k = 0; k < 3; k++)
		wr(23563 + k, im[161 + k]);
	/* the lines */
	wr(22530, 0);
	wr(22528, im[44]);
	wr(22529, im[45]);
	for (k = 0; k < im[45] && k < N_LINE; k++) {
		int f;

		for (f = 0; f < 9; f++)
			wr(22532 + 12 * k + f, im[46 + 12 * f + k]);
	}
	wr(22530, 1);
	wr(64513, im[1]);

	for (c = 0; c < N_CHN; c++) {
		static const u16 sc_reg[] = { 24577, 24578, 24579, 24580,
					      24581, 24582, 24583, 24584,
					      24585, 24586, 24587, 24588,
					      24576, 24589, 24591 };
		static const u16 sc_img[] = { 168, 172, 176, 180, 184,
					      188, 192, 196, 200, 204,
					      208, 212, 164, 216, 220 };
		static const u16 st_reg[] = { 49160, 49161, 49162, 49163,
					      49164, 49166, 49173, 49152,
					      49156, 49184, 49188, 49174,
					      49175 };
		static const u16 st_img[] = { 240, 244, 248, 252, 264, 272,
					      276, 284, 288, 296, 300, 308,
					      312 };
		u32 o = 2048 * c, mode = im[268 + c], mask = 0, bits = 0;

		wr(49165 + o, 0);
		if (c == 0)
			wr(50192, 0);
		else if (c == 2)
			wr(54272, 0);
		if (!mode) {
			wr(32768 + 1024 * c, 0);
			wr(32769 + 1024 * c, 0xffffffff);
			wr(32770 + 1024 * c, 0);
			wr(32771 + 1024 * c, 0xffffffff);
			continue;
		}
		for (k = 0; k < ARRAY_SIZE(sc_reg); k++)
			wr(sc_reg[k] + 16 * c, im[sc_img[k] + c]);
		for (k = 0; k < 4; k++)
			wr(32768 + 1024 * c + k, im[224 + 4 * k + c]);
		if (mode == 1) {
			wr(49165 + o, 1);
			for (k = 0; k < ARRAY_SIZE(st_reg); k++)
				wr(st_reg[k] + o, im[st_img[k] + c]);
			if (c == 3) {
				/* RGB888's third plane */
				wr(49208 + o, im[256 + 3]);
				wr(49209 + o, im[260 + 3]);
				wr(49200 + o, im[292 + 3]);
				wr(49204 + o, im[304 + 3]);
				wr(49210 + o, im[316 + 3]);
				wr(49180 + o, im[280 + 3]);
			}
		}
		if (mode == 2) {
			/* channel 0's COMP8 */
			for (k = 0; k < 7; k++)
				wr(50176 + k, im[347 + k]);
			for (k = 0; k < 3; k++)
				wr(50184 + k, im[354 + k]);
			for (k = 0; k < 3; k++)
				wr(50188 + k, im[357 + k]);
			wr(50192, im[360]);
			wr(50193, im[361]);
		}
		if (mode == 3) {
			/* channel 2's COMP2 */
			wr(54272, im[320]);
			wr(54273, im[321]);
			wr(54284, im[322]);
			for (k = 0; k < 21; k++)
				wr(54295 + k, im[323 + k]);
			wr(54320, im[344]);
			wr(54322, im[345]);
			wr(54328, im[346]);
		}
		/* the windows */
		for (k = 0; k < N_WIN; k++) {
			u32 b = 362 + 16 * c + k;

			if (!im[b])
				continue;
			mask |= 1u << k;
			bits |= im[b + 64] << k;
			wr(37904 + 1024 * c + 4 * k, im[b + 128]);
			wr(37905 + 1024 * c + 4 * k, im[b + 192]);
			wr(37906 + 1024 * c + 4 * k, im[b + 256]);
			wr(37907 + 1024 * c + 4 * k, im[b + 320]);
		}
		wr(37888 + 1024 * c, mask);
		wr(37889 + 1024 * c, bits);
	}
	wr(6, 1);
}

/* a picture not handed on */
static void pic_drop(struct vb_buf *b)
{
	b->bind_id = b->bind_dev = b->bind_chn = 0;
	vb_put_buf(0, b);
}

/* an output not handed on: back to where it came from */
static void out_drop(u32 *G, int c, struct vb_buf *b)
{
	if (G[C_BIND + C_STRIDE * c] == BIND_VO)
		vo_put_buf(G[C_BIND + 1 + C_STRIDE * c],
			   G[C_BIND + 2 + C_STRIDE * c], b, 0);
	else
		vb_put_buf(0, b);
}

static void queue_flush(struct vpss_grp *gp, int c)
{
	struct vb_buf *b, *t;

	list_for_each_entry_safe (b, t, &gp->q[c], list) {
		list_del(&b->list);
		vb_put_buf(bind_list(b->bind_id), b);
	}
	gp->qn[c] = 0;
}

/* the input's set-up in the image; false: it cannot be scaled */
static bool image_input(u32 *G, int g, struct vb_buf *in, u32 ow, u32 oh)
{
	u32 v[4];

	G[I(4)] = ow + 256;
	G[I(34)] = 10 * (ow + 256);
	G[I(7)] = ow;
	G[I(9)] = oh;
	G[I(5)] = oh + 32;
	G[I(10)] = 1;
	G[I(11)] = 1;
	G[I(12)] = 1;
	if (!in->pix) {
		G[I(0)] = 0;
		G[I(13)] = ddr(in->phys);
		G[I(14)] = in->stride;
		G[I(15)] = in->stride;
		G[I(16)] = ddr(in->phys) + in->stride * in->height;
		G[I(17)] = in->stride;
		G[I(18)] = in->stride;
		G[I(19)] = in->height;
		G[I(20)] = 1;
		step_in(in->width, ow, v);
		memcpy(&G[I(21)], v, sizeof(v));
		step_in(in->height, oh, v);
		memcpy(&G[I(25)], v, sizeof(v));
		G[I(29)] = 0;
		G[I(30)] = 0;
		G[I(31)] = in->width;
		G[I(32)] = 1;
		G[I(154)] = G[I(155)] = G[I(156)] = 1024;
		G[I(157)] = 256;
		G[I(158)] = 0;
		G[I(159)] = ow;
		G[I(160)] = 1;
		G[I(161)] = 40;
		G[I(162)] = ow - 1;
		G[I(163)] = 16;
		return true;
	}
	/* a compressed input: only its width scales, by less than 4 */
	if (ow >= 4 * in->width || in->height != oh) {
		printk("vpss %d grp up error [%d, %d]->[%d, %d]\n", g,
		       in->width, in->height, ow, oh);
		return false;
	}
	step_in(in->width, ow, v);
	memcpy(&G[I(154)], v, sizeof(v));
	G[I(158)] = 0;
	G[I(159)] = in->width;
	G[I(160)] = 1;
	G[I(161)] = 40;
	G[I(162)] = ow - 1;
	G[I(163)] = 16;
	G[I(0)] = 1;
	G[I(33)] = 1;
	G[I(35)] = 128;
	G[I(36)] = ddr(in->phys + 0x20) >> 4;
	G[I(37)] = ddr(in->phys + 0x20 + in->stride * in->height) >> 4;
	G[I(38)] = ddr(in->phys) >> 4;
	G[I(39)] = ddr(in->phys + 0x10) >> 4;
	return true;
}

/* the lines (xm_rgn's) */
static void image_lines(u32 *G)
{
	int i, n = 0;

	G[I(40)] = 0;
	G[I(41)] = G[I(7)];
	G[I(42)] = 0;
	G[I(43)] = G[I(9)];
	G[I(45)] = 0;
	for (i = 0; i < N_LINE; i++) {
		const u32 *l = &G[G_LINE + 8 * i];

		if (!l[0])
			continue;
		G[I(46) + n] = l[3];
		G[I(130) + n] = l[1];
		G[I(142) + n] = l[2];
		G[I(58) + n] = l[4];
		G[I(70) + n] = l[5];
		G[I(82) + n] = l[6];
		G[I(94) + n] = (l[7] >> 16) & 0xff;
		G[I(106) + n] = (l[7] >> 8) & 0xff;
		G[I(118) + n] = l[7] & 0xff;
		G[I(45)] = ++n;
	}
	G[I(44)] = n != 0;
}

/*
 * Channel c's output in the image. b: its buffer; w, h: its size before
 * the crop, stride; ysz, csz, vsz: its planes. False: it cannot be made.
 */
static bool image_chn(u32 *G, int g, int c, struct vb_buf *b, u32 ow, u32 oh,
		      u32 w, u32 h, u32 stride, u32 ysz, u32 csz, u32 vsz)
{
	u32 *C = &G[C_STRIDE * c];
	u32 v[6], cw = C[C_W], ch = C[C_H], x0 = 0, y0 = 0, pix = C[C_PIX];
	u32 p = ddr(b->phys);
	int k;

	/* across */
	if (cw == ow) {
		G[I(192) + c] = 1024;
		G[I(196) + c] = 1024;
		G[I(200) + c] = 1;
		G[I(204) + c] = 0;
		G[I(208) + c] = 256;
		G[I(212) + c] = 1;
	} else if (ow < 16 * cw) {
		G[I(216) + c] = 0;
		step_out(ow, cw, v);
		for (k = 0; k < 6; k++)
			G[I(192) + 4 * k + c] = v[k];
	} else {
		printk("vpss grp%d chn%d too small %d -> %d\n", g, c, ow, cw);
		return false;
	}
	/* down: by up to 15, a pre-scale of 2 or 4 past 4 */
	if (ch == oh) {
		G[I(168) + c] = 1024;
		G[I(172) + c] = 1024;
		G[I(176) + c] = 1;
		G[I(180) + c] = 0;
		G[I(184) + c] = 256;
		G[I(188) + c] = 1;
	} else if (oh < 16 * ch) {
		if (oh >= 8 * ch) {
			ch *= 4;
			G[I(220) + c] = 3;
		} else if (oh >= 4 * ch) {
			ch *= 2;
			G[I(220) + c] = 1;
		} else {
			G[I(220) + c] = 0;
		}
		step_out(oh, ch, v);
		for (k = 0; k < 6; k++)
			G[I(168) + 4 * k + c] = v[k];
	} else {
		printk("vpss grp%d chn%d too small %d -> %d\n", g, c, oh, ch);
		return false;
	}
	G[I(164) + c] = 1;
	if (C[C_CROP]) {
		x0 = C[C_CROP + 1];
		y0 = C[C_CROP + 2];
	}
	G[I(224) + c] = x0;
	G[I(228) + c] = x0 + w;
	G[I(232) + c] = y0;
	G[I(236) + c] = y0 + h;
	/* the windows (xm_rgn's) */
	for (k = 0; k < N_WIN; k++) {
		const u32 *wn = &C[C_WIN + 8 * k];
		u32 b16 = 362 + 16 * c + k;

		G[I(b16)] = wn[0];
		G[I(b16 + 64)] = wn[6];
		G[I(b16 + 128)] = wn[1] | wn[2] << 16;
		G[I(b16 + 192)] = (wn[1] + wn[3]) | (wn[2] + wn[4]) << 16;
		G[I(b16 + 256)] = wn[5];
		G[I(b16 + 320)] = wn[7];
	}
	G[I(272) + c] = 0;
	G[I(276) + c] = 1;
	G[I(280) + c] = 2;
	for (k = 0; k < 6; k++)
		G[I(240) + 4 * k + c] = stride;
	G[I(264) + c] = 4 * C[C_MIRROR] | 2 * C[C_FLIP] | C[C_MIRROR];

	if (pix == PIX_SP420 || pix == PIX_RGB888) {
		G[I(284) + c] = p;
		G[I(288) + c] = p + ysz;
		G[I(296) + c] = p - w + ysz;
		G[I(300) + c] = p - w + ysz + csz;
		G[I(308) + c] = ysz;
		G[I(312) + c] = csz;
		if (pix == PIX_RGB888) {
			G[I(292) + c] = p + ysz + csz;
			G[I(304) + c] = p - w + ysz + csz + vsz;
			G[I(316) + c] = vsz;
			G[I(280) + c] = 0;
		}
		G[I(268) + c] = 1;
	} else if (pix == PIX_COMP2 && c == 2) {
		u32 q = b->phys + 0x80000020u;

		G[I(320)] = 3;
		G[I(1)] |= 2;
		G[I(270)] = 3;
		G[I(323)] = 128;
		G[I(327)] = 128;
		G[I(326)] = p >> 4;
		G[I(330)] = (p + 0x10) >> 4;
		G[I(324)] = q >> 4;
		G[I(325)] = (q + ysz) >> 4;
		G[I(328)] = (q + ysz) >> 4;
		G[I(329)] = (q + ysz + csz) >> 4;
		G[I(230)] = x0 + stride;
		G[I(331)] = 1;
		G[I(332)] = 1;
		G[I(333)] = 1;
		G[I(334)] = 1024;
		G[I(335)] = 512;
		G[I(336)] = 1024;
		G[I(337)] = 205;
		G[I(338)] = 1024;
		G[I(339)] = 146;
		G[I(340)] = 146;
		G[I(341)] = 146;
		G[I(342)] = 0x05010201;
		G[I(343)] = 0x07070701;
	} else if (pix == PIX_COMP8 && c == 0) {
		u32 hb = (h + 15) >> 4;

		G[I(268)] = 2;
		G[I(1)] |= 1;
		G[I(347)] = 8;
		G[I(348)] = stride >> 3;
		G[I(349)] = 8;
		G[I(350)] = stride >> 4;
		G[I(351)] = (p + (hb << 9)) >> 4;
		G[I(352)] = ysz >> 4;
		G[I(353)] = p >> 4;
		G[I(354)] = (p + (hb << 9) + ysz) >> 4;
		G[I(355)] = csz >> 4;
		G[I(356)] = (p + (hb << 8)) >> 4;
		G[I(357)] = (p + (hb << 9) + ysz + csz) >> 4;
		G[I(358)] = vsz >> 4;
		G[I(359)] = (p + 384 * hb) >> 4;
		G[I(360)] = 1;
		G[I(361)] = 7;
		G[I(228)] = x0 + stride;
		G[I(236)] = y0 + 16 * hb;
	}
	return true;
}

/* hand channel c's output on */
static void out_send(struct vpss_grp *gp, int c, struct vb_buf *b, u64 now)
{
	u32 *G = gp->w, *C = &G[C_STRIDE * c];
	u64 last;

	b->bind_id = C[C_BIND];
	b->bind_dev = C[C_BIND + 1];
	b->bind_chn = C[C_BIND + 2];
	if (C[C_BIND] == BIND_VO) {
		vo_put_buf(C[C_BIND + 1], C[C_BIND + 2], b, 1);
	} else if (C[C_DEPTH]) {
		list_add_tail(&b->list, &gp->q[c]);
		if (++gp->qn[c] > C[C_DEPTH]) {
			struct vb_buf *o = list_first_entry(&gp->q[c],
							    struct vb_buf, list);

			list_del(&o->list);
			gp->qn[c]--;
			vb_put_buf(bind_list(o->bind_id), o);
		}
		wake_up_interruptible(&gp->wq[c]);
	} else {
		vb_put_buf(bind_list(C[C_BIND]), b);
	}
	C[C_SEND]++;
	last = (u64)C[C_LAST_T + 1] << 32 | C[C_LAST_T];
	if (now - last > 3999999) {
		C[C_LAST_T] = (u32)now;
		C[C_LAST_T + 1] = (u32)(now >> 32);
		C[C_FPS] = (C[C_SEND] - C[C_LAST_N] + 2) >> 2;
		C[C_LAST_N] = C[C_SEND];
	}
}

/* one input picture through group g; true: the input became an output */
static bool vpss_run(int g, struct vb_buf *in)
{
	struct vpss_grp *gp = &grps[g];
	u32 *G = gp->w;
	struct vb_buf *out[N_CHN] = { NULL };
	u32 ow, oh, mask = 0;
	bool passed = false;
	u64 t0, t1;
	long left;
	int c;

	ow = max(max(max(in->width, G[C_W]), max(G[C_W + 160], G[C_W + 320])),
		 G[C_W + 480]);
	oh = max(max(max(in->height, G[C_H]), max(G[C_H + 160], G[C_H + 320])),
		 G[C_H + 480]);
	if (G[G_3DNR]) {
		ow = ALIGN(ow, 4);
		oh = ALIGN(oh, 4);
	}
	memset(&G[IMG], 0, IMG_WORDS * 4);
	if (!image_input(G, g, in, ow, oh))
		return false;
	image_lines(G);
	G[I(1)] = 0;

	for (c = 0; c < N_CHN; c++) {
		u32 *C = &G[C_STRIDE * c];
		u32 w = C[C_CROP] ? C[C_CROP + 3] : C[C_W];
		u32 h = C[C_CROP] ? C[C_CROP + 4] : C[C_H];
		u32 bind = C[C_BIND], stride, ysz, csz, vsz = 0, total;
		void *nb = NULL;

		G[I(268) + c] = 0;
		if (bind == BIND_VO || bind == BIND_VPSS)
			stride = ALIGN(w, 16);
		else if (bind == BIND_VENC)
			stride = ALIGN(w, 32);
		else
			stride = ALIGN(w, 2);
		switch (C[C_PIX]) {
		case PIX_SP420:
			ysz = h * stride;
			csz = ysz >> 1;
			total = ysz + csz;
			break;
		case PIX_COMP2:
			stride = ALIGN(w, 4);
			ysz = h * stride;
			csz = ysz >> 1;
			total = ysz + csz + 32;
			break;
		case PIX_COMP8:
			stride = ALIGN(w, 16);
			ysz = h * stride;
			csz = vsz = ysz >> 2;
			total = ysz + 2 * csz + (((h + 15) >> 4) << 9);
			break;
		case PIX_RGB888:
			ysz = csz = vsz = h * stride;
			total = 3 * ysz;
			break;
		default:
			printk("vpss: error format %d\n", C[C_PIX]);
			continue;
		}
		if (!C[C_EN] ||
		    !frc_keep(C[C_SRC_FPS], C[C_DST_FPS], G[G_RECV])) {
			/* theirs counts it in the work to do all the same */
			mask |= 1u << c;
			continue;
		}
		if (bind == BIND_VO) {
			if (vo_get_buf(C[C_BIND + 1], C[C_BIND + 2], &nb)) {
				C[C_VB_FAIL]++;
				continue;
			}
			C[C_VB_OK]++;
			if (total > ((struct vb_buf *)nb)->size) {
				vo_put_buf(C[C_BIND + 1], C[C_BIND + 2], nb, 0);
				continue;
			}
		} else {
			/* nothing to change: channel 0 takes the input */
			if (c == 0 && !G[G_CROP] && !C[C_CROP] && !G[G_3DNR] &&
			    C[C_W] == in->width && C[C_H] == in->height &&
			    !in->pix && !C[C_PIX] && !passed) {
				out[0] = in;
				passed = true;
				continue;
			}
			if (vb_get_buf(0, total, &nb, 0)) {
				C[C_VB_FAIL]++;
				continue;
			}
			C[C_VB_OK]++;
			((struct vb_buf *)nb)->stride = stride;
			((struct vb_buf *)nb)->width = w;
			((struct vb_buf *)nb)->height = h;
			((struct vb_buf *)nb)->pix = C[C_PIX];
		}
		if (!image_chn(G, g, c, nb, ow, oh, w, h, stride, ysz, csz,
			       vsz)) {
			/* theirs would hand the buffer on unwritten */
			out_drop(G, c, nb);
			continue;
		}
		out[c] = nb;
		mask |= 1u << c;
	}

	if (mask) {
		if (rd(R_AXI) != R_AXI_IDLE)
			printk("AXI_STATE ERROR %x\n", rd(R_AXI));
		wr(R_CLK + 2, 0);
		udelay(100);
		wr(R_CLK + 2, 3);
		udelay(100);
		vpss_isp_set_val(g, max(ow, in->stride), oh);
		update_regs(&G[IMG]);
		if (G[G_DEBUG + 1]) {
			u32 n = min_t(u32, G[G_DEBUG + 2], 64), k;

			for (k = 0; k < n; k++)
				writel(G[G_DEBUG + 67 + k],
				       regs + (G[G_DEBUG + 3 + k] &
					       (VPSS_SIZE - 4)));
		}
		wr(R_START, 1);
		G[G_NEW] = 0;
		clk_get_pts(&t0);
		left = wait_event_interruptible_timeout(vpss_wq, !rd(R_START),
							20);
		if (!left && rd(R_START)) {
			G[G_TIMEOUT]++;
			goto drop_all;
		}
		if (rd(R_AXI) != R_AXI_IDLE)
			printk("%x != 0x58000", rd(R_AXI));
		clk_get_pts(&t1);
		G[G_TIME] = (u32)(t1 - t0);
		G[G_TIME + 1] = (u32)((t1 - t0) >> 32);
		vpss_isp_post_deal();
		if ((rd(R_ERR0) != 1 && rd(R_ERR0)) ||
		    (rd(R_ERR1) != 1 && rd(R_ERR1))) {
			G[G_DECERR]++;
			goto drop_all;
		}
	}

	clk_get_pts(&t0);
	for (c = 0; c < N_CHN; c++) {
		if (!out[c])
			continue;
		if (c == 2 && G[C_PIX + 320] == PIX_COMP2 &&
		    (rd(R_OVERR0) || rd(R_OVERR1)))
			printk("vpss: overr\n");
		out[c]->pts = in->pts;
		out_send(gp, c, out[c], t0);
	}
	return passed;

drop_all:
	for (c = 0; c < N_CHN; c++) {
		if (!out[c])
			continue;
		if (out[c] == in)
			passed = false;
		else
			out_drop(G, c, out[c]);
	}
	return passed;
}

static int vpss_thread_fn(void *data)
{
	while (!kthread_should_stop()) {
		void *p = NULL;
		struct vb_buf *in;
		u32 *G;
		int g;

		if (!atomic_read(&open_count) || vb_get_buf(1, 0, &p, 0)) {
			schedule_timeout_interruptible(1);
			continue;
		}
		in = p;
		mutex_lock(&run_lock);
		g = in->bind_dev;
		if (in->bind_id != BIND_VPSS || g < 0 || g >= N_GRP) {
			pic_drop(in);
			mutex_unlock(&run_lock);
			continue;
		}
		G = grps[g].w;
		G[G_RECV]++;
		G[G_FMT] = in->pix;
		G[G_SRCS] = in->stride;
		G[G_SRCW] = in->width;
		G[G_SRCH] = in->height;
		if (!G[G_CREATED] || !G[G_START] ||
		    G[G_W] * G[G_H] < in->stride * in->height) {
			pic_drop(in);
			mutex_unlock(&run_lock);
			continue;
		}
		mutex_lock(&grps[g].lock);
		if (!vpss_run(g, in))
			pic_drop(in);
		mutex_unlock(&grps[g].lock);
		mutex_unlock(&run_lock);
	}
	return 0;
}

static irqreturn_t vpss_int(int irq, void *dev)
{
	int handled = 0;

	if (rd(R_INT)) {
		wr(R_INT, 0);
		handled = 1;
	}
	wake_up_interruptible(&vpss_wq);
	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static void vpss_info_init(void)
{
	int g, c;

	wr(R_CLK, 1);
	wr(R_CLK + 1, 31);
	wr(R_CLK + 2, 0);
	udelay(100);
	wr(R_CLK + 2, 1);
	udelay(100);
	for (g = 0; g < N_GRP; g++) {
		struct vpss_grp *gp = &grps[g];

		for (c = 0; c < N_CHN; c++)
			if (gp->q[c].next)
				queue_flush(gp, c);
		memset(gp->w, 0, sizeof(gp->w));
		for (c = 0; c < N_CHN; c++) {
			INIT_LIST_HEAD(&gp->q[c]);
			gp->qn[c] = 0;
		}
	}
	vpss_isp_init(regs);
}

static bool grp_ok(u32 g)
{
	if (g < N_GRP && grps[g].w[G_CREATED])
		return true;
	pr_err("vpss: group %d is not create", g);
	return false;
}

int vpss_set_grp_line(u32 g, u32 i, const u32 *line)
{
	if (!grp_ok(g) || i >= N_LINE)
		return -1;
	mutex_lock(&grps[g].lock);
	memcpy(&grps[g].w[G_LINE + 8 * i], line, 32);
	mutex_unlock(&grps[g].lock);
	return 0;
}
EXPORT_SYMBOL(vpss_set_grp_line);

int vpss_set_chn_win(u32 g, u32 c, u32 i, const u32 *win)
{
	if (!grp_ok(g) || c >= N_CHN || i >= N_WIN)
		return -1;
	mutex_lock(&grps[g].lock);
	memcpy(&grps[g].w[C_WIN + C_STRIDE * c + 8 * i], win, 32);
	mutex_unlock(&grps[g].lock);
	return 0;
}
EXPORT_SYMBOL(vpss_set_chn_win);

static int vpss_set_grp_attr(u32 g, const u32 *a)
{
	if (!grp_ok(g))
		return -1;
	mutex_lock(&grps[g].lock);
	memcpy(&grps[g].w[G_ATTR], a, 0x70);
	vpss_isp_set_attr(g, a[0], a[1], &a[2]);
	mutex_unlock(&grps[g].lock);
	return 0;
}

static int vpss_set_chn_attr(u32 g, u32 c, const u32 *a)
{
	if (!grp_ok(g))
		return -1;
	/* COMP8 on channel 0, COMP2 on 2, RGB888 on 3 only */
	if (c >= N_CHN || (a[0] == PIX_COMP8 && c != 0) ||
	    (a[0] == PIX_COMP2 && c != 2) || (a[0] == PIX_RGB888 && c != 3) ||
	    !a[1] || !a[2] || a[1] > 8192 || a[2] > 8192) {
		/* (8192 a side: buffer sizes stay in 32 bits) */
		pr_err("vpss: set chn attr %d %d is error", g, c);
		return -1;
	}
	mutex_lock(&grps[g].lock);
	memcpy(&grps[g].w[C_ATTR + C_STRIDE * c], a, 7 * 4);
	mutex_unlock(&grps[g].lock);
	return 0;
}

/* the picture for user space: a copy in a free buffer when bound */
static int vpss_get_pic(u32 g, u32 c, u32 *r)
{
	struct vpss_grp *gp = &grps[g];
	u32 *C = &gp->w[C_STRIDE * c], n, w = C[C_W], h = C[C_H];
	struct vb_buf *b, *out;
	long left;

	switch (C[C_PIX]) {
	case PIX_SP420:
		n = (3 * h * w) >> 1;
		break;
	case PIX_COMP2:
		n = ((3 * h * w) >> 1) + 32;
		break;
	case PIX_COMP8:
		n = ((3 * w * h) >> 1) + (((h + 15) >> 4) << 9);
		break;
	case PIX_RGB888:
		n = 3 * h * w;
		break;
	default:
		n = 0;
	}
	left = wait_event_interruptible_timeout(gp->wq[c], gp->qn[c],
						msecs_to_jiffies(r[2]));
	if (left < 0 || (!left && !gp->qn[c]))
		return VB_ERESTART;
	mutex_lock(&gp->lock);
	if (!gp->qn[c]) {
		mutex_unlock(&gp->lock);
		return -1;
	}
	b = list_first_entry(&gp->q[c], struct vb_buf, list);
	list_del(&b->list);
	gp->qn[c]--;
	mutex_unlock(&gp->lock);

	out = b;
	if (C[C_BIND]) {
		void *nb = NULL;

		vb_get_buf(0, n, &nb, r[2]);
		out = nb;
		if (out) {
			void __iomem *s = ioremap_cached(b->phys, n);
			void __iomem *d = ioremap_cached(out->phys, n);

			if (s && d) {
				__cpuc_flush_dcache_area((void __force *)s, n);
				memcpy((void __force *)d, (void __force *)s, n);
				__cpuc_flush_dcache_area((void __force *)d, n);
			}
			if (s)
				iounmap(s);
			if (d)
				iounmap(d);
			out->stride = b->stride;
			out->width = b->width;
			out->height = b->height;
			out->pts = b->pts;
		}
		vb_put_buf(bind_list(b->bind_id), b);
	}
	if (!out)
		return -1;
	r[4] = out->phys;
	r[5] = out->phys + out->stride * out->height;
	r[6] = out->phys + 2 * out->stride * out->height;
	r[7] = C[C_PIX];
	r[8] = out->stride;
	r[9] = out->width;
	r[10] = out->height;
	r[12] = (u32)out->pts;
	r[13] = (u32)(out->pts >> 32);
	r[14] = (u32)(uintptr_t)out;
	return 0;
}

#define VPSS_RESET 0x5000
#define VPSS_START 0x40045008
#define VPSS_STOP 0x40045009
#define VPSS_CREATE 0x40805001
#define VPSS_GRP_ATTR 0x40805002
#define VPSS_GRP_ATTR_RW 0xc0805003
#define VPSS_CHN_ATTR 0x40805004
#define VPSS_CHN_ATTR_RW 0xc0805005
#define VPSS_CHN_ON 0x40805006
#define VPSS_CHN_OFF 0x40805007
#define VPSS_BIND 0x4080500a
#define VPSS_GRP_CROP 0x4080500b
#define VPSS_CHN_CROP 0x4080500c
#define VPSS_DEPTH 0x4080500d
#define VPSS_GET_PIC 0x4080500e
#define VPSS_PUT_PIC 0x4080500f
#define VPSS_DEBUG 0x420c5010

static long vpss_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	u32 r[32], g, c;
	int ret;

	switch (cmd) {
	case VPSS_RESET:
		mutex_lock(&run_lock);
		vpss_info_init();
		mutex_unlock(&run_lock);
		return 0;
	case VPSS_START:
	case VPSS_STOP:
		if (copy_from_user(&g, u, 4)) {
			pr_err("vpss_ioctl: copy_from_user error.\n");
			return -1;
		}
		if (!grp_ok(g))
			return -1;
		mutex_lock(&grps[g].lock);
		grps[g].w[G_START] = cmd == VPSS_START;
		if (cmd == VPSS_START)
			grps[g].w[G_NEW] = 1;
		mutex_unlock(&grps[g].lock);
		return 0;
	case VPSS_DEBUG: {
		u32 *d = kmalloc(524, GFP_KERNEL);

		if (!d)
			return -ENOMEM;
		if (copy_from_user(d, u, 524)) {
			kfree(d);
			pr_err("vpss_ioctl: copy_from_user error.\n");
			return -1;
		}
		if (d[0] >= N_GRP) {
			kfree(d);
			return -1;
		}
		mutex_lock(&grps[d[0]].lock);
		memcpy(&grps[d[0]].w[G_DEBUG], d, 524);
		mutex_unlock(&grps[d[0]].lock);
		kfree(d);
		return 0;
	}
	case VPSS_CREATE:
	case VPSS_GRP_ATTR:
	case VPSS_GRP_ATTR_RW:
	case VPSS_CHN_ATTR:
	case VPSS_CHN_ATTR_RW:
	case VPSS_CHN_ON:
	case VPSS_CHN_OFF:
	case VPSS_BIND:
	case VPSS_GRP_CROP:
	case VPSS_CHN_CROP:
	case VPSS_DEPTH:
	case VPSS_GET_PIC:
	case VPSS_PUT_PIC:
		break;
	default:
		pr_err("vpss_ioctl: cmd error\n");
		return 0;
	}

	if (copy_from_user(r, u, 128)) {
		pr_err("vpss_ioctl: copy_from_user error.\n");
		return -1;
	}
	g = r[0];
	c = r[1];
	switch (cmd) {
	case VPSS_CREATE:
		if (g >= N_GRP || grps[g].w[G_CREATED]) {
			pr_err("vpss: group %d is already create", g);
			return -1;
		}
		memcpy(&grps[g].w[G_ATTR], &r[4], 0x70);
		if (r[10] == 1)
			vpss_isp_set_attr(g, r[4], r[5], &r[6]);
		grps[g].w[G_CREATED] = 1;
		return 0;
	case VPSS_GRP_ATTR:
		return vpss_set_grp_attr(g, &r[4]);
	case VPSS_CHN_ATTR:
		return vpss_set_chn_attr(g, c, &r[4]);
	case VPSS_GRP_ATTR_RW:
	case VPSS_CHN_ATTR_RW:
		ret = cmd == VPSS_GRP_ATTR_RW ? vpss_set_grp_attr(g, &r[4]) :
						vpss_set_chn_attr(g, c, &r[4]);
		if (copy_to_user(u, r, 128)) {
			pr_err("vpss_ioctl: copy_to_user error.\n");
			return -1;
		}
		return ret;
	case VPSS_PUT_PIC: {
		void *b = vb_find_buf(r[14]);

		if (!b) {
			pr_err("vpss: %#x is not a picture\n", r[14]);
			return -1;
		}
		vb_put_buf(0, b);
		return 0;
	}
	}

	if (!grp_ok(g))
		return -1;
	if (c >= N_CHN && cmd != VPSS_GRP_CROP)
		return -1;
	switch (cmd) {
	case VPSS_CHN_ON:
	case VPSS_CHN_OFF:
		mutex_lock(&grps[g].lock);
		grps[g].w[C_EN + C_STRIDE * c] = cmd == VPSS_CHN_ON;
		mutex_unlock(&grps[g].lock);
		return 0;
	case VPSS_BIND:
		if (grps[g].w[C_DEPTH + C_STRIDE * c]) {
			pr_err("vpss: bind/unbind need depth is 0");
			return -1;
		}
		mutex_lock(&grps[g].lock);
		memcpy(&grps[g].w[C_BIND + C_STRIDE * c], &r[4], 12);
		mutex_unlock(&grps[g].lock);
		return 0;
	case VPSS_GRP_CROP:
		mutex_lock(&grps[g].lock);
		memcpy(&grps[g].w[G_CROP], &r[4], 20);
		mutex_unlock(&grps[g].lock);
		return 0;
	case VPSS_CHN_CROP:
		if (r[5] > grps[g].w[C_W + C_STRIDE * c] ||
		    r[7] > grps[g].w[C_W + C_STRIDE * c] - r[5] ||
		    r[6] > grps[g].w[C_H + C_STRIDE * c] ||
		    r[8] > grps[g].w[C_H + C_STRIDE * c] - r[6]) {
			pr_err("vpss: set chn crop error\n");
			return -1;
		}
		mutex_lock(&grps[g].lock);
		memcpy(&grps[g].w[C_CROP + C_STRIDE * c], &r[4], 20);
		mutex_unlock(&grps[g].lock);
		return 0;
	case VPSS_DEPTH:
		mutex_lock(&grps[g].lock);
		queue_flush(&grps[g], c);
		grps[g].w[C_DEPTH + C_STRIDE * c] = r[4];
		mutex_unlock(&grps[g].lock);
		return 0;
	case VPSS_GET_PIC:
		ret = vpss_get_pic(g, c, r);
		if (copy_to_user(u, r, 128)) {
			pr_err("vpss_ioctl: copy_to_user error.\n");
			return -1;
		}
		return ret;
	}
	return 0;
}

static const char *const pix_name[] = { "SP420", "COMP2", "COMP8", "RGB888" };

static const char *pname(u32 p)
{
	return p < ARRAY_SIZE(pix_name) ? pix_name[p] : "";
}

static const char *yes_no(u32 v)
{
	return v ? "Y" : "N";
}

static int vpss_show(struct seq_file *m, void *v)
{
	int g, c, k;

	seq_printf(m, "[VPSS] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_printf(m, "---------------------------------VPSS GRP ATTR--------------------------------------\n");
	seq_printf(m, "GrpID  MaxW  MaxH  PixFmt  3dNrEn  YcNrEn  SpEn  Start  CropEn  CropX  CropY  CropW  CropH\n");
	for (g = 0; g < N_GRP; g++) {
		u32 *G = grps[g].w;

		if (G[G_CREATED])
			seq_printf(m, "%-5d  %-4d  %-4d  %-6s  %-6s  %-6s  %-4s  %-5s  %-6s  %-5d  %-5d  %-5d  %-5d\n",
				   g, G[G_W], G[G_H], "SP420",
				   yes_no(G[G_3DNR]), yes_no(G[G_YCNR]),
				   yes_no(G[G_SP]), yes_no(G[G_START]),
				   yes_no(G[G_CROP]), G[G_CROP + 1],
				   G[G_CROP + 2], G[G_CROP + 3], G[G_CROP + 4]);
	}
	seq_printf(m, "---------------------------------VPSS GRP PARAM--------------------------------------\n");
	seq_printf(m, "GrpID  TfStr  Sfstr  MdthA  MdthB  IdxMax  IdxMin  Ratc\n");
	for (g = 0; g < N_GRP; g++) {
		u32 *G = grps[g].w;
		const u8 *p = (const u8 *)&G[31];

		if (G[G_CREATED] && G[G_3DNR])
			seq_printf(m, "%-5d  %-5d  %-5d  %-5d  %-5d  %-6d  %-6d  %-4d\n",
				   g, p[0], p[1], p[2], p[3], p[4], p[5], p[6]);
	}
	seq_printf(m, "---------------------------------VPSS CHN ATTR--------------------------------------\n");
	seq_printf(m, "GrpID  ChnID  Enable  Width  Height  PixFmt  Mirror  Flip  SrcRat  DstRat\n");
	for (g = 0; g < N_GRP; g++) {
		u32 *G = grps[g].w;

		if (!G[G_CREATED])
			continue;
		for (c = 0; c < N_CHN; c++) {
			u32 *C = &G[C_STRIDE * c];

			seq_printf(m, "%-5d  %-5d  %-6s  %-5d  %-6d  %-6s  %-6s  %-4s  %-6d  %-6d\n",
				   g, c, yes_no(C[C_EN]), C[C_W], C[C_H],
				   pname(C[C_PIX]), yes_no(C[C_MIRROR]),
				   yes_no(C[C_FLIP]), C[C_SRC_FPS],
				   C[C_DST_FPS]);
		}
	}
	seq_printf(m, "---------------------------------VPSS CHN CROP ATTR---------------------------------\n");
	seq_printf(m, "GrpID  ChnID  CropEn  CropX  CropY  CropW  CropH\n");
	for (g = 0; g < N_GRP; g++) {
		u32 *G = grps[g].w;

		if (!G[G_CREATED])
			continue;
		for (c = 0; c < N_CHN; c++) {
			u32 *cr = &G[C_CROP + C_STRIDE * c];

			if (cr[0] | cr[1] | cr[2] | cr[3] | cr[4])
				seq_printf(m, "%-5d  %-5d  %-6s  %-5d  %-5d  %-5d  %-5d\n",
					   g, c, yes_no(cr[0]), cr[1], cr[2],
					   cr[3], cr[4]);
		}
	}
	seq_printf(m, "---------------------------------VPSS GRP INFO--------------------------------------\n");
	seq_printf(m, "GrpID  RecvPic  Format  SrcS  SrcW  SrcH  DecErr  Timeout  Time\n");
	for (g = 0; g < N_GRP; g++) {
		u32 *G = grps[g].w;

		if (G[G_CREATED])
			seq_printf(m, "%-5d  %-7d  %-6s  %-4d  %-4d  %-4d  %-6d  %-7d  %-8lld\n",
				   g, G[G_RECV], pname(G[G_FMT]), G[G_SRCS],
				   G[G_SRCW], G[G_SRCH], G[G_DECERR],
				   G[G_TIMEOUT],
				   (long long)((u64)G[G_TIME + 1] << 32 |
					       G[G_TIME]));
	}
	seq_printf(m, "---------------------------------VPSS CHN INFO--------------------------------------\n");
	seq_printf(m, "GrpID  ChnID  FrmRate  VBSucc  VBFail  SendCnt\n");
	for (g = 0; g < N_GRP; g++) {
		u32 *G = grps[g].w;

		if (!G[G_CREATED])
			continue;
		for (c = 0; c < N_CHN; c++) {
			u32 *C = &G[C_STRIDE * c];

			if (C[C_SEND])
				seq_printf(m, "%-5d  %-5d  %-7d  %-6d  %-6d  %-6d\n",
					   g, c, C[C_FPS], C[C_VB_OK],
					   C[C_VB_FAIL], C[C_SEND]);
		}
	}
	for (g = 0; g < N_GRP; g++) {
		u32 *D = &grps[g].w[G_DEBUG];

		if (!D[1])
			continue;
		seq_printf(m, "---------------Grp %d DEBUG ON-----------------\n", g);
		for (k = 0; k < (int)D[2] && k < 64; k++)
			seq_printf(m, "%08x  %08x\n", D[3 + k], D[67 + k]);
	}
	return 0;
}

static int vpss_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, vpss_show, NULL);
}

static const struct file_operations vpss_proc_fops = {
	.owner = THIS_MODULE,
	.open = vpss_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int vpss_open(struct inode *inode, struct file *file)
{
	atomic_inc(&open_count);
	return 0;
}

static int vpss_release(struct inode *inode, struct file *file)
{
	atomic_dec(&open_count);
	return 0;
}

static const struct file_operations vpss_fops = {
	.owner = THIS_MODULE,
	.open = vpss_open,
	.release = vpss_release,
	.unlocked_ioctl = vpss_ioctl,
};

static struct miscdevice vpss_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vpss",
	.fops = &vpss_fops,
};

static int __init xm_vpss_init(void)
{
	int g, c, s, n, ret;

	for (s = 1; s <= MAX_FPS; s++)
		for (n = 1; n <= MAX_FPS; n++)
			frc[s - 1][n - 1] = frc_mask(s, n);
	grps = vzalloc(sizeof(*grps) * N_GRP);
	if (!grps)
		return -ENOMEM;
	for (g = 0; g < N_GRP; g++) {
		mutex_init(&grps[g].lock);
		for (c = 0; c < N_CHN; c++) {
			INIT_LIST_HEAD(&grps[g].q[c]);
			init_waitqueue_head(&grps[g].wq[c]);
		}
	}
	regs = ioremap(VPSS_BASE, VPSS_SIZE);
	if (!regs) {
		pr_err("vpss: ioremap video in base failed!\n");
		vfree(grps);
		return -ENOMEM;
	}
	vpss_info_init();
	if (!proc_create("umap/vpss", 0, NULL, &vpss_proc_fops))
		pr_err("vpss: create vb proc fail!\n");
	ret = misc_register(&vpss_misc);
	if (ret) {
		pr_err("vpss: register device failed!\n");
		goto proc;
	}
	ret = request_irq(VPSS_IRQ, vpss_int, 0, "vpss", NULL);
	if (ret) {
		pr_err("VPSS: VPSS_IRQ request_irq failed!\n");
		goto misc;
	}
	thread = kthread_run(vpss_thread_fn, NULL, "vpss");
	if (IS_ERR(thread)) {
		ret = PTR_ERR(thread);
		thread = NULL;
		goto irq;
	}
	return 0;
irq:
	free_irq(VPSS_IRQ, NULL);
misc:
	misc_deregister(&vpss_misc);
proc:
	remove_proc_entry("umap/vpss", NULL);
	iounmap(regs);
	vfree(grps);
	return ret;
}

static void __exit xm_vpss_exit(void)
{
	if (thread)
		kthread_stop(thread);
	misc_deregister(&vpss_misc);
	free_irq(VPSS_IRQ, NULL);
	iounmap(regs);
	remove_proc_entry("umap/vpss", NULL);
	vfree(grps);
}

module_init(xm_vpss_init);
module_exit(xm_vpss_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8521DV200 DVR video processing, compatible with xm_vpss.ko");
