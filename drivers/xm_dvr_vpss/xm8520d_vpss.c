// SPDX-License-Identifier: GPL-2.0
/*
 * xm8520d_vpss: the XM8520D DVR's video processing (/dev/vpss), a drop-in
 * replacement for its xm_vpss.ko (built as open_vpss.ko with
 * VPSS_CHIP=xm8520d).
 *
 * The VPSS at 0x33000000 (1 MiB, IRQ 65) is a memory-to-memory engine: one
 * input picture in, up to five scaled, cropped and mirrored outputs, with
 * up to 12 lines a group and 16 windows an output (xm_rgn.ko's, through
 * vpss_set_grp_line() and vpss_set_chn_win()) and noise reduction through
 * vpss_isp.ko. A kernel thread takes the pictures VI hands to VB list 1
 * (bound to VPSS, id 8, dev = the group), builds the group's register image
 * (addresses in 16-byte units), writes it, starts the engine and waits for
 * it, then hands each output to what its channel is bound to: VO (id 15),
 * a queue user space reads (when it has a depth), or the bound module's VB
 * list (7 VENC, 8 VPSS, 17 var; else the free list). A channel takes the
 * pictures its frame-rate control keeps (VI's masks, by the group's
 * picture count). Channel 0 takes the input itself when nothing changes
 * it. Pictures are only taken while /dev/vpss is open.
 *
 * 64 groups of 5 channels; channels 0..3 are SP420, channel 4 any format.
 * A group is kept as xm_vpss.ko keeps it, an array of 0x6a2 words (named
 * below), its register image at word 948.
 *
 * ioctls (a 4-byte group, or a 128-byte record {word 0 group, 1 chn, 2
 * timeout, 4.. the values}):
 *   0x5000      forget every group, the engine reset
 *   0x40045008/9  start / stop a group
 *   0x40805001  create a group (attribute: 28 words, max w, h, then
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
 *
 * Where xm_vpss.ko differs, this keeps to safe ground: group, channel,
 * window and line numbers are checked; a VO buffer too small for the
 * output goes back once (theirs puts it back again after the run); a
 * frame-rate control outside 1..30 keeps nothing.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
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
int vpss_isp_set_val(u32 grp, int w, int h, int full);
int vpss_isp_post_deal(u32 grp, int w, int h);

#define VPSS_BASE 0x33000000
#define VPSS_SIZE 0x100000
#define VPSS_IRQ 65
#define N_GRP 64
#define N_CHN 5
#define N_WIN 16
#define N_LINE 12
#define MAX_FPS 30
#define BIND_VO 15
#define PIX_SP420 2
#define VB_ERESTART (-512)

/* the engine */
#define R_START 0x20 /* non-zero while running */
#define R_INT 0x44
#define R_CTL0 0x80000
#define R_CTL1 0x80004
#define R_RESET 0x80008
#define R_RESET2 0xf000

/* a group's words */
#define GRP_WORDS 0x6a2
#define G_CREATED 0
#define G_START 1
#define G_ISP_FULL 2 /* the first picture after a start: 3D at its full */
/* words 3..8: theirs a mutex (kept apart here) */
#define G_ATTR 9 /* 28 words: max w, h, vpss_isp's (3D on at +6) */
#define G_MAXW 9
#define G_MAXH 10
#define G_YCNR 11
#define G_SP 13
#define G_3D 15
#define G_PARAM_B 124 /* bytes 124..130: the 3D strengths, for /proc */
#define G_RECV 38
#define G_TIMEOUT 39
#define G_SRC_S 40
#define G_SRC_W 41
#define G_SRC_H 42
#define G_TIME 44 /* u64 */
#define G_CROP 46 /* en, x, y, w, h */
#define G_LINE 51 /* 12 x 8 words: en, x0, y0, mode, len, step, thick, color */
#define G_CHN(c) (148 + 160 * (c))
#define G_IMG 948
#define IMG_WORDS 749

/* a channel's words, from G_CHN */
#define C_EN 0
#define C_PIX 1
#define C_W 2
#define C_H 3
#define C_SRC 4
#define C_DST 5
#define C_MIRROR 6
#define C_FLIP 7
#define C_LAST_T 8 /* u64: the frame rate's last time */
#define C_LAST_N 10
#define C_RATE 11
#define C_SEND 12
#define C_VB_OK 13
#define C_VB_FAIL 14
#define C_CROP 16 /* en, x, y, w, h */
#define C_WIN 21 /* 16 x 8 words: en, x, y, w, h, color, type, thick */
#define C_BIND 149 /* id, dev, chn */
#define C_DEPTH 152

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

struct vpss_chn_q {
	struct list_head q;
	u32 count;
	wait_queue_head_t wq;
};

static void __iomem *regs;
static u32 (*grps)[GRP_WORDS];
static struct mutex locks[N_GRP];
static struct vpss_chn_q queues[N_GRP][N_CHN];
static DECLARE_WAIT_QUEUE_HEAD(vpss_wq);
static atomic_t open_count = ATOMIC_INIT(0);
static struct task_struct *thread;
/* the worker's frame against a reset of the groups and the ISP's
 * references */
static DEFINE_MUTEX(run_lock);
static u32 frc[MAX_FPS][MAX_FPS];

#define CW(g, c, k) (grps[g][G_CHN(c) + (k)])

static void wr(u32 off, u32 v)
{
	writel(v, regs + off);
}

static u32 rd(u32 off)
{
	return readl(regs + off);
}

/* VI's frame-rate masks (the vendor's frtc_table): keep n frames of s */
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

static u32 bind_list(u32 id)
{
	switch (id) {
	case 8:
		return 1;
	case 7:
		return 2;
	case 17:
		return 3;
	default:
		return 0;
	}
}

/*
 * The register image to the engine: words of the image (from G_IMG) to
 * register words, as vpss_update_regs() of theirs.
 */
static void wrw(u32 word, u32 v)
{
	writel(v, regs + 4 * word);
}

static void update_regs(const u32 *img)
{
	int i, k;

	wrw(0x3c02, img[0]);
	wrw(0x0000, img[3]);
	wrw(0x0001, img[4]);
	wrw(0x0002, img[5]);
	wrw(0x0003, img[6]);
	wrw(0x0004, img[7]);
	wrw(0x0005, img[8]);
	wrw(0x0009, img[10]);
	wrw(0x0010, img[11]);
	wrw(0x0400, img[12]);
	wrw(0x0402, img[13]);
	wrw(0x0403, img[14]);
	wrw(0x0404, img[15]);
	wrw(0x0406, img[16]);
	wrw(0x0407, img[17]);
	wrw(0x0410, img[18]);
	wrw(0x0c00, img[19]);
	wrw(0x0c01, img[20]);
	wrw(0x0c02, img[21]);
	wrw(0x0c03, img[22]);
	wrw(0x3000, img[25]);
	wrw(0x3001, img[26]);
	wrw(0x3002, img[27]);
	wrw(0x3003, img[28]);
	/* the lines */
	wrw(0x2802, 0);
	wrw(0x2800, img[29]);
	wrw(0x2801, img[30]);
	for (i = 0; i < img[30] && i < N_LINE; i++) {
		u32 r = 0x2804 + 12 * i;

		wrw(r + 0, img[31 + i]);
		wrw(r + 1, img[43 + i]);
		wrw(r + 2, img[55 + i]);
		wrw(r + 3, img[67 + i]);
		wrw(r + 4, img[79 + i]);
		wrw(r + 5, img[91 + i]);
		wrw(r + 6, img[103 + i]);
		wrw(r + 7, img[115 + i]);
		wrw(r + 8, img[127 + i]);
	}
	wrw(0x2802, 1);
	/* the outputs */
	for (k = 0; k < N_CHN; k++) {
		u32 b = 0x400 * k;

		wrw(0x900d + b, img[219 + k]);
		if (img[219 + k]) {
			u32 en = 0, type = 0;

			wrw(0x3401 + 8 * k, img[139 + k]);
			wrw(0x3402 + 8 * k, img[144 + k]);
			wrw(0x3400 + 8 * k, img[149 + k]);
			wrw(0x3403 + 8 * k, img[154 + k]);
			wrw(0x3405 + 8 * k, img[159 + k]);
			wrw(0x4000 + b, img[164 + k]);
			wrw(0x4001 + b, img[169 + k]);
			wrw(0x4002 + b, img[174 + k]);
			wrw(0x4003 + b, img[179 + k]);
			wrw(0x9008 + b, img[184 + k]);
			wrw(0x9009 + b, img[189 + k]);
			wrw(0x900a + b, img[194 + k]);
			wrw(0x900b + b, img[199 + k]);
			wrw(0x900c + b, img[214 + k]);
			wrw(0x900e + b, img[224 + k]);
			wrw(0x9015 + b, img[229 + k]);
			wrw(0x9000 + b, img[239 + k]);
			wrw(0x9004 + b, img[244 + k]);
			wrw(0x9020 + b, img[254 + k]);
			wrw(0x9024 + b, img[259 + k]);
			if (k == 4) {
				/* channel 4's own format: its third plane */
				wrw(0x9038 + b, img[204 + k]);
				wrw(0x9039 + b, img[209 + k]);
				wrw(0x9030 + b, img[249 + k]);
				wrw(0x9034 + b, img[264 + k]);
				wrw(0x901c + b, img[234 + k]);
			}
			for (i = 0; i < N_WIN; i++) {
				u32 w = 16 * k + i;

				if (!img[269 + w])
					continue;
				en |= 1u << i;
				type |= img[349 + w] << i;
				wrw(0x5410 + b + 4 * i, img[429 + w]);
				wrw(0x5411 + b + 4 * i, img[509 + w]);
				wrw(0x5412 + b + 4 * i, img[589 + w]);
				wrw(0x5413 + b + 4 * i, img[669 + w]);
			}
			wrw(0x5400 + b, en);
			wrw(0x5401 + b, type);
		} else {
			wrw(0x4000 + b, 0);
			wrw(0x4001 + b, -1);
			wrw(0x4002 + b, 0);
			wrw(0x4003 + b, -1);
		}
	}
	wrw(0x0006, 1);
	wrw(0x0008, img[9]);
}

/* the scaler's step for src over dst, and the halving before it */
static void step(u32 src, u32 dst, u32 *st, u32 *half)
{
	if (src <= 4 * dst) {
		*st = (src << 10) / dst;
		*half = 0;
	} else if (src <= 8 * dst) {
		*st = ((src << 10) >> 1) / dst;
		*half = 1;
	} else {
		*st = ((src << 10) >> 2) / dst;
		*half = 3;
	}
}

/* output c of group g into buffer o: its image */
static void out_image(u32 g, int c, struct vb_buf *in, struct vb_buf *o,
		      u32 maxw, u32 maxh, u32 w, u32 h, u32 stride, u32 y,
		      u32 c1, u32 c2)
{
	u32 *img = &grps[g][G_IMG];
	u32 W = CW(g, c, C_W), H = CW(g, c, C_H), x0, y0, p, s4, i;
	u32 pix = CW(g, c, C_PIX);

	/* theirs: the input's width decides whether it scales at all */
	if (in->width <= 16 * W)
		step(maxw, W, &img[139 + c], &img[154 + c]);
	if (maxh <= 16 * H)
		step(maxh, H, &img[144 + c], &img[159 + c]);
	img[149 + c] = maxh > H || maxw > W;
	if (CW(g, c, C_CROP)) {
		x0 = CW(g, c, C_CROP + 1);
		y0 = CW(g, c, C_CROP + 2);
	} else {
		x0 = y0 = 0;
	}
	img[164 + c] = x0;
	img[169 + c] = w + x0;
	img[174 + c] = y0;
	img[179 + c] = h + y0;
	for (i = 0; i < N_WIN; i++) {
		const u32 *wn = &CW(g, c, C_WIN + 8 * i);
		u32 n = 16 * c + i;

		img[269 + n] = wn[0];
		img[349 + n] = wn[6];
		img[429 + n] = wn[1] | wn[2] << 16;
		img[509 + n] = (wn[1] + wn[3]) | (wn[2] + wn[4]) << 16;
		img[589 + n] = wn[5];
		img[669 + n] = wn[7];
	}
	img[224 + c] = 0;
	img[229 + c] = 1;
	img[234 + c] = pix;
	s4 = stride >> 4;
	img[184 + c] = img[189 + c] = img[194 + c] = s4;
	img[199 + c] = img[204 + c] = img[209 + c] = s4;
	img[214 + c] = (4 * CW(g, c, C_MIRROR)) | (2 * CW(g, c, C_FLIP)) |
		       CW(g, c, C_MIRROR);
	p = o->phys + 0x80000000u;
	if (pix == PIX_SP420) {
		img[239 + c] = p >> 4;
		img[244 + c] = (p + y) >> 4;
		img[249 + c] = (p + y + c1) >> 4;
		img[254 + c] = (p - stride + y) >> 4;
		img[259 + c] = (p - stride + y + c1) >> 4;
		img[264 + c] = (p - stride + y + c1 + c2) >> 4;
	} else {
		img[249 + c] = p >> 4;
		img[244 + c] = (p + y) >> 4;
		img[239 + c] = (p + y + c1) >> 4;
		img[264 + c] = (p - stride + y) >> 4;
		img[259 + c] = (p - stride + y + c1) >> 4;
		img[254 + c] = (p - stride + y + c1 + c2) >> 4;
	}
	img[219 + c] = 1;
}

/* an output not handed on */
static void out_drop(u32 g, int c, struct vb_buf *o)
{
	if (CW(g, c, C_BIND) == BIND_VO)
		vo_put_buf(CW(g, c, C_BIND + 1), CW(g, c, C_BIND + 2), o, 0);
	else
		vb_put_buf(0, o);
}

/* an output to what its channel is bound to */
static void out_send(u32 g, int c, struct vb_buf *o, u64 now)
{
	u32 id = CW(g, c, C_BIND);
	u64 *last_t = (u64 *)&CW(g, c, C_LAST_T);

	o->bind_id = id;
	o->bind_dev = CW(g, c, C_BIND + 1);
	o->bind_chn = CW(g, c, C_BIND + 2);
	if (id == BIND_VO) {
		vo_put_buf(o->bind_dev, o->bind_chn, o, 1);
	} else if (CW(g, c, C_DEPTH)) {
		struct vpss_chn_q *q = &queues[g][c];

		list_add_tail(&o->list, &q->q);
		if (++q->count > CW(g, c, C_DEPTH)) {
			struct vb_buf *old =
				list_first_entry(&q->q, struct vb_buf, list);

			list_del(&old->list);
			q->count--;
			vb_put_buf(bind_list(old->bind_id), old);
		}
		wake_up_interruptible(&q->wq);
	} else {
		vb_put_buf(bind_list(id), o);
	}
	CW(g, c, C_SEND)++;
	if (now - *last_t > 3999999) {
		/* the frame rate over the last 4 s */
		CW(g, c, C_RATE) = (CW(g, c, C_SEND) - CW(g, c, C_LAST_N) + 2) >> 2;
		CW(g, c, C_LAST_N) = CW(g, c, C_SEND);
		*last_t = now;
	}
}

/* one input picture through group g; true when it went on as output 0 */
static bool process(u32 g, struct vb_buf *in)
{
	u32 *G = grps[g], *img = &G[G_IMG];
	struct vb_buf *out[N_CHN] = { NULL };
	bool pass = false;
	u32 maxw, maxh, mask = 0, n, i, ww;
	u64 t0, t1, now;
	long left;
	int c;

	maxw = in->width;
	maxh = in->height;
	for (c = 0; c < N_CHN; c++) {
		maxw = max(maxw, CW(g, c, C_W));
		maxh = max(maxh, CW(g, c, C_H));
	}
	memset(img, 0, IMG_WORDS * 4);
	img[6] = maxw;
	img[8] = maxh;
	img[3] = maxw + 384;
	img[4] = maxh + 32;
	img[9] = img[10] = img[11] = 1;
	img[12] = (in->phys + 0x80000000u) >> 4;
	img[13] = img[14] = img[16] = img[17] = in->stride >> 4;
	img[15] = (in->phys + 0x80000000u + in->stride * in->height) >> 4;
	img[18] = 1;
	/* theirs: ((w + 0x3ffffc) << 10) / maxw, i.e. (w - 4) in 1024ths */
	img[19] = in->width == maxw ? 0x400 :
		  (u32)((in->width + 0x3ffffc) << 10) / maxw;
	if (in->height == maxh) {
		img[8] = maxh + 2;
		img[20] = 0x400;
	} else {
		img[20] = (in->height << 10) / (maxh + 2);
	}
	img[26] = maxw;
	img[28] = maxh;
	/* the lines on */
	for (i = 0, n = 0; i < N_LINE; i++) {
		const u32 *l = &G[G_LINE + 8 * i];

		if (!l[0])
			continue;
		img[31 + n] = l[3];
		img[115 + n] = l[1];
		img[127 + n] = l[2];
		img[43 + n] = l[4];
		img[55 + n] = l[5];
		img[67 + n] = l[6];
		img[79 + n] = (l[7] >> 16) & 0xff;
		img[91 + n] = (l[7] >> 8) & 0xff;
		img[103 + n] = l[7] & 0xff;
		img[30] = ++n;
	}
	img[29] = n != 0;

	for (c = 0; c < N_CHN; c++) {
		u32 crop = CW(g, c, C_CROP), id = CW(g, c, C_BIND);
		u32 w = crop ? CW(g, c, C_CROP + 3) : CW(g, c, C_W);
		u32 h = crop ? CW(g, c, C_CROP + 4) : CW(g, c, C_H);
		u32 stride = id == BIND_VO ? ALIGN(w, 32) : ALIGN(w, 16);
		u32 pix = CW(g, c, C_PIX), y = h * stride, c1, c2, s, d;
		void *b = NULL;

		c1 = pix == PIX_SP420 ? y >> 1 : y;
		c2 = pix == PIX_SP420 ? 0 : y;
		img[219 + c] = 0;
		s = CW(g, c, C_SRC);
		d = CW(g, c, C_DST);
		if (!CW(g, c, C_EN) || s < 1 || s > MAX_FPS || d < 1 ||
		    d > MAX_FPS || !(frc[s - 1][d - 1] & (1u << (G[G_RECV] % s))))
			continue;
		if (id == BIND_VO) {
			if (vo_get_buf(CW(g, c, C_BIND + 1), CW(g, c, C_BIND + 2),
				       &b) || !b) {
				CW(g, c, C_VB_FAIL)++;
				continue;
			}
			CW(g, c, C_VB_OK)++;
			if (y + c1 + c2 > ((struct vb_buf *)b)->size) {
				vo_put_buf(CW(g, c, C_BIND + 1),
					   CW(g, c, C_BIND + 2), b, 0);
				continue;
			}
		} else if (!c && !G[G_CROP] && !(crop | G[G_3D]) &&
			   CW(g, c, C_W) == in->width &&
			   CW(g, c, C_H) == in->height && !pass) {
			/* nothing changes it: the input itself */
			out[0] = in;
			pass = true;
			continue;
		} else {
			if (vb_get_buf(0, y + c1 + c2, &b, 0) || !b) {
				CW(g, c, C_VB_FAIL)++;
				continue;
			}
			CW(g, c, C_VB_OK)++;
			((struct vb_buf *)b)->stride = stride;
			((struct vb_buf *)b)->width = w;
			((struct vb_buf *)b)->height = h;
		}
		out[c] = b;
		out_image(g, c, in, b, maxw, maxh, w, h, stride, y, c1, c2);
		mask |= 1u << c;
	}

	if (mask) {
		ww = max(maxw, in->stride);
		wr(R_RESET, 0);
		udelay(1);
		wr(R_RESET, 1);
		udelay(1);
		vpss_isp_set_val(g, ww, maxh, G[G_ISP_FULL]);
		update_regs(img);
		G[G_ISP_FULL] = 0;
		clk_get_pts(&t0);
		if (rd(R_START)) {
			left = wait_event_interruptible_timeout(
				vpss_wq, !rd(R_START), 2 * HZ);
			if (!left) {
				G[G_TIMEOUT]++;
				for (c = 0; c < N_CHN; c++)
					if (out[c] && out[c] != in)
						out_drop(g, c, out[c]);
				return false;
			}
		}
		clk_get_pts(&t1);
		*(u64 *)&G[G_TIME] = t1 - t0;
		vpss_isp_post_deal(g, ww, maxh);
	}
	clk_get_pts(&now);
	for (c = 0; c < N_CHN; c++) {
		if (!out[c])
			continue;
		out[c]->pts = in->pts;
		out_send(g, c, out[c], now);
	}
	return pass;
}

static int vpss_thread(void *arg)
{
	while (!kthread_should_stop()) {
		struct vb_buf *in = NULL;
		bool pass = false;
		u32 g;

		if (!atomic_read(&open_count) ||
		    vb_get_buf(1, 0, (void **)&in, 0) || !in) {
			schedule_timeout_interruptible(1);
			continue;
		}
		mutex_lock(&run_lock);
		g = in->bind_dev;
		if (in->bind_id == 8 && g < N_GRP) {
			u32 *G = grps[g];

			G[G_RECV]++;
			G[G_SRC_S] = in->stride;
			G[G_SRC_W] = in->width;
			G[G_SRC_H] = in->height;
			if (G[G_CREATED] && G[G_START] &&
			    G[G_MAXW] * G[G_MAXH] >= in->stride * in->height) {
				mutex_lock(&locks[g]);
				pass = process(g, in);
				mutex_unlock(&locks[g]);
			}
		}
		if (!pass) {
			in->bind_id = in->bind_dev = in->bind_chn = 0;
			vb_put_buf(0, in);
		}
		mutex_unlock(&run_lock);
	}
	return 0;
}

static irqreturn_t vpss_int(int irq, void *data)
{
	int handled = 0;

	if (rd(R_INT)) {
		wr(R_INT, 0);
		handled = 1;
	}
	wake_up(&vpss_wq);
	return IRQ_RETVAL(handled);
}

static void queue_flush(u32 g, int c)
{
	struct vpss_chn_q *q = &queues[g][c];
	struct vb_buf *b, *t;

	list_for_each_entry_safe (b, t, &q->q, list) {
		list_del(&b->list);
		vb_put_buf(bind_list(b->bind_id), b);
	}
	q->count = 0;
}

static void vpss_info_init(void)
{
	int g, c;

	wr(R_CTL0, 1);
	wr(R_CTL1, 31);
	wr(R_RESET, 0);
	udelay(100);
	wr(R_RESET, 1);
	udelay(100);
	wr(R_RESET2, 1);
	udelay(100);
	wr(R_RESET2, 0);
	udelay(100);
	for (g = 0; g < N_GRP; g++) {
		mutex_lock(&locks[g]);
		for (c = 0; c < N_CHN; c++)
			queue_flush(g, c);
		memset(grps[g], 0, sizeof(grps[g]));
		mutex_unlock(&locks[g]);
	}
	vpss_isp_init(regs);
}

/* xm_rgn.ko: window n of channel chn of group grp */
int vpss_set_chn_win(u32 grp, u32 chn, u32 n, const u32 *attr)
{
	if (grp >= N_GRP || chn >= N_CHN || n >= N_WIN || !attr ||
	    !grps[grp][G_CREATED]) {
		pr_err("vpss: grp %u is invalid\n", grp);
		return -1;
	}
	mutex_lock(&locks[grp]);
	memcpy(&CW(grp, chn, C_WIN + 8 * n), attr, 8 * 4);
	mutex_unlock(&locks[grp]);
	return 0;
}
EXPORT_SYMBOL(vpss_set_chn_win);

/* xm_rgn.ko: line n of group grp */
int vpss_set_grp_line(u32 grp, u32 n, const u32 *attr)
{
	if (grp >= N_GRP || n >= N_LINE || !attr || !grps[grp][G_CREATED]) {
		pr_err("vpss: grp %u is invalid\n", grp);
		return -1;
	}
	mutex_lock(&locks[grp]);
	memcpy(&grps[grp][G_LINE + 8 * n], attr, 8 * 4);
	mutex_unlock(&locks[grp]);
	return 0;
}
EXPORT_SYMBOL(vpss_set_grp_line);

static int grp_attr(u32 g, const u32 *a)
{
	if (g >= N_GRP || !grps[g][G_CREATED]) {
		pr_err("vpss: grp %u is invalid\n", g);
		return -1;
	}
	mutex_lock(&locks[g]);
	memcpy(&grps[g][G_ATTR], a, 28 * 4);
	vpss_isp_set_attr(g, a[0], a[1], &a[2]);
	mutex_unlock(&locks[g]);
	return 0;
}

static int chn_attr(u32 g, u32 c, const u32 *a)
{
	if (g >= N_GRP || !grps[g][G_CREATED] || c >= N_CHN) {
		pr_err("vpss: grp %u is invalid\n", g);
		return -1;
	}
	/* channels 0..3 SP420 only */
	/* (8192 a side: buffer sizes stay in 32 bits) */
	if ((c <= 3 && a[0] != PIX_SP420) || !a[1] || !a[2] ||
	    a[1] > 8192 || a[2] > 8192) {
		pr_err("vpss: grp %u chn attr is invalid\n", g);
		return -1;
	}
	mutex_lock(&locks[g]);
	memcpy(&CW(g, c, C_PIX), a, 7 * 4);
	mutex_unlock(&locks[g]);
	return 0;
}

/* a queued picture for user space: a copy in a free buffer when bound */
static int get_pic(u32 g, u32 c, u32 *r)
{
	struct vpss_chn_q *q = &queues[g][c];
	struct vb_buf *b, *out = NULL;
	long left;
	u32 n;

	n = 3 * CW(g, c, C_H) * CW(g, c, C_W);
	if (CW(g, c, C_PIX) == PIX_SP420)
		n >>= 1;
	left = wait_event_interruptible_timeout(q->wq, q->count,
						msecs_to_jiffies(r[2]));
	if (left < 0 || (!left && !q->count))
		return VB_ERESTART;
	mutex_lock(&locks[g]);
	if (!q->count) {
		mutex_unlock(&locks[g]);
		return -1;
	}
	b = list_first_entry(&q->q, struct vb_buf, list);
	list_del(&b->list);
	q->count--;
	mutex_unlock(&locks[g]);

	if (CW(g, c, C_BIND)) {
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
	} else {
		out = b;
	}
	if (!out)
		return -1;
	r[4] = out->phys;
	r[5] = out->phys + out->stride * out->height;
	r[6] = out->phys + 2 * out->stride * out->height;
	r[7] = CW(g, c, C_PIX);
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
#define VPSS_GRP_ATTR_R 0xc0805003
#define VPSS_CHN_ATTR 0x40805004
#define VPSS_CHN_ATTR_R 0xc0805005
#define VPSS_CHN_ON 0x40805006
#define VPSS_CHN_OFF 0x40805007
#define VPSS_BIND 0x4080500a
#define VPSS_GRP_CROP 0x4080500b
#define VPSS_CHN_CROP 0x4080500c
#define VPSS_DEPTH 0x4080500d
#define VPSS_GET 0x4080500e
#define VPSS_RELEASE 0x4080500f

static long vpss_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	u32 r[32], g, c;
	long ret;

	switch (cmd) {
	case VPSS_RESET:
		mutex_lock(&run_lock);
		vpss_info_init();
		mutex_unlock(&run_lock);
		return 0;
	case VPSS_START:
	case VPSS_STOP:
		if (copy_from_user(&g, u, 4))
			goto fault;
		if (g >= N_GRP || !grps[g][G_CREATED])
			goto bad;
		mutex_lock(&locks[g]);
		grps[g][G_START] = cmd == VPSS_START;
		if (cmd == VPSS_START)
			grps[g][G_ISP_FULL] = 1;
		mutex_unlock(&locks[g]);
		return 0;
	}
	if (_IOC_SIZE(cmd) != sizeof(r) || copy_from_user(r, u, sizeof(r)))
		goto fault;
	g = r[0];
	c = r[1];
	switch (cmd) {
	case VPSS_CREATE:
		if (g >= N_GRP || grps[g][G_CREATED]) {
			pr_err("vpss: grp %u exists or is invalid\n", g);
			return -1;
		}
		memcpy(&grps[g][G_ATTR], &r[4], 28 * 4);
		if (r[4 + 6] == 1)
			vpss_isp_set_attr(g, r[4], r[5], &r[6]);
		grps[g][G_CREATED] = 1;
		return 0;
	case VPSS_GRP_ATTR:
	case VPSS_GRP_ATTR_R:
		ret = grp_attr(g, &r[4]);
		break;
	case VPSS_CHN_ATTR:
	case VPSS_CHN_ATTR_R:
		ret = chn_attr(g, c, &r[4]);
		break;
	case VPSS_GET:
		if (g >= N_GRP || c >= N_CHN)
			goto bad;
		ret = get_pic(g, c, r);
		if (copy_to_user(u, r, sizeof(r)))
			goto fault_out;
		return ret;
	case VPSS_RELEASE: {
		void *b = vb_find_buf(r[14]);

		if (!b) {
			pr_err("vpss: release of no buffer %#x\n", r[14]);
			return -EINVAL;
		}
		vb_put_buf(0, b);
		return 0;
	}
	default:
		if (g >= N_GRP || !grps[g][G_CREATED] || c >= N_CHN) {
			if (cmd < VPSS_CHN_ON || cmd > VPSS_DEPTH)
				goto unknown;
			goto bad;
		}
		switch (cmd) {
		case VPSS_CHN_ON:
		case VPSS_CHN_OFF:
			mutex_lock(&locks[g]);
			CW(g, c, C_EN) = cmd == VPSS_CHN_ON;
			mutex_unlock(&locks[g]);
			return 0;
		case VPSS_BIND:
			if (CW(g, c, C_DEPTH)) {
				pr_err("vpss: grp %u chn %u has a queue\n", g, c);
				return -1;
			}
			mutex_lock(&locks[g]);
			memcpy(&CW(g, c, C_BIND), &r[4], 3 * 4);
			mutex_unlock(&locks[g]);
			return 0;
		case VPSS_GRP_CROP:
			mutex_lock(&locks[g]);
			memcpy(&grps[g][G_CROP], &r[4], 5 * 4);
			mutex_unlock(&locks[g]);
			return 0;
		case VPSS_CHN_CROP:
			if (r[5] > CW(g, c, C_W) || r[7] > CW(g, c, C_W) - r[5] ||
			    r[6] > CW(g, c, C_H) || r[8] > CW(g, c, C_H) - r[6]) {
				pr_err("vpss: crop out of range\n");
				return -1;
			}
			mutex_lock(&locks[g]);
			memcpy(&CW(g, c, C_CROP), &r[4], 5 * 4);
			mutex_unlock(&locks[g]);
			return 0;
		case VPSS_DEPTH:
			mutex_lock(&locks[g]);
			queue_flush(g, c);
			CW(g, c, C_DEPTH) = r[4];
			mutex_unlock(&locks[g]);
			return 0;
		}
		goto unknown;
	}
	if (cmd == VPSS_GRP_ATTR_R || cmd == VPSS_CHN_ATTR_R)
		if (copy_to_user(u, r, sizeof(r)))
			goto fault_out;
	return ret;
unknown:
	pr_err("vpss: unknown command %#x\n", cmd);
	return 0;
bad:
	pr_err("vpss: grp %u is invalid\n", g);
	return -1;
fault:
	pr_err("vpss: copy_from_user error\n");
	return -1;
fault_out:
	pr_err("vpss: copy_to_user error\n");
	return -1;
}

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

static const char *y_n(u32 v)
{
	return v ? "Y" : "N";
}

static int vpss_show(struct seq_file *s, void *v)
{
	static const char *const pix[] = { "RGB888", "YUV444", "SP420" };
	u32 g;
	int c;

	seq_printf(s, "[VPSS] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_puts(s, "---------------------------------VPSS GRP ATTR--------------------------------------\n");
	seq_puts(s, "GrpID  MaxW  MaxH  PixFmt  3dNrEn  YcNrEn  SpEn  Start  CropEn  CropX  CropY  CropW  CropH\n");
	for (g = 0; g < N_GRP; g++) {
		const u32 *G = grps[g];

		if (G[G_CREATED])
			seq_printf(s, "%-5d  %-4d  %-4d  %-6s  %-6s  %-6s  %-4s  %-5s  %-6s  %-5d  %-5d  %-5d  %-5d\n",
				   g, G[G_MAXW], G[G_MAXH], "SP420",
				   y_n(G[G_3D]), y_n(G[G_YCNR]), y_n(G[G_SP]),
				   y_n(G[G_START]), y_n(G[G_CROP]), G[G_CROP + 1],
				   G[G_CROP + 2], G[G_CROP + 3], G[G_CROP + 4]);
	}
	seq_puts(s, "---------------------------------VPSS GRP PARAM--------------------------------------\n");
	seq_puts(s, "GrpID  TfStr  Sfstr  MdthA  MdthB  IdxMax  IdxMin  Ratc\n");
	for (g = 0; g < N_GRP; g++) {
		const u8 *b = (const u8 *)&grps[g][0];

		if (grps[g][G_CREATED] && grps[g][G_3D])
			seq_printf(s, "%-5d  %-5d  %-5d  %-5d  %-5d  %-6d  %-6d  %-4d\n",
				   g, b[G_PARAM_B], b[G_PARAM_B + 1],
				   b[G_PARAM_B + 2], b[G_PARAM_B + 3],
				   b[G_PARAM_B + 4], b[G_PARAM_B + 5],
				   b[G_PARAM_B + 6]);
	}
	seq_puts(s, "---------------------------------VPSS CHN ATTR--------------------------------------\n");
	seq_puts(s, "GrpID  ChnID  Enable  Width  Height  PixFmt  Mirror  Flip  SrcRat  DstRat\n");
	for (g = 0; g < N_GRP; g++) {
		if (!grps[g][G_CREATED])
			continue;
		for (c = 0; c < N_CHN; c++)
			seq_printf(s, "%-5d  %-5d  %-6s  %-5d  %-6d  %-6s  %-6s  %-4s  %-6d  %-6d\n",
				   g, c, y_n(CW(g, c, C_EN)), CW(g, c, C_W),
				   CW(g, c, C_H),
				   CW(g, c, C_PIX) < 3 ? pix[CW(g, c, C_PIX)] : "",
				   y_n(CW(g, c, C_MIRROR)), y_n(CW(g, c, C_FLIP)),
				   CW(g, c, C_SRC), CW(g, c, C_DST));
	}
	seq_puts(s, "---------------------------------VPSS CHN CROP ATTR---------------------------------\n");
	seq_puts(s, "GrpID  ChnID  CropEn  CropX  CropY  CropW  CropH\n");
	for (g = 0; g < N_GRP; g++) {
		if (!grps[g][G_CREATED])
			continue;
		for (c = 0; c < N_CHN; c++) {
			const u32 *k = &CW(g, c, C_CROP);

			if (k[0] | k[1] | k[2] | k[3] | k[4])
				seq_printf(s, "%-5d  %-5d  %-6s  %-5d  %-5d  %-5d  %-5d\n",
					   g, c, y_n(k[0]), k[1], k[2], k[3], k[4]);
		}
	}
	seq_puts(s, "---------------------------------VPSS GRP INFO--------------------------------------\n");
	seq_puts(s, "GrpID  RecvPic  SrcS  SrcW  SrcH  Timeout  Time\n");
	for (g = 0; g < N_GRP; g++) {
		const u32 *G = grps[g];

		if (G[G_CREATED])
			seq_printf(s, "%-5d  %-7d  %-4d  %-4d  %-4d  %-7d  %-8lld\n",
				   g, G[G_RECV], G[G_SRC_S], G[G_SRC_W],
				   G[G_SRC_H], G[G_TIMEOUT],
				   *(const long long *)&G[G_TIME]);
	}
	seq_puts(s, "---------------------------------VPSS CHN INFO--------------------------------------\n");
	seq_puts(s, "GrpID  ChnID  FrmRate  VBSucc  VBFail  SendCnt\n");
	for (g = 0; g < N_GRP; g++) {
		if (!grps[g][G_CREATED])
			continue;
		for (c = 0; c < N_CHN; c++)
			if (CW(g, c, C_SEND))
				seq_printf(s, "%-5d  %-5d  %-7d  %-6d  %-6d  %-6d\n",
					   g, c, CW(g, c, C_RATE),
					   CW(g, c, C_VB_OK), CW(g, c, C_VB_FAIL),
					   CW(g, c, C_SEND));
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

static int __init xm8520d_vpss_init(void)
{
	int ret, g, c, s, n;

	BUILD_BUG_ON(G_IMG + IMG_WORDS > GRP_WORDS);
	BUILD_BUG_ON(G_CHN(N_CHN - 1) + C_DEPTH >= G_IMG);
	for (s = 1; s <= MAX_FPS; s++)
		for (n = 1; n <= MAX_FPS; n++)
			frc[s - 1][n - 1] = frc_mask(s, n);
	grps = vzalloc(sizeof(*grps) * N_GRP);
	if (!grps)
		return -ENOMEM;
	for (g = 0; g < N_GRP; g++) {
		mutex_init(&locks[g]);
		for (c = 0; c < N_CHN; c++) {
			INIT_LIST_HEAD(&queues[g][c].q);
			init_waitqueue_head(&queues[g][c].wq);
		}
	}
	regs = ioremap(VPSS_BASE, VPSS_SIZE);
	if (!regs) {
		ret = -ENOMEM;
		goto free;
	}
	vpss_info_init();
	if (!proc_create("umap/vpss", 0, NULL, &vpss_proc_fops))
		pr_err("vpss: create proc fail\n");
	ret = misc_register(&vpss_misc);
	if (ret) {
		pr_err("vpss: register device failed\n");
		goto proc;
	}
	ret = request_irq(VPSS_IRQ, vpss_int, 0, "vpss", NULL);
	if (ret) {
		pr_err("vpss: irq %d failed\n", VPSS_IRQ);
		goto misc;
	}
	thread = kthread_run(vpss_thread, NULL, "vpss");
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
free:
	vfree(grps);
	return ret;
}

static void __exit xm8520d_vpss_exit(void)
{
	int g, c;

	if (thread)
		kthread_stop(thread);
	misc_deregister(&vpss_misc);
	free_irq(VPSS_IRQ, NULL);
	iounmap(regs);
	remove_proc_entry("umap/vpss", NULL);
	for (g = 0; g < N_GRP; g++)
		for (c = 0; c < N_CHN; c++)
			queue_flush(g, c);
	vfree(grps);
}

module_init(xm8520d_vpss_init);
module_exit(xm8520d_vpss_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D DVR video processing, compatible with xm_vpss.ko");
