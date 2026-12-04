// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_vi: the XM8521DV200 DVR's video capture (/dev/vi), a drop-in
 * replacement for its xm_vi.ko (built as open_vi.ko).
 *
 * The capture block at 0x30000000 (2 MiB) stores nine channels' pictures
 * in memory. Each channel c has
 *
 *   a store block S = 0x20000 + (c & 3) * 0x4000 + (c >> 2) * 0x1000
 *                     (channel 8: 0x30000)
 *     +0x00 / +0x10   Y / C start, (phys - 0x80000000) >> 4, for NV12
 *                     (SP420); +0x80 / +0x90 the last lines'
 *     +0x20..+0x2c    the line stride >> 4    +0x34  1 stores the next frame
 *     +0x58 / +0x5c   the luma size >> 4 / >> 5
 *     +0x200 / +0x208 differ when the frame came whole
 *     +0x2000         2 idle, 3 a compressed (COMP2, COMP8) frame armed;
 *                     +0x2060.. its addresses, +0x2004 its overrun,
 *                     +0x20d8 / +0x20dc its code lengths, +0x20e0 1 done
 *   a control block P = 0x100000 + c * 0x10000
 *     +0x00           the test picture (+0x80..+0x8c, +0x04 its sizes)
 *     +0x98..+0xa4    the capture window      +0x4000.. the scaler
 *     +0x5018         the lines a compressed frame had
 *     +0x6008         non-zero while there is a signal
 *     +0x604c         A, the frame is done    +0x605c  B, arm the next one
 *     +0x6050         the channel's interrupts, +0x6054 3/4 of its lines
 *
 * IRQs 69 and 70 both run the one handler over all nine channels. At B a
 * buffer is taken for the frame to come, if the frame-rate control keeps
 * it, and the store is armed with it; at A the frame stored is checked and
 * handed on: to the VO channel it is bound to (id 15), to a queue user
 * space reads (when it has a depth), or to the bound module's VB list (8
 * VPSS, 7 VENC, 17 var; else the free list). Frames are only taken while
 * /dev/vi is open. A channel can also feed a second, "minor" stream with
 * the frames the main one drops.
 *
 * The frame-rate control keeps n frames of every s by a mask whose bit
 * (chn + interrupt count) % s says whether to keep one; the masks are the
 * vendor's table, which is the Euclidean rhythm computed by frc_mask().
 *
 * ioctls (a 4-byte channel, or an 80-byte record {word 0 dev, 1 chn, 2
 * timeout, 4.. the values}):
 *   0x5600      forget every setting          0x40045603/4  start / stop
 *   0x40505601  a device's attributes (16 words; word 0 is the mode)
 *   0x40505602  a channel's attributes {x, y, w, h, pixel format, dst w,
 *               dst h, mirror, flip, src fps, dst fps, scan mode}
 *   0x4004560c/d  the channel's interrupts on / off
 *   0x40505605  bind {id, dev, chn} (chn + 100: the minor stream's)
 *   0x40505606  the queue depth (drops what is queued)
 *   0x40505607  a queued frame, waiting timeout ms; when the channel is
 *               bound the frame is copied into a free VB buffer and the
 *               original goes on to the bound module
 *   0x40505608  a frame back (word 14, checked here to be a VB buffer;
 *               theirs takes it on trust)
 *   0x40505609  nothing               0x4050560a  the crop {en, x, y, w, h}
 *   0x4050560b  the test picture      0x4050560e  the minor stream {w at 9,
 *               h at 10, fps at 14}
 * /proc/umap/vi shows the settings and counters as theirs does.
 *
 * VI_CHIP=xm8521dv200 (the default, and so far the only one).
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <asm/cacheflush.h>

int vb_get_buf(u32 list, u32 size, void **buf, int ms);
int vb_put_buf(u32 list, void *buf);
void *vb_find_buf(u32 addr);
int vo_get_buf(u32 dev, u32 chn, void **buf);
int vo_put_buf(u32 dev, u32 chn, void *buf, int show);
void clk_get_pts(u64 *pts); /* the kernel's (mach-xm530) */

#define VI_BASE 0x30000000
#define VI_SIZE 0x200000
#define VI_IRQ0 69
#define VI_IRQ1 70
#define N_CHN 9
#define N_DEV 4
#define MINOR_CHN 100
#define BIND_VO 15
#define MAX_FPS 30
#define VB_ERESTART (-512)

/* global registers */
#define R_COMP_EN 0x0c /* bit per channel (in comp_bit[]): COMP2 */
#define R_WIDE 0x10 /* bit per channel 0..3: wider than 2048 */
#define R_RESET 0x100c /* a 0 bit resets that channel */

/* the control block */
#define P(c) (0x100000 + (c) * 0x10000)
#define P_TP 0x0000
#define P_WIN_X0 0x0098
#define P_WIN_X1 0x009c
#define P_WIN_Y0 0x00a0
#define P_WIN_Y1 0x00a4
#define P_SCALE 0x4000
#define P_LINES 0x5010
#define P_LINES_SEEN 0x5018
#define P_SCAN0 0x6000
#define P_SCAN1 0x6004
#define P_SIGNAL 0x6008
#define P_6040 0x6040
#define P_6044 0x6044
#define P_DONE 0x604c /* A */
#define P_ARM 0x605c /* B */
#define P_INT_EN 0x6050
#define P_LINES34 0x6054

/* the store block */
#define S_Y 0x00
#define S_C 0x10
#define S_STRIDE 0x20 /* 4 words */
#define S_FLIP 0x30
#define S_ARM 0x34
#define S_38 0x38
#define S_54 0x54
#define S_LSIZE 0x58
#define S_CSIZE 0x5c
#define S_Y_END 0x80
#define S_C_END 0x90
#define S_MARK0 0x200
#define S_MARK1 0x208
#define S_MODE 0x2000
#define S_OVERRUN 0x2004
#define S_K_C 0x2060
#define S_K_C2 0x2064
#define S_K_Y 0x2068
#define S_K_C3 0x2070
#define S_K_C4 0x2074
#define S_K_Y2 0x2078
#define S_K_DBG0 0x20b0
#define S_K_DBG1 0x20b8
#define S_K_CLEN 0x20d8
#define S_K_YLEN 0x20dc
#define S_K_DONE 0x20e0

enum { PIX_SP420, PIX_COMP2, PIX_COMP8 };

static const u32 store_off[N_CHN] = {
	0x20000, 0x24000, 0x28000, 0x2c000,
	0x21000, 0x25000, 0x29000, 0x2d000, 0x30000,
};
static const u8 comp_bit[N_CHN] = { 0, 2, 4, 6, 1, 3, 5, 7, 8 };

/* the media modules' frame buffer (the XM8521DV200 vb.ko's descriptor);
 * vi keeps a frame's "came whole" in the last word */
struct vb_buf {
	struct list_head list;
	u32 all[2];
	u32 phys, size;
	u32 stride, width, height;
	u32 pix;
	u32 ref, w11;
	u64 pts;
	u32 bind_id, bind_dev, bind_chn;
	u32 valid;
};

struct scaler {
	u32 v[10]; /* to P_SCALE: +4..+0x18 v[0..5], +0 v[6], +0x28 v[7],
		      +0x1c v[8], +0x20 v[9] */
};

struct vi_chn {
	/* the test picture: total w, h, valid w, h, +4, enable */
	u32 tp[6];
	/* attributes */
	u32 x, y, capw, caph, pix, dstw, dsth, mirror, flip;
	u32 src_fps, dst_fps, scan;
	u32 crop_en, crop_x, crop_y, crop_w, crop_h;
	/* status */
	u64 last_pts;
	u32 frm_time;
	u32 vb_succ, vb_fail, vb_dup, overr, error;
	u32 int_cnt, send_cnt, last_addr, now_addr, next_addr;
	u32 ylen, clen;
	struct scaler sc;
	u32 bind[3];
	u32 size;
	u32 enable, int_en;
	struct list_head q;
	u32 count, depth;
	/* the minor stream */
	u32 mw, mh, mfps;
	struct scaler msc;
	u32 mbind[3];
	u32 msize, menable;
};

static void __iomem *regs;
static DEFINE_SPINLOCK(vi_lock);
static struct vi_chn chns[N_CHN];
static wait_queue_head_t waits[N_CHN];
static u32 devs[N_DEV][16];
static atomic_t open_count = ATOMIC_INIT(0);
/* the buffers in flight: being stored, armed */
static struct vb_buf *now[N_CHN], *next[N_CHN];
static u32 frc[MAX_FPS][MAX_FPS];

static void wr(u32 off, u32 v)
{
	writel(v, regs + off);
}

static u32 rd(u32 off)
{
	return readl(regs + off);
}

/*
 * Keep n frames of s: s split into n runs as evenly as can be, the longer
 * ones placed by the same rule one level down, each run's first frame kept
 * (the MSB is the first frame). This is the vendor's frtc_table.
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

static u32 frc_keep(u32 s, u32 n)
{
	if (s < 1 || s > MAX_FPS || n < 1 || n > MAX_FPS)
		return 0;
	return frc[s - 1][n - 1];
}

/* the list a frame bound to a module goes to */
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

static u32 gcd(u32 a, u32 b)
{
	while (b) {
		u32 t = a % b;

		a = b;
		b = t;
	}
	return a;
}

/*
 * The scaler's setting for src to dst columns: the ratio in 1/1024ths (at
 * least 1024 in the source), its integer part and remainder and the
 * reciprocal in 1/2^18ths. half: dst is under half of src, which is
 * twice the main stream's; the step is then over src / 2.
 */
static void scaler_set(struct scaler *s, u32 src, u32 dst, bool half)
{
	u32 g, d, n, rc;

	memset(s, 0, sizeof(*s));
	if (src == dst) {
		d = n = 1024;
		s->v[2] = 1;
		s->v[3] = 0;
		rc = 256;
	} else {
		if (half)
			src >>= 1;
		g = gcd(src, dst);
		d = dst / g;
		n = src / g;
		if (n <= 1024) {
			u32 f = 1024 / n;

			n *= f;
			d *= f;
			if (n < 1024) {
				n *= 2;
				d *= 2;
			}
		}
		if (half) {
			s->v[2] = 2 * n / d;
			s->v[3] = n - d * ((2 * n / d) >> 1);
		} else {
			s->v[2] = n / d;
			s->v[3] = n % d;
		}
		rc = ((d >> 1) + 0x40000) / d;
	}
	s->v[0] = d;
	s->v[1] = n;
	s->v[4] = rc;
	s->v[5] = d * rc <= 0x40000;
	s->v[6] = 1;
	s->v[7] = half;
}

static void scaler_write(int c, const struct scaler *s)
{
	u32 b = P(c) + P_SCALE;

	wr(b + 0x04, s->v[0]);
	wr(b + 0x08, s->v[1]);
	wr(b + 0x0c, s->v[2]);
	wr(b + 0x10, s->v[3]);
	wr(b + 0x14, s->v[4]);
	wr(b + 0x18, s->v[5]);
	wr(b + 0x28, s->v[7]);
	wr(b + 0x00, s->v[6]);
	wr(b + 0x1c, s->v[8]);
	wr(b + 0x20, s->v[9]);
}

/* a frame not handed on: back to its VO channel or the free list */
static void frame_drop(struct vb_buf *b)
{
	if (b->bind_id == BIND_VO) {
		vo_put_buf(b->bind_dev, b->bind_chn, b, 0);
	} else {
		b->bind_id = b->bind_dev = b->bind_chn = 0;
		vb_put_buf(0, b);
	}
}

static void queue_flush(struct vi_chn *ch)
{
	struct vb_buf *b, *t;

	list_for_each_entry_safe (b, t, &ch->q, list) {
		list_del(&b->list);
		vb_put_buf(bind_list(b->bind_id), b);
	}
	ch->count = 0;
}

/* A: the frame stored is done */
static void frame_done(int c, u64 pts)
{
	struct vi_chn *ch = &chns[c];
	u32 st = store_off[c];
	struct vb_buf *last;

	wr(P(c) + P_DONE, 0);
	last = now[c];
	now[c] = next[c];
	next[c] = NULL;

	if (last) {
		if (ch->pix == PIX_COMP2) {
			if (rd(st + S_OVERRUN) || rd(st + S_OVERRUN)) {
				ch->overr++;
				last->valid = 0;
			}
			if (last->height != rd(P(c) + P_LINES_SEEN)) {
				printk("%d : %d, %d, !=  %d, %d ~ %d, %d\n", c,
				       rd(P(c) + P_LINES),
				       rd(P(c) + P_LINES_SEEN), last->width,
				       last->height, rd(st + S_K_DBG0),
				       rd(st + S_K_DBG1));
				ch->error++;
				last->valid = 0;
			}
		}
		if (last->valid != 1) {
			frame_drop(last);
		} else {
			last->pts = pts;
			if (last->bind_id == BIND_VO) {
				vo_put_buf(last->bind_dev, last->bind_chn, last,
					   1);
			} else if (ch->depth) {
				list_add_tail(&last->list, &ch->q);
				if (++ch->count > ch->depth) {
					struct vb_buf *o = list_first_entry(
						&ch->q, struct vb_buf, list);

					list_del(&o->list);
					ch->count--;
					vb_put_buf(bind_list(o->bind_id), o);
				}
				wake_up_interruptible(&waits[c]);
			} else {
				vb_put_buf(bind_list(last->bind_id), last);
			}
			ch->send_cnt++;
			ch->ylen = rd(st + S_K_YLEN);
			ch->clen = rd(st + S_K_CLEN);
		}
	}

	wr(st + S_ARM, 0);
	wr(st + S_MODE, 2);
	if (now[c]) {
		struct vb_buf *b = now[c];
		u32 m0 = 0, m1 = 0;

		if (ch->pix == PIX_SP420) {
			m0 = rd(st + S_MARK0);
			m1 = rd(st + S_MARK1);
		}
		if (m0 != m1)
			b->valid = 1;
		else
			b->valid = ch->pix == PIX_COMP2 &&
				   rd(st + S_K_DONE) == 1;
		if (!rd(P(c) + P_SIGNAL))
			b->valid = 0;
	}
	ch->last_addr = last ? last->phys : 0;
	ch->now_addr = now[c] ? now[c]->phys : 0;
	ch->frm_time = (u32)pts - (u32)ch->last_pts;
	ch->last_pts = pts;
}

/* B: arm the store with a buffer for the frame to come, if it is kept */
static void frame_arm(int c)
{
	struct vi_chn *ch = &chns[c];
	u32 st = store_off[c];
	struct vb_buf *b;
	const struct scaler *sc;
	u32 w, h, stride, sz, y;
	int sel = 0;

	wr(P(c) + P_ARM, 0);
	if (next[c]) {
		frame_drop(next[c]);
		next[c] = NULL;
		ch->vb_dup++;
	}
	ch->int_cnt++;

	if (ch->src_fps) {
		u32 bit = (c + ch->int_cnt) % ch->src_fps;

		if (frc_keep(ch->src_fps, ch->dst_fps) & (1u << bit))
			sel = 1;
		else if (ch->menable)
			sel = 2;
	}
	if (sel && ch->enable && atomic_read(&open_count) > 0) {
		void *nb = NULL;
		int r;

		if (ch->bind[0] == BIND_VO)
			r = vo_get_buf(ch->bind[1], ch->bind[2], &nb);
		else
			r = vb_get_buf(0, sel == 1 ? ch->size : ch->msize, &nb,
				       0);
		if (r)
			ch->vb_fail++;
		else
			ch->vb_succ++;
		next[c] = r ? NULL : nb;
	}
	b = next[c];
	if (!b) {
		wr(st + S_ARM, 0);
		wr(st + S_MODE, 2);
		ch->next_addr = 0;
		return;
	}

	b->pix = ch->pix;
	if (sel == 1) {
		sc = &ch->sc;
		b->bind_id = ch->bind[0];
		b->bind_dev = ch->bind[1];
		b->bind_chn = ch->bind[2];
		w = ch->crop_en ? ch->crop_w : ch->dstw;
		h = ch->crop_en ? ch->crop_h : ch->dsth;
	} else {
		sc = &ch->msc;
		b->bind_id = ch->mbind[0];
		b->bind_dev = ch->mbind[1];
		b->bind_chn = ch->mbind[2];
		w = ch->mw;
		h = ch->mh;
	}
	stride = ch->pix == PIX_COMP2 ? ALIGN(w, 4) : ALIGN(w, 16);
	b->stride = stride;
	b->width = w;
	b->height = h;

	wr(st + S_ARM, 0);
	wr(st + S_MODE, 2);
	scaler_write(c, sc);
	sz = stride * h;
	y = b->phys - 0x80000000u;
	if (ch->pix) {
		wr(st + S_K_Y, y >> 4);
		wr(st + S_K_Y2, (y + 0x10) >> 4);
		wr(st + S_K_C, (y + 0x20) >> 4);
		wr(st + S_K_C2, (y + 0x20 + sz) >> 4);
		wr(st + S_K_C3, (y + 0x20 + sz) >> 4);
		wr(st + S_K_C4, (y + 0x20 + sz + sz / 2) >> 4);
		wr(st + S_MODE, 3);
	} else {
		wr(st + S_STRIDE + 0x0, stride >> 4);
		wr(st + S_STRIDE + 0x4, stride >> 4);
		wr(st + S_STRIDE + 0x8, stride >> 4);
		wr(st + S_STRIDE + 0xc, stride >> 4);
		wr(st + S_Y, y >> 4);
		wr(st + S_C, (y + sz) >> 4);
		wr(st + S_Y_END, (y + sz - stride) >> 4);
		wr(st + S_C_END, (y + sz - stride + sz / 2) >> 4);
		wr(st + S_LSIZE, sz >> 4);
		wr(st + S_CSIZE, sz >> 5);
		wr(st + S_ARM, 1);
	}
	ch->next_addr = b->phys;
}

static irqreturn_t vi_int(int irq, void *dev)
{
	unsigned long flags;
	int c, handled = 0;
	u64 pts;

	clk_get_pts(&pts);
	spin_lock_irqsave(&vi_lock, flags);
	for (c = 0; c < N_CHN; c++) {
		if (rd(P(c) + P_DONE)) {
			frame_done(c, pts);
			handled = 1;
		}
		if (rd(P(c) + P_ARM)) {
			frame_arm(c);
			handled = 1;
		}
	}
	spin_unlock_irqrestore(&vi_lock, flags);
	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static void vi_info_init(void)
{
	unsigned long flags;
	int c;

	spin_lock_irqsave(&vi_lock, flags);
	memset(devs, 0, sizeof(devs));
	for (c = 0; c < N_CHN; c++) {
		/* theirs forgets the queued frames; they go back here */
		if (chns[c].q.next)
			queue_flush(&chns[c]);
		memset(&chns[c], 0, sizeof(chns[c]));
		INIT_LIST_HEAD(&chns[c].q);
	}
	spin_unlock_irqrestore(&vi_lock, flags);
}

struct vi_chn_attr {
	u32 x, y, capw, caph, pix, dstw, dsth, mirror, flip;
	u32 src_fps, dst_fps, scan;
};

/* a frame's bytes as captured: COMP2 packs to 4 and carries 32 bytes more */
static u32 frame_size(u32 pix, u32 w, u32 h)
{
	if (pix == PIX_COMP2)
		return ((3 * h * ALIGN(w, 4)) >> 1) + 32;
	return (3 * h * ALIGN(w, 16)) >> 1;
}

static int vi_set_chn_attr(u32 c, const u32 *a)
{
	const struct vi_chn_attr *at = (const void *)a;
	struct vi_chn *ch = &chns[c];
	u32 st = store_off[c], v;
	unsigned long flags;

	spin_lock_irqsave(&vi_lock, flags);
	wr(R_RESET, ~(1u << c) & 0x1ff);
	udelay(1);
	wr(R_RESET, 0x1ff);
	udelay(1);
	/* (8192 a side: the sizes below stay in 32 bits) */
	if (at->dstw > at->capw || at->dsth != at->caph ||
	    at->capw > 8192 || at->caph > 8192) {
		spin_unlock_irqrestore(&vi_lock, flags);
		pr_err("vi: not support destsize [%d, %d]->[%d, %d]\n",
		       at->capw, at->caph, at->dstw, at->dsth);
		return -1;
	}
	ch->crop_en = ch->crop_x = ch->crop_y = ch->crop_w = ch->crop_h = 0;
	ch->x = at->x;
	ch->y = at->y;
	ch->capw = at->capw;
	ch->caph = at->caph;
	ch->pix = at->pix;
	ch->dstw = at->dstw;
	ch->dsth = at->dsth;
	ch->mirror = at->mirror;
	ch->flip = at->flip;
	ch->src_fps = at->src_fps;
	ch->dst_fps = at->dst_fps;
	ch->scan = at->scan;

	v = rd(R_WIDE);
	if (at->dstw > 2048 && c <= 3)
		wr(R_WIDE, v | 1u << c);
	else
		wr(R_WIDE, v & ~(1u << c));
	v = rd(R_COMP_EN);
	if (at->pix == PIX_COMP2) {
		ch->size = frame_size(PIX_COMP2, at->dstw, at->dsth);
		wr(R_COMP_EN, v | 1u << comp_bit[c]);
	} else {
		ch->size = frame_size(at->pix, at->dstw, at->dsth);
		wr(R_COMP_EN, v & ~(1u << comp_bit[c]));
	}
	ch->tp[5] = 0;
	wr(P(c) + P_TP, 0);
	wr(P(c) + P_WIN_X0, at->x);
	wr(P(c) + P_WIN_Y0, at->y);
	wr(P(c) + P_WIN_X1, at->x + at->capw);
	wr(P(c) + P_WIN_Y1, at->y + at->caph);

	wr(st + S_ARM, 0);
	wr(st + S_54, 1);
	wr(st + S_38, 0);
	wr(st + S_Y, 0);
	wr(st + S_C, 0);
	wr(st + S_Y_END, 0);
	wr(st + S_C_END, 0);
	wr(st + S_STRIDE + 0x0, 0);
	wr(st + S_STRIDE + 0x4, 0);
	wr(st + S_STRIDE + 0x8, 0);
	wr(st + S_STRIDE + 0xc, 0);
	wr(st + S_FLIP, 4 * at->mirror | 2 * at->flip | at->mirror);
	wr(st + S_MODE, 2);
	/* the compressed store's set-up, as theirs */
	wr(st + 0x2080, 1);
	wr(st + 0x2084, 1);
	wr(st + 0x207c, 1);
	wr(st + 0x205c, 128);
	wr(st + 0x206c, 128);
	wr(st + 0x2088, 341);
	wr(st + 0x208c, 205);
	wr(st + 0x2090, 256);
	wr(st + 0x2094, 73);
	wr(st + 0x2098, 341);
	wr(st + 0x209c, 51);
	wr(st + 0x20a0, 51);
	wr(st + 0x20a4, 51);
	wr(st + 0x20a8, 0x0e040503);
	wr(st + 0x20ac, 0x14141403);
	if (at->scan) {
		wr(P(c) + P_SCAN0, 0);
		wr(P(c) + P_SCAN1, 0xffffffff);
	} else {
		wr(P(c) + P_SCAN0, 1);
		wr(P(c) + P_SCAN1, 1);
	}
	wr(P(c) + P_6044, 5);
	wr(P(c) + P_6040, 1);
	wr(P(c) + P_LINES34, (3 * at->dsth) >> 2);
	wr(P(c) + P_INT_EN, 1);
	ch->int_en = 1;

	if (at->capw != at->dstw && at->capw >= 16 * at->dstw) {
		spin_unlock_irqrestore(&vi_lock, flags);
		pr_err("vi: not support destsize %d -> %d\n", at->capw,
		       at->dstw);
		return -1;
	}
	scaler_set(&ch->sc, at->capw, at->dstw, false);
	spin_unlock_irqrestore(&vi_lock, flags);
	return 0;
}

static int vi_set_minor(u32 c, u32 w, u32 h, u32 fps)
{
	struct vi_chn *ch = &chns[c];
	unsigned long flags;
	bool half;

	spin_lock_irqsave(&vi_lock, flags);
	if (w > ch->capw || h != ch->caph) {
		spin_unlock_irqrestore(&vi_lock, flags);
		pr_err("vi: not support destsize [%d, %d]->[%d, %d]\n",
		       ch->capw, ch->caph, w, h);
		return -1;
	}
	ch->mh = h;
	ch->mw = w;
	ch->menable = 1;
	ch->mfps = fps;
	ch->msize = (3 * h * ALIGN(w, 16)) >> 1;
	if (ch->pix == PIX_COMP2)
		ch->msize += 32;
	if (w != ch->capw && ch->capw >= 16 * w) {
		spin_unlock_irqrestore(&vi_lock, flags);
		pr_err("vi: not support destsize %d -> %d\n", ch->capw, w);
		return -1;
	}
	half = w != ch->capw && w < ch->dstw && 2 * ch->dstw == ch->capw;
	scaler_set(&ch->msc, ch->capw, w, half);
	spin_unlock_irqrestore(&vi_lock, flags);
	return 0;
}

/* the frame for user space: a copy in a free buffer when bound */
static int vi_get_frame(u32 c, u32 *r)
{
	struct vi_chn *ch = &chns[c];
	struct vb_buf *b, *out = NULL;
	unsigned long flags;
	long left;
	u32 n;

	n = (3 * ch->dsth * ch->dstw) >> 1;
	if (ch->pix == PIX_COMP2)
		n += 32;
	left = wait_event_interruptible_timeout(waits[c], ch->count,
						msecs_to_jiffies(r[2]));
	if (left < 0)
		return VB_ERESTART;
	if (!left && !ch->count)
		return VB_ERESTART;

	spin_lock_irqsave(&vi_lock, flags);
	if (!ch->count) {
		spin_unlock_irqrestore(&vi_lock, flags);
		return -1;
	}
	b = list_first_entry(&ch->q, struct vb_buf, list);
	list_del(&b->list);
	ch->count--;
	spin_unlock_irqrestore(&vi_lock, flags);

	if (ch->bind[0]) {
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
	r[5] = out->phys + out->width * out->height;
	r[6] = out->phys + 2 * out->width * out->height;
	r[7] = ch->pix;
	r[8] = out->stride;
	r[9] = out->width;
	r[10] = out->height;
	r[12] = (u32)out->pts;
	r[13] = (u32)(out->pts >> 32);
	r[14] = (u32)(uintptr_t)out;
	return 0;
}

#define VI_RESET 0x5600
#define VI_START 0x40045603
#define VI_STOP 0x40045604
#define VI_INT_ON 0x4004560c
#define VI_INT_OFF 0x4004560d
#define VI_DEV_ATTR 0x40505601
#define VI_CHN_ATTR 0x40505602
#define VI_BIND 0x40505605
#define VI_DEPTH 0x40505606
#define VI_GET_FRAME 0x40505607
#define VI_PUT_FRAME 0x40505608
#define VI_NOP 0x40505609
#define VI_CROP 0x4050560a
#define VI_TEST_PIC 0x4050560b
#define VI_MINOR 0x4050560e

static long vi_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	unsigned long flags;
	struct vi_chn *ch;
	u32 r[20];
	u32 c;
	int ret = 0, i;

	switch (cmd) {
	case VI_RESET:
		vi_info_init();
		return 0;
	case VI_START:
	case VI_STOP:
	case VI_INT_ON:
	case VI_INT_OFF:
		if (copy_from_user(&c, u, sizeof(c))) {
			pr_err("vi_ioctl: copy_from_user error.\n");
			return -1;
		}
		if (c >= N_CHN)
			return -1;
		ch = &chns[c];
		spin_lock_irqsave(&vi_lock, flags);
		if (cmd == VI_START) {
			ch->enable = 1;
		} else if (cmd == VI_STOP) {
			ch->enable = 0;
		} else {
			ch->int_en = cmd == VI_INT_ON;
			wr(P(c) + P_INT_EN, ch->int_en);
		}
		spin_unlock_irqrestore(&vi_lock, flags);
		/* stopping waits a little for the frames in flight */
		for (i = 0; cmd == VI_STOP && i < 6; i++) {
			if (!(ch->last_addr | ch->now_addr | ch->next_addr))
				break;
			schedule_timeout_interruptible(msecs_to_jiffies(40));
		}
		return 0;
	case VI_DEV_ATTR:
	case VI_CHN_ATTR:
	case VI_BIND:
	case VI_DEPTH:
	case VI_GET_FRAME:
	case VI_PUT_FRAME:
	case VI_NOP:
	case VI_CROP:
	case VI_TEST_PIC:
	case VI_MINOR:
		break;
	default:
		pr_err("vi_ioctl: cmd error\n");
		return 0;
	}

	if (copy_from_user(r, u, sizeof(r))) {
		pr_err("vi_ioctl: copy_from_user error.\n");
		return -1;
	}
	c = r[1];
	switch (cmd) {
	case VI_DEV_ATTR:
		if (r[0] >= N_DEV)
			return -1;
		spin_lock_irqsave(&vi_lock, flags);
		memcpy(devs[r[0]], &r[4], sizeof(devs[0]));
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	case VI_NOP:
		return 0;
	case VI_PUT_FRAME: {
		void *b = vb_find_buf(r[14]);

		if (!b) {
			pr_err("vi: %#x is not a frame\n", r[14]);
			return -1;
		}
		vb_put_buf(0, b);
		return 0;
	}
	case VI_BIND:
		spin_lock_irqsave(&vi_lock, flags);
		if (c < N_CHN) {
			if (chns[c].depth) {
				spin_unlock_irqrestore(&vi_lock, flags);
				pr_err("vi: bind/unbind need depth is 0");
				return -1;
			}
			memcpy(chns[c].bind, &r[4], sizeof(chns[c].bind));
		} else if (c - MINOR_CHN < N_CHN) {
			memcpy(chns[c - MINOR_CHN].mbind, &r[4],
			       sizeof(chns[0].mbind));
		}
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	}

	if (c >= N_CHN)
		return -1;
	ch = &chns[c];
	switch (cmd) {
	case VI_CHN_ATTR:
		return vi_set_chn_attr(c, &r[4]);
	case VI_DEPTH:
		spin_lock_irqsave(&vi_lock, flags);
		queue_flush(ch);
		ch->depth = r[4];
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	case VI_GET_FRAME:
		ret = vi_get_frame(c, r);
		if (copy_to_user(u, r, sizeof(r))) {
			pr_err("vi_ioctl: copy_to_user error.\n");
			return -1;
		}
		return ret;
	case VI_CROP: {
		u32 st = store_off[c], w, h;

		if (r[5] > ch->dstw || r[7] > ch->dstw - r[5] ||
		    r[6] > ch->dsth || r[8] > ch->dsth - r[6]) {
			printk("vi: crop out of range\n");
			return -1;
		}
		spin_lock_irqsave(&vi_lock, flags);
		ch->crop_en = r[4];
		ch->crop_x = r[5];
		ch->crop_y = r[6];
		ch->crop_w = r[7];
		ch->crop_h = r[8];
		wr(st + S_ARM, 0);
		w = r[4] ? r[7] : ch->dstw;
		h = r[4] ? r[8] : ch->dsth;
		ch->size = frame_size(ch->pix, w, h);
		wr(P(c) + P_LINES34, (3 * h) >> 2);
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	}
	case VI_TEST_PIC:
		spin_lock_irqsave(&vi_lock, flags);
		memcpy(ch->tp, &r[4], sizeof(ch->tp));
		wr(P(c) + P_TP, 0);
		wr(P(c) + 0x80, r[4]);
		wr(P(c) + 0x84, r[5]);
		wr(P(c) + 0x88, r[6]);
		wr(P(c) + 0x8c, r[7]);
		wr(P(c) + 0x04, r[8]);
		wr(P(c) + P_TP, r[9] | 2);
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	case VI_MINOR:
		return vi_set_minor(c, r[9], r[10], r[14]);
	}
	return 0;
}

static const char *const pix_name[] = { "SP420", "COMP2", "COMP8" };

static const char *yes_no(u32 v)
{
	return v ? "Y" : "N";
}

static int vi_show(struct seq_file *m, void *v)
{
	int c;

	seq_printf(m, "[VI] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_printf(m, "--------------------------VI DEV ATTR---------------------------------------------------------\n");
	seq_printf(m, "Dev\tMode\n");
	seq_printf(m, "%-3d  %-4d\n", 0, devs[0][0]);
	seq_printf(m, "--------------------------VI PHYCHN ATTR------------------------------------------------------\n");
	seq_printf(m, "PhyChn  CapX  CapY  CapW  CapH  DstW  DstH  Mirror  Flip  IntEn  StEn  PixFom  ScanMode  SrcRat  DstRat\n");
	for (c = 0; c < N_CHN; c++) {
		struct vi_chn *ch = &chns[c];

		seq_printf(m, "%-6d  %-4d  %-4d  %-4d  %-4d  %-4d  %-4d  ", c,
			   ch->x, ch->y, ch->capw, ch->caph, ch->dstw,
			   ch->dsth);
		seq_printf(m, "%-6s  %-4s  %-5s  %-4s  %-6s  %-8d  %-6d  %-6d\n",
			   yes_no(ch->mirror), yes_no(ch->flip), yes_no(ch->int_en),
			   yes_no(ch->enable),
			   ch->pix < ARRAY_SIZE(pix_name) ? pix_name[ch->pix] :
							    "",
			   ch->scan, ch->src_fps, ch->dst_fps);
	}
	seq_printf(m, "--------------------------VI PHYCHN MINOR ATTR------------------------------------------------------\n");
	seq_printf(m, "PhyChn  DstW  DstH  DstRat\n");
	for (c = 0; c < N_CHN; c++)
		if (chns[c].menable)
			seq_printf(m, "%-6d  %-4d  %-4d  %-6d\n", c, chns[c].mw,
				   chns[c].mh, chns[c].mfps);
	seq_printf(m, "--------------------------VI PHYCHN CROP-----------------------------------------------------\n");
	seq_printf(m, "PhyChn  CropEn  CropX  CropY  CropW  CropH\n");
	for (c = 0; c < N_CHN; c++)
		if (chns[c].crop_en)
			seq_printf(m, "%-6d  %-6s  %-5d  %-5d  %-5d  %-5d\n", c,
				   "Y", chns[c].crop_x, chns[c].crop_y,
				   chns[c].crop_w, chns[c].crop_h);
	seq_printf(m, "--------------------------VI TEST PICTURE------------------------------------------------------\n");
	seq_printf(m, "PhyChn  TestEn  TotalW  TotalH  ValidW  ValidH\n");
	for (c = 0; c < N_CHN; c++)
		if (chns[c].tp[5])
			seq_printf(m, "%-6d  %-6s  %-6d  %-6d  %-6d  %-6d\n", c,
				   "Y", chns[c].tp[0], chns[c].tp[1],
				   chns[c].tp[2], chns[c].tp[3]);
	seq_printf(m, "--------------------------VI CHN COMP2 STATUS-------------------------------------------------------\n");
	seq_printf(m, "ViChn  Overr     Error     YCodeLen  CCodeLen\n");
	for (c = 0; c < N_CHN; c++)
		if (chns[c].pix == PIX_COMP2)
			seq_printf(m, "%-5d  %-8d  %-8d  %-8d  %-8d\n", c,
				   chns[c].overr, chns[c].error, chns[c].ylen,
				   chns[c].clen);
	seq_printf(m, "--------------------------VI CHN STATUS-------------------------------------------------------\n");
	seq_printf(m, "ViChn  FrmTime  FrmRate  VBSucc    VBFail    VBDup     IntCnt    SendCnt   LastAddr  NowAddr   NextAddr\n");
	for (c = 0; c < N_CHN; c++) {
		struct vi_chn *ch = &chns[c];
		u32 t = ch->frm_time;

		seq_printf(m, "%-5d  %-7d  %-7d  %-8d  %-8d  %-8d  %-8d  %-8d  %-8x  %-8x  %-8x\n",
			   c, t, t ? ((t >> 1) + 1000000) / t : 0, ch->vb_succ,
			   ch->vb_fail, ch->vb_dup, ch->int_cnt, ch->send_cnt,
			   ch->last_addr, ch->now_addr, ch->next_addr);
	}
	return 0;
}

static int vi_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, vi_show, NULL);
}

static const struct file_operations vi_proc_fops = {
	.owner = THIS_MODULE,
	.open = vi_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int vi_open(struct inode *inode, struct file *file)
{
	atomic_inc(&open_count);
	return 0;
}

static int vi_release(struct inode *inode, struct file *file)
{
	atomic_dec(&open_count);
	return 0;
}

static const struct file_operations vi_fops = {
	.owner = THIS_MODULE,
	.open = vi_open,
	.release = vi_release,
	.unlocked_ioctl = vi_ioctl,
};

static struct miscdevice vi_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vi",
	.fops = &vi_fops,
};

static int __init xm_vi_init(void)
{
	int c, s, n, ret;

	for (s = 1; s <= MAX_FPS; s++)
		for (n = 1; n <= MAX_FPS; n++)
			frc[s - 1][n - 1] = frc_mask(s, n);
	for (c = 0; c < N_CHN; c++) {
		INIT_LIST_HEAD(&chns[c].q);
		init_waitqueue_head(&waits[c]);
	}
	regs = ioremap(VI_BASE, VI_SIZE);
	if (!regs) {
		pr_err("VI: ioremap video in base failed!\n");
		return -ENOMEM;
	}
	proc_create("umap/vi", 0644, NULL, &vi_proc_fops);
	ret = request_irq(VI_IRQ0, vi_int, 0, "vi_v0_yuv_store", NULL);
	if (ret) {
		pr_err("VI: VI_YUV_V0_IRQ request_irq  failed!\n");
		goto proc;
	}
	ret = request_irq(VI_IRQ1, vi_int, 0, "vi_v1_yuv_store", NULL);
	if (ret) {
		pr_err("VI: VI_YUV_V1_IRQ request_irq  failed!\n");
		goto irq0;
	}
	ret = misc_register(&vi_misc);
	if (ret) {
		pr_err("VI: register vi device failed!\n");
		goto irq1;
	}
	return 0;
irq1:
	free_irq(VI_IRQ1, NULL);
irq0:
	free_irq(VI_IRQ0, NULL);
proc:
	remove_proc_entry("umap/vi", NULL);
	iounmap(regs);
	return ret;
}

static void __exit xm_vi_exit(void)
{
	misc_deregister(&vi_misc);
	free_irq(VI_IRQ0, NULL);
	free_irq(VI_IRQ1, NULL);
	iounmap(regs);
	remove_proc_entry("umap/vi", NULL);
}

module_init(xm_vi_init);
module_exit(xm_vi_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8521DV200 DVR video capture, compatible with xm_vi.ko");
