// SPDX-License-Identifier: GPL-2.0
/*
 * xm8520d_vi: the XM8520D DVR's video capture (/dev/vi), a drop-in
 * replacement for its xm_vi.ko (built as open_vi.ko with VI_CHIP=xm8520d).
 *
 * The capture block at 0x30000000 (2 MiB) stores 20 channels' pictures in
 * memory: four BT.656 lanes, each with up to four time slots and a fifth
 * engine. Channel c has its blocks at the vendor's offsets (tables below):
 *
 *   win     +0x00 the covers' enable bits, +0x04 their solid bits,
 *           +0x40 + 16 n cover n {x0 | y0 << 16, x1 | y1 << 16, colour,
 *           thickness}
 *   div     +0x00 / +0x04 the scan mode (1 / 1 progressive, 0 / -1
 *           interlaced), +0x40 1, +0x44 2, +0x4c A (the frame is done),
 *           +0x50 the interrupts on, +0x54 3/4 of the lines, +0x5c B (arm
 *           the next one)
 *   store   +0x00 / +0x10 / +0xc0 Y / C / third plane start,
 *           (phys - 0x80000000) >> 4; +0x80 / +0x90 / +0xd0 their last
 *           lines'; +0x20..+0x2c, +0xe0, +0xe4 the stride >> 4; +0x30
 *           mirror and flip; +0x34 1 stores the next frame; +0x70 the pixel
 *           format; +0x200 / +0x208 differ when the frame came whole
 *   dscaler +0x00 on, +0x04 / +0x08 the horizontal / vertical step
 *           (1024ths)
 *   down12  +0x00 / +0x08 the horizontal / vertical halving (0, 1 or 3)
 *   cut     the window after them {x0, x1, y0, y1}
 *   down1t1 (channels 8..15) a vertical pre-scaler
 *   dec     (channels 0..7) the capture window +0x98.., the test picture
 *           +0x00, +0x04, +0x80..+0x8c
 *
 * Global: +0x08..+0x14 a nibble per lane slot (the sampling delay),
 * +0x18 the multiplexing of the device's mode.
 *
 * IRQs 101 and 102 both run the one handler over all 20 channels. At B a
 * buffer is taken for the frame to come, if the frame-rate control keeps
 * it and the channel is started while /dev/vi is open, and the store is
 * armed with it; at A the frame stored is handed on: to the VO channel it
 * is bound to (id 15), to a queue user space reads (when it has a depth),
 * or to the bound module's VB list (8 VPSS, 7 VENC, 17 var; else the free
 * list). A frame that did not come whole goes back.
 *
 * The frame-rate control keeps n frames of every s by the vendor's table
 * (frc_mask(), as xm_dvr_vi.c's): bit (chn + interrupt count) % s.
 *
 * ioctls (a 4-byte channel, or an 80-byte record {word 0 dev, 1 chn, 2
 * timeout, 4.. the values}):
 *   0x5600      forget every setting          0x40045603/4  start / stop
 *   0x40505601  a device's attributes (16 words; word 0 is the mode)
 *   0x40505602  a channel's attributes {x, y, w, h, pixel format, dst w,
 *               dst h, mirror, flip, src fps, dst fps, scan mode}
 *   0x4004560c/d  the channel's interrupts on / off
 *   0x40505605  bind {id, dev, chn} (not while it has a queue)
 *   0x40505606  the queue depth (drops what is queued)
 *   0x40505607  a queued frame, waiting timeout ms; when the channel is
 *               bound the frame is copied into a free VB buffer and the
 *               original goes on to the bound module
 *   0x40505608  a frame back (word 14, checked here to be a VB buffer;
 *               theirs takes it on trust)
 *   0x40505609  the sampling delay of the channel's lane slot
 *   0x4050560a  the crop {en, x, y, w, h}
 *   0x4050560b  the test picture (channels 0..7)
 * vi_set_chn_win() and vi_set_chn_line() are rgn.ko's covers and lines.
 * /proc/umap/vi shows the settings and counters as theirs does.
 *
 * Where xm_vi.ko differs, this keeps to safe ground: a frame that is
 * dropped at B goes back to its own VO channel (theirs takes the last
 * frame's, which may be gone); lines are taken for the four channels the
 * line engine has (theirs writes past its table for the others); a frame
 * goes to VO with show = 1 when whole (theirs passes whatever r3 holds).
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
void clk_get_pts(u64 *pts); /* the kernel's (mach-xm580) */

#define VI_BASE 0x30000000
#define VI_SIZE 0x200000
#define VI_IRQ0 101
#define VI_IRQ1 102
#define N_CHN 20
#define N_DEV 4
#define N_LINE_CHN 4
#define N_LINE 12
#define N_WIN 16
#define BIND_VO 15
#define MAX_FPS 30
#define VB_ERESTART (-512)

#define R_UPDATE 0x08 /* also lane slot 0's delays */
#define R_DELAY(c) (0x08 + 4 * ((c) & 3))
#define R_MUX 0x18

#define D_SCAN0 0x00
#define D_SCAN1 0x04
#define D_40 0x40
#define D_44 0x44
#define D_DONE 0x4c /* A */
#define D_INT_EN 0x50
#define D_LINES34 0x54
#define D_ARM 0x5c /* B */

#define S_Y 0x00
#define S_C 0x10
#define S_STRIDE 0x20 /* 4 words */
#define S_FLIP 0x30
#define S_ARM 0x34
#define S_38 0x38
#define S_54 0x54
#define S_PIX 0x70
#define S_Y_END 0x80
#define S_C_END 0x90
#define S_P3 0xc0
#define S_P3_END 0xd0
#define S_STRIDE2 0xe0 /* 2 words */
#define S_MARK0 0x200
#define S_MARK1 0x208

#define PIX_SP420 2

static const u32 win_off[N_CHN] = {
	0x112000, 0x152000, 0x192000, 0x1d2000, 0x116000, 0x156000, 0x196000,
	0x1d6000, 0x11a000, 0x15a000, 0x19a000, 0x1da000, 0x11e000, 0x15e000,
	0x19e000, 0x1de000, 0x122000, 0x162000, 0x1a2000, 0x1e2000,
};
static const u32 div_off[N_CHN] = {
	0x113000, 0x153000, 0x193000, 0x1d3000, 0x117000, 0x157000, 0x197000,
	0x1d7000, 0x11b000, 0x15b000, 0x19b000, 0x1db000, 0x11f000, 0x15f000,
	0x19f000, 0x1df000, 0x123000, 0x163000, 0x1a3000, 0x1e3000,
};
static const u32 store_off[N_CHN] = {
	0x80000, 0x88000, 0x90000, 0x98000, 0x81000, 0x89000, 0x91000,
	0x99000, 0x82000, 0x8a000, 0x92000, 0x9a000, 0x83000, 0x8b000,
	0x93000, 0x9b000, 0x84000, 0x8c000, 0x94000, 0x9c000,
};
static const u32 dec_off[8] = {
	0x100000, 0x140000, 0x180000, 0x1c0000,
	0x104000, 0x144000, 0x184000, 0x1c4000,
};
static const u32 dscaler_off[N_CHN] = {
	0x109000, 0x149000, 0x189000, 0x1c9000, 0x109020, 0x149020, 0x189020,
	0x1c9020, 0x109040, 0x149040, 0x189040, 0x1c9040, 0x109060, 0x149060,
	0x189060, 0x1c9060, 0x109080, 0x149080, 0x189080, 0x1c9080,
};
static const u32 down12_off[N_CHN] = {
	0x111000, 0x151000, 0x191000, 0x1d1000, 0x115000, 0x155000, 0x195000,
	0x1d5000, 0x119000, 0x159000, 0x199000, 0x1d9000, 0x11d000, 0x15d000,
	0x19d000, 0x1dd000, 0x121000, 0x161000, 0x1a1000, 0x1e1000,
};
static const u32 cut_off[N_CHN] = {
	0x110000, 0x150000, 0x190000, 0x1d0000, 0x114000, 0x154000, 0x194000,
	0x1d4000, 0x118000, 0x158000, 0x198000, 0x1d8000, 0x11c000, 0x15c000,
	0x19c000, 0x1dc000, 0x120000, 0x160000, 0x1a0000, 0x1e0000,
};
/* channels 8..15 */
static const u32 down1t1_off[8] = {
	0x10c000, 0x14c000, 0x18c000, 0x1cc000,
	0x10d000, 0x14d000, 0x18d000, 0x1cd000,
};
/* the lines of channel c: 12 of 48 bytes at line_off(c), their count at
 * +0x244 and on at +0x240 (the line engine's channels 0..3) */
#define LINE_BASE(c) (0x108000 + ((c) << 18))

/* the media modules' frame buffer (the XM8520D vb.ko's 64-byte
 * descriptor); vi keeps a frame's "came whole" in the last word */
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

/* what vi_set_chn_win / vi_set_chn_line take */
struct win_attr {
	u32 en, x, y, w, h, color, type, thick;
};

struct line_attr {
	u32 en, x0, y0, mode, len, step, thick;
	u8 color[4];
};

struct vi_chn {
	u32 delay;
	/* the test picture: total w, h, valid w, h, +4, enable */
	u32 tp[6];
	/* attributes */
	u32 x, y, capw, caph, pix, dstw, dsth, mirror, flip;
	u32 src_fps, dst_fps, scan;
	u32 crop_en, crop_x, crop_y, crop_w, crop_h;
	/* status */
	u64 last_pts;
	u32 frm_time;
	u32 vb_succ, vb_fail, vb_dup;
	u32 int_cnt, send_cnt, last_addr, now_addr, next_addr;
	u32 bind[3];
	u32 size;
	u32 enable, int_en;
	struct list_head q;
	u32 count, depth;
};

static void __iomem *regs;
static DEFINE_SPINLOCK(vi_lock);
static struct vi_chn chns[N_CHN];
static wait_queue_head_t waits[N_CHN];
static u32 devs[N_DEV][16];
static struct line_attr lines[N_LINE_CHN][N_LINE];
static atomic_t open_count = ATOMIC_INIT(0);
/* the buffers in flight: stored last, being stored, armed */
static struct vb_buf *last[N_CHN], *now[N_CHN], *next[N_CHN];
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
	struct vb_buf *l, *n;

	wr(div_off[c] + D_DONE, 0);
	l = now[c];
	now[c] = next[c];
	next[c] = NULL;
	last[c] = l;

	if (l) {
		if (l->valid == 1) {
			l->pts = pts;
			if (l->bind_id == BIND_VO) {
				vo_put_buf(l->bind_dev, l->bind_chn, l, 1);
			} else if (ch->depth) {
				list_add_tail(&l->list, &ch->q);
				if (++ch->count > ch->depth) {
					struct vb_buf *o = list_first_entry(
						&ch->q, struct vb_buf, list);

					list_del(&o->list);
					ch->count--;
					vb_put_buf(bind_list(o->bind_id), o);
				}
				wake_up_interruptible(&waits[c]);
			} else {
				vb_put_buf(bind_list(l->bind_id), l);
			}
			ch->send_cnt++;
		} else {
			frame_drop(l);
		}
	}

	wr(st + S_ARM, 0);
	n = now[c];
	if (n)
		n->valid = rd(st + S_MARK0) != rd(st + S_MARK1);
	ch->last_addr = l ? l->phys : 0;
	ch->now_addr = n ? n->phys : 0;
	ch->frm_time = (u32)pts - (u32)ch->last_pts;
	ch->last_pts = pts;
}

/* program the store with buffer b, or stop it */
static void store_arm(int c, struct vb_buf *b)
{
	struct vi_chn *ch = &chns[c];
	u32 st = store_off[c], w, h, stride, y, c1, c2, p;

	if (!b) {
		wr(st + S_ARM, 0);
		return;
	}
	b->bind_id = ch->bind[0];
	b->bind_dev = ch->bind[1];
	b->bind_chn = ch->bind[2];
	w = ch->crop_en ? ch->crop_w : ch->dstw;
	h = ch->crop_en ? ch->crop_h : ch->dsth;
	stride = ch->bind[0] == BIND_VO ? ALIGN(w, 32) : ALIGN(w, 16);
	b->stride = stride;
	b->width = w;
	b->height = h;
	/* the planes: SP420's chroma is half the luma, else all three */
	if (ch->pix == PIX_SP420) {
		y = h * stride;
		c1 = y >> 1;
		c2 = 0;
	} else {
		y = c1 = c2 = h * stride;
	}
	wr(st + S_STRIDE, stride >> 4);
	wr(st + S_STRIDE + 4, stride >> 4);
	wr(st + S_STRIDE + 8, stride >> 4);
	wr(st + S_STRIDE + 12, stride >> 4);
	wr(st + S_STRIDE2, stride >> 4);
	wr(st + S_STRIDE2 + 4, stride >> 4);
	p = b->phys + 0x80000000u;
	wr(st + S_Y, p >> 4);
	wr(st + S_C, (p + y) >> 4);
	wr(st + S_P3, (p + y + c1) >> 4);
	wr(st + S_Y_END, (p - stride + y) >> 4);
	wr(st + S_C_END, (p - stride + y + c1) >> 4);
	wr(st + S_P3_END, (p - stride + c2 + y + c1) >> 4);
	wr(st + S_ARM, 1);
}

/* B: arm the store for the frame to come */
static void frame_arm(int c)
{
	struct vi_chn *ch = &chns[c];
	u32 s = ch->src_fps;

	wr(div_off[c] + D_ARM, 0);
	ch->int_cnt++;
	if (s && ch->enable && atomic_read(&open_count) > 0 &&
	    (frc_keep(s, ch->dst_fps) & (1u << ((ch->int_cnt + c) % s)))) {
		void *b = NULL;
		int ret;

		if (next[c]) {
			/* the frame armed last time was not stored */
			frame_drop(next[c]);
			next[c] = NULL;
			ch->vb_dup++;
		}
		if (ch->bind[0] == BIND_VO)
			ret = vo_get_buf(ch->bind[1], ch->bind[2], &b);
		else
			ret = vb_get_buf(0, ch->size, &b, 0);
		if (ret || !b) {
			ch->vb_fail++;
			b = NULL;
		} else {
			ch->vb_succ++;
		}
		next[c] = b;
	}
	store_arm(c, next[c]);
	ch->next_addr = next[c] ? next[c]->phys : 0;
}

static irqreturn_t vi_int(int irq, void *data)
{
	unsigned long flags;
	int c, handled = 0;
	u64 pts;

	clk_get_pts(&pts);
	spin_lock_irqsave(&vi_lock, flags);
	for (c = 0; c < N_CHN; c++) {
		if (rd(div_off[c] + D_DONE)) {
			frame_done(c, pts);
			handled = 1;
		}
		if (rd(div_off[c] + D_ARM)) {
			frame_arm(c);
			handled = 1;
		}
	}
	spin_unlock_irqrestore(&vi_lock, flags);
	return IRQ_RETVAL(handled);
}

/* rgn.ko: cover n of channel chn */
int vi_set_chn_win(u32 dev, u32 chn, u32 n, struct win_attr *w)
{
	unsigned long flags;
	u32 b, bit;

	if (chn >= N_CHN || n >= N_WIN || !w)
		return -1;
	b = win_off[chn];
	bit = 1u << n;
	spin_lock_irqsave(&vi_lock, flags);
	wr(b, w->en == 1 ? rd(b) | bit : rd(b) & ~bit);
	wr(b + 4, w->type == 1 ? rd(b + 4) | bit : rd(b + 4) & ~bit);
	wr(b + 0x40 + 16 * n, w->x | w->y << 16);
	wr(b + 0x44 + 16 * n, (w->x + w->w) | (w->y + w->h) << 16);
	wr(b + 0x48 + 16 * n, w->color);
	wr(b + 0x4c + 16 * n, w->thick);
	spin_unlock_irqrestore(&vi_lock, flags);
	return 0;
}
EXPORT_SYMBOL(vi_set_chn_win);

/* rgn.ko: line n of channel chn; the line engine has channels 0..3 */
int vi_set_chn_line(u32 dev, u32 chn, u32 n, struct line_attr *l)
{
	unsigned long flags;
	u32 b, on = 0;
	int i;

	if (chn >= N_LINE_CHN || n >= N_LINE || !l)
		return -1;
	b = LINE_BASE(chn);
	spin_lock_irqsave(&vi_lock, flags);
	lines[chn][n] = *l;
	wr(R_UPDATE, 0);
	for (i = 0; i < N_LINE; i++) {
		const struct line_attr *a = &lines[chn][i];
		u32 r = b + 0x10 + 0x30 * i;

		if (!a->en)
			continue;
		wr(r + 0x00, a->mode);
		wr(r + 0x1c, a->x0);
		wr(r + 0x20, a->y0);
		wr(r + 0x04, a->len);
		wr(r + 0x08, a->step);
		wr(r + 0x0c, a->thick);
		wr(r + 0x10, a->color[2]);
		wr(r + 0x14, a->color[1]);
		wr(r + 0x18, a->color[0]);
		on++;
	}
	wr(b + 0x244, on);
	wr(b + 0x240, on != 0);
	wr(R_UPDATE, 1);
	spin_unlock_irqrestore(&vi_lock, flags);
	return 0;
}
EXPORT_SYMBOL(vi_set_chn_line);

/* the frame for user space: a copy in a free buffer when bound */
static int vi_get_frame(u32 c, u32 *r)
{
	struct vi_chn *ch = &chns[c];
	struct vb_buf *b, *out = NULL;
	unsigned long flags;
	long left;
	u32 n;

	n = 3 * ch->dsth * ch->dstw;
	if (ch->pix == PIX_SP420)
		n >>= 1;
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
#define VI_GET 0x40505607
#define VI_RELEASE 0x40505608
#define VI_DELAY 0x40505609
#define VI_CROP 0x4050560a
#define VI_TEST 0x4050560b

static void vi_reset(void)
{
	unsigned long flags;
	int c;

	spin_lock_irqsave(&vi_lock, flags);
	/* the queued frames back first (theirs forgets them); the ones the
	 * engine holds stay with it */
	for (c = 0; c < N_CHN; c++)
		if (chns[c].q.next)
			queue_flush(&chns[c]);
	memset(chns, 0, sizeof(chns));
	memset(devs, 0, sizeof(devs));
	memset(lines, 0, sizeof(lines));
	for (c = 0; c < N_CHN; c++) {
		INIT_LIST_HEAD(&chns[c].q);
		wr(win_off[c], 0);
	}
	spin_unlock_irqrestore(&vi_lock, flags);
}

/* the scaler for capture w x h to dst dw x dh; -1 out of its range */
static int chn_attr(u32 c, const u32 *r)
{
	struct vi_chn *ch = &chns[c];
	u32 x = r[4], y = r[5], w = r[6], h = r[7], pix = r[8];
	u32 dw = r[9], dh = r[10], mirror = r[11], flip = r[12];
	u32 hdiv = 0, vdiv, vmul, hs, vs, size, d;

	/* (8192 a side: the sizes below stay in 32 bits) */
	if (dw > w || dh > h || !dw || !dh || w > 8192 || h > 8192)
		return -1;
	if (devs[0][0]) {
		/* multiplexed: only 1, 2 or 4 across, 1, 2 or 4 down */
		if (w == 4 * dw)
			hdiv = 3;
		else if (w == 2 * dw)
			hdiv = 1;
		else if (w != dw)
			return -1;
		if (h == 4 * dh) {
			vmul = 4;
			vdiv = 3;
		} else if (h == 2 * dh) {
			vmul = 2;
			vdiv = 1;
		} else if (h == dh) {
			vmul = 1;
			vdiv = 0;
		} else {
			return -1;
		}
		hs = vs = 0x400;
	} else {
		u32 hn = w << 10;

		if (w > 32 * dw || h > 16 * dh)
			return -1;
		if (w > 16 * dw) {
			hdiv = 1;
			hn >>= 1;
		}
		hs = hn / dw;
		if (h > 8 * dh) {
			vmul = 4;
			vdiv = 3;
			vs = (h << 10 >> 2) / dh;
		} else if (h > 4 * dh) {
			vmul = 2;
			vdiv = 1;
			vs = (h << 10 >> 1) / dh;
		} else {
			vmul = 1;
			vdiv = 0;
			vs = (h << 10) / dh;
		}
	}

	ch->crop_en = ch->crop_x = ch->crop_y = ch->crop_w = ch->crop_h = 0;
	ch->x = x;
	ch->y = y;
	ch->capw = w;
	ch->caph = h;
	ch->pix = pix;
	ch->dstw = dw;
	ch->dsth = dh;
	ch->mirror = mirror;
	ch->flip = flip;
	ch->src_fps = r[13];
	ch->dst_fps = r[14];
	ch->scan = r[15];
	size = ALIGN(dw, 16) * 3 * dh;
	if (pix == PIX_SP420)
		size >>= 1;
	ch->size = size;

	if (c < 8) {
		d = dec_off[c];
		wr(d + 0x98, x);
		wr(d + 0xa0, y);
		wr(d + 0x9c, w + x);
		wr(d + 0xa4, h + y);
	}
	d = store_off[c];
	wr(d + S_ARM, 0);
	wr(d + S_54, 1);
	wr(d + S_38, 0);
	wr(d + S_Y, 0);
	wr(d + S_C, 0);
	wr(d + S_P3, 0);
	wr(d + S_Y_END, 0);
	wr(d + S_C_END, 0);
	wr(d + S_P3_END, 0);
	wr(d + S_STRIDE, 0);
	wr(d + S_STRIDE + 4, 0);
	wr(d + S_STRIDE + 8, 0);
	wr(d + S_STRIDE + 12, 0);
	wr(d + S_STRIDE2, 0);
	wr(d + S_STRIDE2 + 4, 0);
	/* theirs: mirror in bits 0 and 2, flip in bit 1 */
	wr(d + S_FLIP, (4 * mirror) | (2 * flip) | mirror);
	wr(d + S_PIX, pix);

	d = div_off[c];
	if (ch->scan) {
		wr(d + D_SCAN0, 0);
		wr(d + D_SCAN1, -1);
	} else {
		wr(d + D_SCAN0, 1);
		wr(d + D_SCAN1, 1);
	}
	wr(d + D_44, 2);
	wr(d + D_40, 1);
	wr(d + D_LINES34, (3 * dh) >> 2);
	wr(d + D_INT_EN, 1);
	ch->int_en = 1;

	d = dscaler_off[c];
	wr(d + 4, hs);
	wr(d + 8, vs);
	wr(d, 1);
	d = down12_off[c];
	wr(d + 4, 0);
	wr(d, hdiv);
	wr(d + 8, vdiv);
	d = cut_off[c];
	wr(d, 0);
	wr(d + 4, dw * (hdiv + 1));
	wr(d + 8, 0);
	wr(d + 0xc, dh * vmul);
	if (c >= 8 && c < 16) {
		d = down1t1_off[c - 8];
		wr(d, 0);
		/* tall pictures under 1024 wide: halved before the scaler */
		if (!devs[0][0] && vdiv && dw < 0x400) {
			wr(d + 4, 1);
			wr(d + 0xc, vmul << 10);
			wr(d, 1);
			wr(down12_off[c] + 8, 0);
			wr(cut_off[c] + 0xc, dh);
		}
	}
	return 0;
}

static int chn_crop(u32 c, const u32 *r)
{
	struct vi_chn *ch = &chns[c];
	u32 en = r[4], x = r[5], y = r[6], w = r[7], h = r[8];
	u32 hm, vm, x0, x1, y0, y1, size;

	if (x > ch->dstw || w > ch->dstw - x || y > ch->dsth || h > ch->dsth - y) {
		pr_err("vi: crop out of range\n");
		return -1;
	}
	ch->crop_en = en;
	ch->crop_x = x;
	ch->crop_y = y;
	ch->crop_w = w;
	ch->crop_h = h;
	wr(store_off[c] + S_ARM, 0);
	hm = rd(down12_off[c]) + 1;
	vm = rd(down12_off[c] + 8) + 1;
	if (en) {
		x0 = x * hm;
		x1 = hm * (x + w);
		y0 = y * vm;
		y1 = vm * (y + h);
	} else {
		w = ch->dstw;
		h = ch->dsth;
		x0 = 0;
		x1 = hm * w;
		y0 = 0;
		y1 = vm * h;
	}
	size = 3 * h * ALIGN(w, 16);
	if (ch->pix == PIX_SP420)
		size >>= 1;
	ch->size = size;
	wr(cut_off[c], x0);
	wr(cut_off[c] + 4, x1);
	wr(cut_off[c] + 8, y0);
	wr(cut_off[c] + 0xc, y1);
	wr(div_off[c] + D_LINES34, (3 * h) >> 2);
	return 0;
}

static long vi_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	unsigned long flags;
	u32 r[20], c;
	long ret = 0;
	int i;

	switch (cmd) {
	case VI_RESET:
		vi_reset();
		return 0;
	case VI_START:
	case VI_STOP:
	case VI_INT_ON:
	case VI_INT_OFF:
		if (copy_from_user(&c, u, 4))
			goto fault;
		if (c >= N_CHN)
			return -EINVAL;
		spin_lock_irqsave(&vi_lock, flags);
		if (cmd == VI_START) {
			chns[c].enable = 1;
		} else if (cmd == VI_STOP) {
			chns[c].enable = 0;
		} else {
			chns[c].int_en = cmd == VI_INT_ON;
			wr(div_off[c] + D_INT_EN, chns[c].int_en);
		}
		spin_unlock_irqrestore(&vi_lock, flags);
		/* stop: let the frames in flight finish, 240 ms at most */
		for (i = 0; cmd == VI_STOP && i < 6; i++) {
			if (!chns[c].last_addr && !chns[c].now_addr &&
			    !chns[c].next_addr)
				break;
			schedule_timeout_interruptible(msecs_to_jiffies(40));
		}
		return 0;
	}

	if (_IOC_SIZE(cmd) != sizeof(r) || copy_from_user(r, u, sizeof(r)))
		goto fault;
	c = r[1];
	if (cmd != VI_DEV_ATTR && c >= N_CHN)
		return -EINVAL;

	switch (cmd) {
	case VI_DEV_ATTR:
		if (r[0] >= N_DEV)
			return -EINVAL;
		spin_lock_irqsave(&vi_lock, flags);
		memcpy(devs[r[0]], &r[4], sizeof(devs[0]));
		switch (r[4]) {
		case 1:
			wr(R_MUX, 0x01010101);
			break;
		case 2:
			wr(R_MUX, 0x05050505);
			break;
		case 3:
			wr(R_MUX, 0x15151515);
			break;
		default:
			wr(R_MUX, 0);
		}
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	case VI_CHN_ATTR:
		spin_lock_irqsave(&vi_lock, flags);
		ret = chn_attr(c, r);
		spin_unlock_irqrestore(&vi_lock, flags);
		if (ret)
			pr_err("vi: %u x %u to %u x %u is out of range\n", r[6],
			       r[7], r[9], r[10]);
		return ret;
	case VI_BIND:
		if (chns[c].depth) {
			pr_err("vi: chn %u has a queue, unbind first\n", c);
			return -1;
		}
		spin_lock_irqsave(&vi_lock, flags);
		memcpy(chns[c].bind, &r[4], sizeof(chns[c].bind));
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	case VI_DEPTH:
		spin_lock_irqsave(&vi_lock, flags);
		queue_flush(&chns[c]);
		chns[c].depth = r[4];
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	case VI_GET:
		ret = vi_get_frame(c, r);
		if (copy_to_user(u, r, sizeof(r))) {
			pr_err("vi: copy_to_user error\n");
			return -1;
		}
		return ret;
	case VI_RELEASE: {
		void *b = vb_find_buf(r[14]);

		if (!b) {
			pr_err("vi: release of no buffer %#x\n", r[14]);
			return -EINVAL;
		}
		vb_put_buf(0, b);
		return 0;
	}
	case VI_DELAY: {
		u32 reg = R_DELAY(c), sh = c & ~3u;

		spin_lock_irqsave(&vi_lock, flags);
		chns[c].delay = r[4];
		wr(reg, (rd(reg) & ~(0xfu << sh)) | (r[4] << sh));
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	}
	case VI_CROP:
		spin_lock_irqsave(&vi_lock, flags);
		ret = chn_crop(c, r);
		spin_unlock_irqrestore(&vi_lock, flags);
		return ret;
	case VI_TEST:
		spin_lock_irqsave(&vi_lock, flags);
		memcpy(chns[c].tp, &r[4], sizeof(chns[c].tp));
		if (c < 8) {
			u32 d = dec_off[c];

			wr(d, 0);
			wr(d + 0x80, r[4]);
			wr(d + 0x84, r[5]);
			wr(d + 0x88, r[6]);
			wr(d + 0x8c, r[7]);
			wr(d + 0x04, r[8]);
			wr(d, r[9] | 2);
		}
		spin_unlock_irqrestore(&vi_lock, flags);
		return 0;
	}
	pr_err("vi: unknown command %#x\n", cmd);
	return 0;
fault:
	pr_err("vi: copy_from_user error\n");
	return -1;
}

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

static int vi_show(struct seq_file *s, void *v)
{
	static const char *const pix[] = { "RGB888", "YUV444", "SP420" };
	int c;

	seq_printf(s, "[VI] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_puts(s, "--------------------------VI DEV ATTR---------------------------------------------------------\n");
	seq_puts(s, "Dev\tMode\n");
	seq_printf(s, "%-3d  %-4d\n", 0, devs[0][0]);
	seq_puts(s, "--------------------------VI PHYCHN ATTR------------------------------------------------------\n");
	seq_puts(s, "PhyChn  CapX  CapY  CapW  CapH  DstW  DstH  Mirror  Flip  IntEn  StEn  PixFom  ScanMode  SrcRat  DstRat\n");
	for (c = 0; c < N_CHN; c++) {
		const struct vi_chn *ch = &chns[c];

		seq_printf(s, "%-6d  %-4d  %-4d  %-4d  %-4d  %-4d  %-4d  ", c,
			   ch->x, ch->y, ch->capw, ch->caph, ch->dstw,
			   ch->dsth);
		seq_printf(s, "%-6s  %-4s  %-5s  %-4s  %-6s  %-8d  %-6d  %-6d\n",
			   ch->mirror ? "Y" : "N", ch->flip ? "Y" : "N",
			   ch->int_en ? "Y" : "N", ch->enable ? "Y" : "N",
			   ch->pix < 3 ? pix[ch->pix] : "", ch->scan,
			   ch->src_fps, ch->dst_fps);
	}
	seq_puts(s, "--------------------------VI PHYCHN CROP-----------------------------------------------------\n");
	seq_puts(s, "PhyChn  CropEn  CropX  CropY  CropW  CropH\n");
	for (c = 0; c < N_CHN; c++)
		if (chns[c].crop_en)
			seq_printf(s, "%-6d  %-6s  %-5d  %-5d  %-5d  %-5d\n", c,
				   "Y", chns[c].crop_x, chns[c].crop_y,
				   chns[c].crop_w, chns[c].crop_h);
	seq_puts(s, "--------------------------VI TEST PICTURE------------------------------------------------------\n");
	seq_puts(s, "PhyChn  TestEn  TotalW  TotalH  ValidW  ValidH\n");
	for (c = 0; c < N_CHN; c++)
		if (chns[c].tp[5])
			seq_printf(s, "%-6d  %-6s  %-6d  %-6d  %-6d  %-6d\n", c,
				   "Y", chns[c].tp[0], chns[c].tp[1],
				   chns[c].tp[2], chns[c].tp[3]);
	seq_puts(s, "--------------------------VI CHN STATUS-------------------------------------------------------\n");
	seq_puts(s, "ViChn  FrmTime  FrmRate  VBSucc    VBFail    VBDup     IntCnt    SendCnt   LastAddr  NowAddr   NextAddr\n");
	for (c = 0; c < N_CHN; c++) {
		const struct vi_chn *ch = &chns[c];
		u32 ft = ch->frm_time;

		seq_printf(s, "%-5d  %-7d  %-7d  %-8d  %-8d  %-8d  %-8d  %-8d  %-8x  %-8x  %-8x\n",
			   c, ft, ft ? (ft / 2 + 1000000) / ft : 0,
			   ch->vb_succ, ch->vb_fail, ch->vb_dup, ch->int_cnt,
			   ch->send_cnt, ch->last_addr, ch->now_addr,
			   ch->next_addr);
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

static int __init xm8520d_vi_init(void)
{
	int ret, c, s, n;

	for (s = 1; s <= MAX_FPS; s++)
		for (n = 1; n <= MAX_FPS; n++)
			frc[s - 1][n - 1] = frc_mask(s, n);
	regs = ioremap(VI_BASE, VI_SIZE);
	if (!regs) {
		pr_err("vi: ioremap failed\n");
		return -ENOMEM;
	}
	for (c = 0; c < N_CHN; c++)
		init_waitqueue_head(&waits[c]);
	vi_reset();
	if (!proc_create("umap/vi", 0444, NULL, &vi_proc_fops))
		pr_err("vi: create proc fail\n");
	ret = request_irq(VI_IRQ0, vi_int, IRQF_SHARED, "vi_v0_yuv_store",
			  &vi_misc);
	if (ret) {
		pr_err("vi: irq %d failed\n", VI_IRQ0);
		goto proc;
	}
	ret = request_irq(VI_IRQ1, vi_int, IRQF_SHARED, "vi_v1_yuv_store",
			  &vi_misc);
	if (ret) {
		pr_err("vi: irq %d failed\n", VI_IRQ1);
		goto irq0;
	}
	ret = misc_register(&vi_misc);
	if (ret) {
		pr_err("vi: register device failed\n");
		goto irq1;
	}
	return 0;
irq1:
	free_irq(VI_IRQ1, &vi_misc);
irq0:
	free_irq(VI_IRQ0, &vi_misc);
proc:
	remove_proc_entry("umap/vi", NULL);
	iounmap(regs);
	return ret;
}

static void __exit xm8520d_vi_exit(void)
{
	int c;

	misc_deregister(&vi_misc);
	free_irq(VI_IRQ1, &vi_misc);
	free_irq(VI_IRQ0, &vi_misc);
	remove_proc_entry("umap/vi", NULL);
	for (c = 0; c < N_CHN; c++)
		wr(store_off[c] + S_ARM, 0);
	iounmap(regs);
}

module_init(xm8520d_vi_init);
module_exit(xm8520d_vi_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D DVR video capture, compatible with xm_vi.ko");
