// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_vpss_isp: the XM8521DV200 DVR's VPSS 3D noise reduction helper, a
 * drop-in replacement for its vpss_isp.ko (built as open_vpss_isp.ko).
 * Only xm_vpss.ko uses it, through four calls:
 *
 *   vpss_isp_init(regs)            the VPSS registers (xm_vpss's mapping);
 *                                  forgets every group (and its buffers)
 *   vpss_isp_set_attr(grp, w, h, attr)  a group's 0x68-byte attribute;
 *                                  the first call gives it its buffers
 *   vpss_isp_set_val(grp, w, h)    before each picture: the group's
 *                                  registers, and the buffers swapped
 *   vpss_isp_post_deal()           nothing
 *
 * A group with 3D on (attribute word 4) keeps a reference picture: two
 * buffers of (3w + 48) h / 2 + 32 bytes, one being stored ("store"), one
 * read ("fetch"). Groups of one size share a pool of them, one more than
 * the groups: at each picture a group takes a free buffer to store into
 * and frees the one it stored last time, which it reads now. It also has
 * a motion ("alpha") buffer of w h / 36 bytes.
 *
 * The registers (from the VPSS base): 0x10000 3D on, 0x10050.. the
 * reference's addresses, 0x11000 3 when on, 0x11004.. the strengths,
 * 0x12000 2 when it has buffers, 0x12008 1 when the fixed set below is
 * written, 0x12010..0x123c8 that set.
 *
 * The MMZ buffers are never given back (as theirs: MMZ has no free), so a
 * vpss_isp_init() and new groups take new ones.
 *
 * VPSS_ISP_CHIP=xm8536e, the XM8536E NVR's vpss_isp.ko (an earlier version):
 * each group has its own two reference buffers, in one MMZ block
 * ("yc3d_fetch_store[n]", filled with 0xaa), read and stored by turns; the
 * strengths in the attribute are kept but not used (their registers are
 * constants); and its register set (nr3d_xm8536e.h) is written in its order.
 */

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/string.h>

#ifdef VPSS_ISP_XM8536E
#include "nr3d_xm8536e.h"
#else
#include "nr3d_regs.h"
#endif

int mmz_alloc(const char *name, u32 size, u32 *phys);

#define N_GRP 64
#define GRP_WORDS 311
#define ATTR_LEN 0x68
#define NO_OWNER ((u32)-1)

/* a group's words: 0 has buffers, 1..26 the attribute, then the
 * buffers and the values set_val works out for the registers */
#define W_HAVE 0
#define W_ATTR 1
#define W_3D_ON 5 /* attribute word 4 */
#define W_ALPHA 27
#define W_ALPHA_SIZE 28
#define W_REF_SIZE 29
#define W_STORE 30 /* the list nodes */
#define W_FETCH 31
#define W_ACTIVE 32
#define W_ALPHA_ADDR 36
#define W_ALPHA_LINES 37
#define W_STR0 38 /* 38..44 the strengths, bytes of attribute words 20, 21 */
#define W_ON 45
#define W_ON3 51
/* xm8536e: the group's two buffers, read (A) and stored (B) this time */
#define W_A 30
#define W_B 31

struct ref_buf {
	struct list_head list;
	u32 phys, size, owner;
};

static void __iomem *regs;
static u32 grps[N_GRP][GRP_WORDS];
static LIST_HEAD(ref_bufs);

/* the defaults of attribute words 20..22 */
static const u32 nr3d_def[3] = { 0x18104009, 0x00100610, 0 };

static void wr(u32 off, u32 v)
{
	writel(v, regs + off);
}

int vpss_isp_init(void __iomem *base)
{
	struct ref_buf *b, *t;
	int g;

	list_for_each_entry_safe (b, t, &ref_bufs, list) {
		list_del(&b->list);
		kfree(b);
	}
	regs = base;
	memset(grps, 0, sizeof(grps));
	for (g = 0; g < N_GRP; g++) {
		grps[g][W_3D_ON] = 0;
		memcpy(&grps[g][W_ATTR + 20], nr3d_def, sizeof(nr3d_def));
	}
	return 0;
}
EXPORT_SYMBOL(vpss_isp_init);

int vpss_isp_post_deal(void)
{
	return 0;
}
EXPORT_SYMBOL(vpss_isp_post_deal);

/* (phys - 0x80000000 + add) >> 4, as the registers take addresses */
static u32 ddr16(u32 phys, u32 add)
{
	return (phys + 0x80000000u + add) >> 4;
}

#ifdef VPSS_ISP_XM8536E
int vpss_isp_set_attr(u32 grp, int w, int h, const void *attr)
{
	u32 *gw, size, ref, phys = 0;
	void __iomem *p;
	char name[32];

	if (grp >= N_GRP || !attr)
		return -1;
	gw = grps[grp];
	if (!gw[W_HAVE]) {
		/* a motion buffer from a try whose reference failed is kept:
		 * MMZ would refuse its name again
		 */
		if (!gw[W_ALPHA]) {
			size = ((u32)(h * w + 35) / 36 + 15) & ~15u;
			snprintf(name, sizeof(name), "yc3d_alpha[%d]", grp);
			if (mmz_alloc(name, size, &phys)) {
				pr_err("vpss: mmz_alloc yc3d_alpha failed!\n");
				return -1;
			}
			gw[W_ALPHA_SIZE] = size;
			gw[W_ALPHA] = phys;
		}
		ref = ((u32)(h * (3 * w + 48)) >> 1) + 32;
		snprintf(name, sizeof(name), "yc3d_fetch_store[%d]", grp);
		if (mmz_alloc(name, 2 * ref, &phys)) {
			pr_err("vpss: mmz_alloc yc3d_fetch failed!\n");
			return -1;
		}
		p = ioremap(phys, 2 * ref);
		if (p) {
			memset_io(p, 0xaa, 2 * ref);
			iounmap(p);
		}
		gw[W_REF_SIZE] = ref;
		gw[W_A] = phys;
		gw[W_B] = phys + ref;
		gw[W_HAVE] = 1;
	}
	memcpy(&gw[W_ATTR], attr, ATTR_LEN);
	return 0;
}
EXPORT_SYMBOL(vpss_isp_set_attr);

int vpss_isp_set_val(u32 grp, int w, int h)
{
	u32 *gw, stride, sz, a, b, v;
	bool on;
	int i;

	if (grp >= N_GRP)
		return -1;
	gw = grps[grp];
	stride = ALIGN((u32)w, 16);
	sz = stride * (u32)h;
	on = gw[W_3D_ON] != 0;
	/* a picture larger than the buffers the group was given (they are
	 * sized at its first attribute) gets no 3D, rather than the engine
	 * writing past them (the vendor's doesn't check)
	 */
	if (on && ((3 * sz) >> 1) + 0x20 > gw[W_REF_SIZE]) {
		pr_err_ratelimited("vpss: group %u %dx%d too large for 3D\n",
				   grp, w, h);
		on = false;
	}
	/* read what was stored last time, store over what was read */
	a = gw[W_A];
	b = gw[W_B];
	gw[W_A] = b;
	gw[W_B] = a;
	if (on) {
		for (i = 0; i < ARRAY_SIZE(nr3d_xm8536e); i++) {
			switch (nr3d_xm8536e[i].val) {
			case NV_ALPHA:
				v = gw[W_ALPHA] + 0x80000000u;
				break;
			case NV_LINES:
				v = (stride + 107) / 108;
				break;
			case NV_A:
				v = ddr16(a, 0);
				break;
			case NV_A10:
				v = ddr16(a, 0x10);
				break;
			case NV_A20:
				v = ddr16(a, 0x20);
				break;
			case NV_ASZ:
				v = ddr16(a, sz + 0x20);
				break;
			case NV_B:
				v = ddr16(b, 0);
				break;
			case NV_B10:
				v = ddr16(b, 0x10);
				break;
			case NV_B20:
				v = ddr16(b, 0x20);
				break;
			case NV_BSZ:
				v = ddr16(b, sz + 0x20);
				break;
			case NV_B3H:
				v = ddr16(b, ((3 * sz) >> 1) + 0x20);
				break;
			default:
				v = nr3d_xm8536e[i].val;
			}
			wr(nr3d_xm8536e[i].off, v);
		}
		wr(0x12008, 1);
	} else {
		wr(0x12008, 0);
	}
	wr(0x10000, on);
	wr(0x11000, on ? 3 : 0);
	wr(0x12000, on ? 2 : 0);
	return 0;
}
EXPORT_SYMBOL(vpss_isp_set_val);
#else
static struct ref_buf *ref_new(const char *what, int g, u32 size)
{
	struct ref_buf *b;
	char name[32];
	u32 phys = 0;

	snprintf(name, sizeof(name), "%s[%d]", what, g);
	if (mmz_alloc(name, size, &phys)) {
		pr_err("vpss: mmz_alloc yc3d_fetch failed!\n");
		return NULL;
	}
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b) {
		pr_err("vpss: kmalloc failed\n");
		return NULL;
	}
	b->phys = phys;
	b->size = size;
	b->owner = NO_OWNER;
	list_add_tail(&b->list, &ref_bufs);
	return b;
}

int vpss_isp_set_attr(u32 grp, int w, int h, const void *attr)
{
	u32 *gw, size, phys = 0;
	struct ref_buf *b;
	char name[32];
	bool shared = false;

	if (grp >= N_GRP || !attr)
		return -1;
	gw = grps[grp];
	if (!gw[W_HAVE]) {
		size = ((u32)(h * w + 35) / 36 + 15) & ~15u;
		snprintf(name, sizeof(name), "yc3d_alpha[%d]", grp);
		if (mmz_alloc(name, size, &phys)) {
			pr_err("vpss: mmz_alloc yc3d_alpha failed!\n");
			return -1;
		}
		gw[W_ALPHA_SIZE] = size;
		gw[W_ALPHA] = phys;
		size = ((u32)(h * (3 * w + 48)) >> 1) + 32;
		/* the first group of a size brings two buffers, others one */
		list_for_each_entry (b, &ref_bufs, list)
			if (b->size == size)
				shared = true;
		if (!shared && !ref_new("yc3d_store", grp, size))
			return -1;
		b = ref_new("yc3d_fetch", grp, size);
		if (!b)
			return -1;
		gw[W_HAVE] = 1;
		gw[W_FETCH] = (u32)(uintptr_t)b;
		gw[W_STORE] = (u32)(uintptr_t)b;
		gw[W_REF_SIZE] = size;
	}
	memcpy(&gw[W_ATTR], attr, ATTR_LEN);
	return 0;
}
EXPORT_SYMBOL(vpss_isp_set_attr);

int vpss_isp_set_val(u32 grp, int w, int h)
{
	u32 *gw, stride, sz, store = 0, fetch = 0, active = 0;
	u32 s_y, s_y20, s_y10, f_y, f_y20, f_y10;
	u8 *str;
	int i;

	if (grp >= N_GRP)
		return -1;
	gw = grps[grp];
	stride = ALIGN((u32)w, 16);

	/* no buffers: the registers' "none" */
	s_y = 0x8000000;
	s_y20 = 0x8000002;
	s_y10 = 0x8000001;
	f_y = 0x8000000;
	f_y20 = 0x8000002;
	f_y10 = 0x8000001;
	if (gw[W_3D_ON]) {
		struct ref_buf *b, *own = NULL, *free_b = NULL;

		/* the buffer stored last time is read now; a free one takes
		 * the new picture */
		list_for_each_entry (b, &ref_bufs, list)
			if (b->size == gw[W_REF_SIZE] && b->owner == grp) {
				own = b;
				break;
			}
		list_for_each_entry (b, &ref_bufs, list)
			if (b->size == gw[W_REF_SIZE] && b->owner == NO_OWNER) {
				free_b = b;
				break;
			}
		if (own)
			gw[W_STORE] = (u32)(uintptr_t)own;
		if (free_b)
			gw[W_FETCH] = (u32)(uintptr_t)free_b;
		if (gw[W_STORE] && gw[W_FETCH]) {
			struct ref_buf *st = (void *)(uintptr_t)gw[W_STORE];
			struct ref_buf *fe = (void *)(uintptr_t)gw[W_FETCH];

			store = fe->phys;
			st->owner = NO_OWNER;
			fetch = st->phys;
			fe->owner = grp;
			s_y = ddr16(store, 0);
			s_y20 = ddr16(store, 0x20);
			s_y10 = ddr16(store, 0x10);
			f_y = ddr16(fetch, 0);
			f_y20 = ddr16(fetch, 0x20);
			f_y10 = ddr16(fetch, 0x10);
		}
		active = 2;
	}

	sz = (u32)h * stride;
	gw[W_ON] = !!gw[W_3D_ON];
	gw[74] = 0x07070701;
	gw[W_ALPHA_LINES] = (stride + 107) / 108;
	gw[47] = f_y20;
	gw[61] = s_y10;
	gw[57] = s_y;
	gw[W_ACTIVE] = active;
	gw[49] = f_y;
	gw[60] = ddr16(store, ((3 * sz) >> 1) + 0x20);
	gw[W_ALPHA_ADDR] = gw[W_ALPHA] + 0x80000000u;
	gw[50] = f_y10;
	gw[55] = s_y20;
	gw[W_ON3] = gw[W_ON] ? 3 : 0;
	gw[48] = ddr16(fetch, sz + 0x20);
	gw[56] = ddr16(store, sz + 0x20);
	gw[59] = gw[56];
	gw[68] = 205;
	gw[73] = 0x05010201;
	gw[46] = 128;
	gw[54] = 128;
	gw[58] = 128;
	gw[62] = 1;
	gw[66] = 512;
	gw[63] = 1;
	gw[64] = 1;
	gw[65] = 1024;
	gw[67] = 1024;
	gw[69] = 1024;
	gw[70] = 146;
	gw[71] = 146;
	gw[72] = 146;
	str = (u8 *)&gw[W_ATTR + 20];
	gw[W_STR0 + 0] = str[0];
	gw[W_STR0 + 1] = str[4];
	gw[W_STR0 + 2] = str[2];
	gw[W_STR0 + 5] = str[6];
	gw[W_STR0 + 6] = str[3];
	gw[W_STR0 + 3] = str[1];
	gw[W_STR0 + 4] = str[1];

	if (gw[W_ACTIVE]) {
		for (i = 0; i < ARRAY_SIZE(nr3d_fixed); i++)
			wr(nr3d_fixed[i].off, nr3d_fixed[i].val);
		for (i = 0; i < ARRAY_SIZE(nr3d_state); i++)
			wr(nr3d_state[i].off, gw[nr3d_state[i].word]);
		wr(0x12008, 1);
	} else {
		wr(0x12008, 0);
	}
	wr(0x10000, gw[W_ON]);
	wr(0x11000, gw[W_ON3]);
	wr(0x12000, gw[W_ACTIVE]);
	return 0;
}
EXPORT_SYMBOL(vpss_isp_set_val);
#endif

static int __init xm_vpss_isp_init(void)
{
	return 0;
}

static void __exit xm_vpss_isp_exit(void)
{
	struct ref_buf *b, *t;

	list_for_each_entry_safe (b, t, &ref_bufs, list) {
		list_del(&b->list);
		kfree(b);
	}
}

module_init(xm_vpss_isp_init);
module_exit(xm_vpss_isp_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8521DV200 DVR, XM8536E NVR VPSS 3D noise reduction, compatible with vpss_isp.ko");
