// SPDX-License-Identifier: GPL-2.0
/*
 * xm8520d_vpss_isp: the XM8520D DVR's VPSS noise reduction helper, a
 * drop-in replacement for its vpss_isp.ko (built as open_vpss_isp.ko with
 * VPSS_ISP_CHIP=xm8520d). Only xm_vpss.ko uses it, through four calls:
 *
 *   vpss_isp_init(regs)              the VPSS registers (xm_vpss's
 *                                    mapping): every group's defaults and
 *                                    the fixed 3D set written
 *   vpss_isp_set_attr(grp, w, h, a)  a group's 0x68-byte attribute; the
 *                                    first call gives it its buffers
 *   vpss_isp_set_val(grp, w, h, f)   before each picture: the group's
 *                                    values worked out and written
 *   vpss_isp_post_deal()             nothing
 *
 * 16 groups of 312 words: word 0 has buffers, 1..26 the attribute, then
 * the buffers and the values set_val works out for the registers. A
 * group's buffers: the motion ("alpha") buffer, w h / 36 bytes after a
 * 4 KiB head; a frame index buffer, w h / 4 bytes and a 1204-byte tail;
 * and one reference picture, (h + 4)(3w + 48) / 2 bytes, both stored into
 * and read from.
 *
 * The registers (from the VPSS base): 0x4000.. the 3D noise reduction
 * (0x4000 on, 0x4008 its values written), 0x20000.. and 0x21000.. its
 * motion and reference addresses, 0x5000.. and 0x2d000.. the luma and
 * chroma 2D noise reduction, 0x2000.. and 0x2c000.. the sharpening, each
 * with its own on.
 *
 * The MMZ buffers are never given back (as theirs: MMZ has no free), so a
 * group whose buffers were forgotten by vpss_isp_init() takes new ones.
 *
 * Where vpss_isp.ko differs, this follows it: the 17 registers
 * 0x41f0..0x4230 all take the same word (47), not the 64-entry curve set
 * works out (words 184..247), which nothing writes.
 */

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

int mmz_alloc(const char *name, u32 size, u32 *phys);

#define N_GRP 16
#define GRP_WORDS 312
#define ATTR_LEN 0x68

static void __iomem *regs;
static u32 grps[N_GRP][GRP_WORDS];

static void wr(u32 off, u32 v)
{
	writel(v, regs + off);
}

/* the 3D set vpss_isp_init() writes, and set_val before a group's own */
static const struct {
	u16 off;
	u16 val;
} nr3d_fixed[] = {
	{ 0x4278, 1 },	   { 0x4280, 3 },  { 0x42a4, 16 }, { 0x42a8, 6 },
	{ 0x42ac, 8 },	   { 0x42b0, 16 }, { 0x42b4, 6 },  { 0x42b8, 6 },
	{ 0x42bc, 255 },   { 0x42f0, 1 },  { 0x4300, 5 },  { 0x4304, 5 },
	{ 0x400c, 1 },	   { 0x4390, 0 },  { 0x4400, 1 },  { 0x488c, 1 },
	{ 0x4404, 0x400 }, { 0x4408, 0xfff }, { 0x440c, 0 }, { 0x4410, 0 },
};

static void nr3d_fixed_write(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(nr3d_fixed); i++)
		wr(nr3d_fixed[i].off, nr3d_fixed[i].val);
	wr(0x21038, 0);
	wr(0x21054, 1);
	wr(0x4004, 0);
}

int vpss_isp_init(void __iomem *base)
{
	int g;

	regs = base;
	memset(grps, 0, sizeof(grps));
	for (g = 0; g < N_GRP; g++) {
		u32 *gw = grps[g];
		u8 *gb = (u8 *)gw;

		/* the attribute's defaults (words 1..26) */
		gw[7] = 776;
		gw[9] = 776;
		gw[11] = 0x03030606;
		gw[12] = 0x02030202;
		gw[13] = 0x08080804;
		gw[14] = 16;
		gw[16] = 0x03030606;
		gw[17] = 0x02030202;
		gw[18] = 0x08080804;
		gw[19] = 16;
		gw[21] = 0x18104009;
		gw[22] = 0x00100610;
		memset(gb + 100, 0x32, 4);
	}
	nr3d_fixed_write();
	return 0;
}
EXPORT_SYMBOL(vpss_isp_init);

int vpss_isp_post_deal(void)
{
	return 0;
}
EXPORT_SYMBOL(vpss_isp_post_deal);

int vpss_isp_set_attr(u32 grp, int w, int h, const void *attr)
{
	u32 *gw, wh, size, idx, phys = 0;
	char name[32];

	if (grp >= N_GRP || !attr)
		return -1;
	gw = grps[grp];
	if (!gw[0]) {
		wh = (u32)(h * w);
		snprintf(name, sizeof(name), "yc3d_alpha[%d]", grp);
		size = (((wh + 35) / 36 + 15) & ~15u) + 0x1000;
		if (mmz_alloc(name, size, &phys))
			goto alpha_fail;
		gw[28] = size - 0x1000;
		gw[29] = phys;
		gw[27] = phys + 0x1000;
		gw[30] = 0x1000;
		snprintf(name, sizeof(name), "yc3d_frameidx[%d]", grp);
		idx = (((wh + 3) >> 2) + 15) & ~15u;
		if (mmz_alloc(name, idx + 0x400, &phys))
			goto alpha_fail;
		gw[34] = 1204;
		gw[32] = idx - 180;
		gw[33] = idx - 180 + phys;
		gw[31] = phys;
		snprintf(name, sizeof(name), "yc3d_fetch[%d]", grp);
		size = ((u32)(h + 4) * (3 * w + 48)) >> 1;
		if (mmz_alloc(name, size, &phys)) {
			pr_err("vpss: mmz_alloc yc3d_fetch failed!\n");
			return -1;
		}
		gw[36] = size;
		gw[38] = size;
		gw[35] = phys;
		gw[37] = phys;
		gw[0] = 1;
	}
	memcpy(&gw[1], attr, ATTR_LEN);
	return 0;
alpha_fail:
	pr_err("vpss: mmz_alloc yc3d_alpha failed!\n");
	return -1;
}
EXPORT_SYMBOL(vpss_isp_set_attr);

static u32 min_u(u32 v, u32 max)
{
	return v > max ? max : v;
}

/* 0..100 to 0..0x3ff, 50 at 256 */
static u32 gain(u32 v)
{
	u32 g = v <= 50 ? (v << 9) / 100 : 767 * (v - 50) / 50 + 256;

	return min_u(g, 0x3ff);
}

/* the 64-entry curve at words 184..247 from attribute byte 101 */
static void curve(u32 *gw, u32 v)
{
	u32 *c = gw + 184;
	int e;

	if (v <= 49) {
		u32 d = 2 * (50 - v), acc = 32;

		for (e = 0; e < 64; e++) {
			c[e] = min_u(d + (acc >> 6), 255);
			acc += 255 - 2 * d;
		}
	} else {
		int k = (85 * (v - 50) / 50) >> 2;
		int step = 256 / (64 - 3 * k), end = 2 * (32 - k);
		u32 acc = 0;

		for (e = 0; e <= k; e++)
			c[e] = 0;
		for (; e <= end; e++) {
			acc += step;
			c[e] = min_u(acc, 255);
		}
		for (; e < 64; e++)
			c[e] = 255;
	}
}

int vpss_isp_set_val(u32 grp, int w, int h, int full)
{
	u32 *gw, stride, s16, sz, store, fetch, b100, b101, b102, b103;
	u8 *gb;
	int i;

	if (grp >= N_GRP)
		return -1;
	gw = grps[grp];
	gb = (u8 *)gw;
	stride = ((u32)w + 15) & ~15u;
	s16 = stride >> 4;
	sz = (u32)(h + 4) * stride;
	fetch = gw[35] + 0x80000000u;
	store = gw[37] + 0x80000000u;

	/* the 3D noise reduction's addresses and values */
	gw[64] = (stride + 35) / 36;
	gw[44] = (stride + 107) / 108;
	gw[69] = (sz + fetch) >> 4;
	gw[74] = (sz + store) >> 4;
	gw[60] = (gw[31] + 0x80000000u) >> 4;
	gw[66] = fetch >> 4;
	gw[65] = gw[72] = !!gw[5];
	gw[62] = (gw[33] + 0x80000000u) >> 4;
	gw[73] = store >> 4;
	gw[43] = (gw[27] + 0x80000000u) >> 4;
	gw[70] = gw[71] = s16;
	gw[58] = (gw[29] + 0x80000000u) >> 4;
	gw[39] = gw[5] ? 2 : 0;
	gw[67] = gw[68] = s16;
	for (i = 75; i <= 78; i++)
		gw[i] = s16;
	gw[45] = gb[90];
	gw[46] = gb[90];
	gw[47] = gb[87];
	gw[48] = gb[86];
	gw[49] = gb[88];
	gw[50] = gb[89];
	gw[51] = gb[88] + 1;
	gw[52] = gb[89] + 1;
	gw[53] = gb[88] + 2;
	gw[54] = gb[85];
	gw[55] = gw[56] = gb[84] << 6;
	gw[57] = 2;
	if (full) {
		gw[55] = gw[56] = 0x3fc0;
		gw[48] = 255;
	}

	/* the luma 2D noise reduction (0x5000..) */
	gw[79] = !!gw[1];
	gw[80] = gb[29];
	gw[81] = min_u(2 * gb[29], 32);
	gw[82] = gb[28];
	gw[83] = min_u(3 * gb[28], 255);
	gw[85] = 0;
	/* the chroma's (0x2d000..) */
	gw[86] = !!gw[2];
	gw[87] = gb[37];
	gw[88] = min_u(2 * gb[37], 32);
	gw[89] = gb[36];
	gw[90] = min_u(3 * gb[36], 255);
	gw[92] = 0;

	/* the luma sharpening (0x2000..) */
	gw[258] = gb[53];
	gw[259] = 51;
	gw[260] = gb[52];
	gw[261] = gb[46];
	gw[262] = 51;
	gw[263] = gb[47];
	gw[264] = 51;
	gw[265] = gb[44];
	gw[266] = gb[45];
	gw[267] = gb[50];
	gw[268] = 51;
	gw[269] = gb[51];
	gw[270] = 51;
	gw[271] = gb[48];
	gw[272] = gb[49];
	gw[273] = 255 - gb[54];
	gw[274] = 255 - gb[55];
	gw[275] = gb[56];
	gw[276] = !!gw[3];
	/* the chroma's (0x2c000..) */
	gw[277] = gb[73];
	gw[278] = 51;
	gw[279] = gb[72];
	gw[280] = gb[66];
	gw[281] = 51;
	gw[282] = gb[67];
	gw[283] = 51;
	gw[284] = gb[64];
	gw[285] = gb[65];
	gw[286] = gb[70];
	gw[287] = 51;
	gw[288] = gb[71];
	gw[289] = 51;
	gw[290] = gb[68];
	gw[291] = gb[69];
	gw[292] = 255 - gb[74];
	gw[293] = 255 - gb[75];
	gw[294] = gb[76];
	gw[295] = !!gw[4];
	gw[299] = 0;

	/* the strengths, attribute bytes 96..99 (0..100) */
	b100 = min_u(gb[100], 100);
	b101 = min_u(gb[101], 100);
	b102 = min_u(gb[102], 100);
	b103 = min_u(gb[103], 100);
	gw[296] = gain(b100);
	gw[297] = gw[298] = gain(b102);
	if (b103 == 50) {
		gw[96] = 0;
		gw[97] = 0;
	} else {
		gw[96] = 1;
		gw[97] = min_u(((b103 << 8) / 50) - 256, 255);
	}
	curve(gw, b101);

	if (gw[39]) {
		nr3d_fixed_write();
		wr(0x4370, gw[43]);
		wr(0x4374, gw[44]);
		wr(0x437c, gw[58]);
		wr(0x4380, gw[57]);
		wr(0x42cc, gw[60]);
		wr(0x42d0, gw[64]);
		wr(0x4388, gw[62]);
		wr(0x40b0, gw[45]);
		wr(0x40b4, gw[46]);
		for (i = 0x41f0; i < 0x4234; i += 4)
			wr(i, gw[47]);
		wr(0x4234, gw[48]);
		wr(0x42b0, gw[49]);
		wr(0x42b4, gw[50]);
		wr(0x42a4, gw[51]);
		wr(0x42a8, gw[52]);
		wr(0x42bc, gw[53]);
		wr(0x4394, gw[54]);
		wr(0x4404, gw[55]);
		wr(0x4408, gw[56]);
		wr(0x20000, gw[66]);
		wr(0x20008, gw[67]);
		wr(0x2000c, gw[68]);
		wr(0x20010, gw[69]);
		wr(0x20018, gw[70]);
		wr(0x2001c, gw[71]);
		wr(0x21000, gw[73]);
		wr(0x21010, gw[74]);
		for (i = 0; i < 4; i++)
			wr(0x21020 + 4 * i, gw[75 + i]);
		wr(0x4008, 1);
	} else {
		wr(0x4008, 0);
	}
	wr(0x21034, gw[72]);
	wr(0x20040, gw[65]);
	wr(0x4000, gw[39]);
	wr(0x5030, gw[80]);
	wr(0x5034, gw[81]);
	wr(0x5048, gw[82]);
	wr(0x504c, gw[83]);
	wr(0x5090, gw[85]);
	wr(0x5000, gw[79]);
	wr(0x2d030, gw[87]);
	wr(0x2d034, gw[88]);
	wr(0x2d048, gw[89]);
	wr(0x2d04c, gw[90]);
	wr(0x2d090, gw[92]);
	wr(0x2d000, gw[86]);
	if (gw[276]) {
		static const u16 off[] = {
			0x2030, 0x2034, 0x2038, 0x20d0, 0x20d4, 0x20d8,
			0x20dc, 0x20e0, 0x20e4, 0x2180, 0x2184, 0x2188,
			0x218c, 0x2190, 0x2194, 0x2248, 0x224c, 0x2250,
		};

		for (i = 0; i < ARRAY_SIZE(off); i++)
			wr(off[i], gw[258 + i]);
	}
	wr(0x2000, gw[276]);
	if (gw[295]) {
		static const u16 off[] = {
			0xc030, 0xc034, 0xc038, 0xc0d0, 0xc0d4, 0xc0d8,
			0xc0dc, 0xc0e0, 0xc0e4, 0xc180, 0xc184, 0xc188,
			0xc18c, 0xc190, 0xc194, 0xc248, 0xc24c, 0xc250,
		};

		for (i = 0; i < ARRAY_SIZE(off); i++)
			wr(0x20000 + off[i], gw[277 + i]);
	}
	wr(0x2c000, gw[295]);
	return 0;
}
EXPORT_SYMBOL(vpss_isp_set_val);

static int __init xm8520d_vpss_isp_init(void)
{
	return 0;
}

static void __exit xm8520d_vpss_isp_exit(void)
{
}

module_init(xm8520d_vpss_isp_init);
module_exit(xm8520d_vpss_isp_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D DVR VPSS noise reduction, compatible with vpss_isp.ko");
