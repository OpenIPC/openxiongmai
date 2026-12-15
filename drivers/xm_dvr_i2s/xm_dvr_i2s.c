// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_i2s: the XM8521DV200 DVR's audio (/dev/ai0..7, ai, ao, hdmi, ao1),
 * a drop-in replacement for its xm_i2s.ko (built as open_i2s.ko).
 *
 * Five I2S blocks at 0x10063000 + 0x1000 n, each with a control word (+0),
 * set-up (+4..+0x0c, +0x18, +0x2c, +0x30), transmit and receive status
 * (+0x10, +0x20; written 1 to rearm, 0 to clear) and a data port (+0x38):
 *
 *   0x10063000  IRQ 94  the AHD receivers' capture, eight channels
 *                       interleaved, 960 samples an interrupt: ai0..ai7
 *   0x10064000  IRQ 47  playback: ao1
 *   0x10065000  IRQ 48  HDMI playback (with the HDMI audio at 0x31040000): hdmi
 *   0x10066000  IRQ 49  the codec's capture: ai
 *   0x10067000  IRQ 95  the codec's playback: ao
 *
 * The others move 160 16-bit samples an interrupt. Each device has a 3200-
 * byte FIFO in memory: read() takes from it, write() puts in it, waiting
 * unless O_NONBLOCK; the channels of the eight-channel capture are only
 * filled while open. The codec (0x10068000) is set up at load for `rate`
 * (8000, 16000 or 32000) and 16 bits; codec_ai_init() and codec_ao_init()
 * are exported as theirs.
 *
 * ioctl 0x40044101 {0..100} on ao: the codec's volume (0 mutes); on hdmi:
 * mute (0) or not. `gpio=N` drives that pin high while ao is open, for a
 * speaker amplifier. /proc/umap/audio counts the blocks' events as theirs.
 *
 * Unlike theirs, a block's interrupt for a direction it has no device for
 * (the codec's capture-only and playback-only blocks) is counted nowhere
 * rather than in another device's statistics, and the ioctl takes its
 * argument with get_user().
 *
 * I2S_CHIP=xm8520d, the XM8520D DVR's xm_i2s.ko: three blocks from
 * 0x10065000 and eleven devices (no ao1):
 *
 *   0x10065000  IRQ 47  the AHD receivers' capture, as above: ai0..ai7
 *   0x10066000  IRQ 48  HDMI playback, 480 samples an interrupt (with the
 *                       HDMI audio at 0x31045000): hdmi
 *   0x10067000  IRQ 49  the codec's capture and playback: ai, ao
 *
 * The codec is acodec.ko's (0x10068000). ioctl 0x40044103 {on} on ao
 * mutes the codec's output (0) or not, on hdmi it sets the HDMI audio's
 * bit 1 (1) or clears it; 0x80044104 reads that back; other commands are
 * taken, with 0. `gpio=N` is driven low at load, high while ao is open.
 *
 * The XM8536E NVR has two xm_i2s.ko, picked by its loader from a board
 * strap:
 *
 * I2S_CHIP=xm8536d, the XM8536D NVR's xm_i2s.ko: the XM8520D's, without the
 * pin at 0x44.
 *
 * I2S_CHIP=xm8536e, its xm_i2s.ko (the internal codec): the XM8521DV200's
 * without the 0x10064000 block and ao1, eleven devices, the HDMI audio at
 * 0x31045000, its pins at 0x208, 0x20c and 0x230, and the codec's volume
 * through 0xc98/0xc9c/0x834 (codec_set_dac_gain()).
 *
 * I2S_XM8536E_EXT (../xm_dvr_i2s_ext, open_i2s_ext.ko), its xm_i2s_ext.ko
 * (an ES8311 codec on I2C bus 3, 0x18, through open_i2c's i2c_write()):
 * twelve devices as the XM8521DV200's, but the 0x10063000 block (IRQ 94) is
 * the ES8311's I2S, 160 samples an interrupt, capture to ai (only while it
 * is open) and playback from ao; the internal codec's blocks are set up as
 * for 8 kHz and given no interrupt.
 * The codec clocks are dividers in SYS +0x64 (bits 7:0 the ES8311's, 15:8
 * capture, 23:16 playback). As theirs, `ai_rate` sets the ES8311's and the
 * capture divider, and `ao_rate` only the internal codec's playback one:
 * ai and ao share the ES8311's block, so both run at `ai_rate`. ioctl
 * 0x40044101 {0..100} on ai sets the ES8311's ADC volume (0 is refused), on
 * ao its DAC volume, on hdmi the mute.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#if defined(I2S_XM8536E_EXT)
static int ai_rate = 8000;
module_param(ai_rate, int, 0444);
static int ao_rate = 8000;
module_param(ao_rate, int, 0444);
static int alc; /* taken, as theirs, and not used */
module_param(alc, int, 0444);
#elif !defined(I2S_XM8520D)
static int rate = 8000;
module_param(rate, int, 0444);
#endif
static int gpio;
module_param(gpio, int, 0444);

#define N_AHD 8 /* ai0..ai7 */
#define DEV_AI 8
#define DEV_AO 9
#define DEV_HDMI 10
#define FIFO_SIZE 3200
#define MINOR_BASE 100

#define CODEC_BASE 0x10068000
#define PIN_BASE 0x10020000
#ifdef I2S_XM8520D
#define N_DEV 11
#define I2S_BASE 0x10065000
#define I2S_SIZE 0x3000
#define HDMI_BASE 0x31045000
#define AHD_IRQ 47
#define BLK_MAX 480 /* samples an interrupt */
#define AO_SET_MUTE 0x40044103
#define AO_GET_MUTE 0x80044104
#elif defined(I2S_XM8536E)
#define N_DEV 11
#define I2S_BASE 0x10063000
#define I2S_SIZE 0x5000
#define HDMI_BASE 0x31045000
#define AHD_IRQ 94
#define BLK_MAX 160
#elif defined(I2S_XM8536E_EXT)
#define N_DEV 12
#define DEV_AO1 11
#define I2S_BASE 0x10063000
#define I2S_SIZE 0x5000
#define HDMI_BASE 0x31045000
#define BLK_MAX 160
#define SYS_BASE 0x20000000
#define ES8311_BUS 3
#define ES8311_ADDR 0x18
#else
#define N_DEV 12
#define DEV_AO1 11
#define I2S_BASE 0x10063000
#define I2S_SIZE 0x5000
#define HDMI_BASE 0x31040000
#define AHD_IRQ 94
#define BLK_MAX 160
#endif
/* the eight-channel capture block: not on the ES8311 boards */
#ifdef AHD_IRQ
#define HAS_AHD 1
#else
#define HAS_AHD 0
#endif

/* a block's registers */
#define B_CTRL 0x00
#define B_TX 0x10
#define B_RX 0x20
#define B_DATA 0x38

#ifndef I2S_XM8520D
#define AO_SET_VOLUME 0x40044101
#endif

struct audio_chn {
	wait_queue_head_t wq;
	spinlock_t lock;
	struct kfifo fifo;
	atomic_t open;
};

/* a device's counters: transmit underrun, empty, almost empty; receive
 * overrun, full, almost full; FIFO short */
struct audio_log {
	u32 underrun, empty, aempty;
	u32 overrun, full, afull;
	u32 buf_full, buf_empty;
};

/* one of the blocks besides the eight-channel capture */
struct i2s_block {
	int irq;
	u32 off; /* from I2S_BASE */
	int rx, tx; /* its devices, or -1 */
	u32 n; /* samples an interrupt */
	bool rx_open; /* capture kept only while its device is open */
};

#ifdef I2S_XM8520D
static const struct i2s_block blocks[] = {
	{ 48, 0x1000, -1, DEV_HDMI, 480 },
	{ 49, 0x2000, DEV_AI, DEV_AO, 160 },
};

/* each device's block, from I2S_BASE */
static const u32 dev_block[N_DEV] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0x2000, 0x2000, 0x1000,
};

static const char *const dev_name[N_DEV] = {
	"ai0", "ai1", "ai2", "ai3", "ai4", "ai5", "ai6", "ai7",
	"ai", "ao", "hdmi",
};
#elif defined(I2S_XM8536E)
static const struct i2s_block blocks[] = {
	{ 48, 0x2000, -1, DEV_HDMI, 160 },
	{ 49, 0x3000, DEV_AI, -1, 160 },
	{ 95, 0x4000, -1, DEV_AO, 160 },
};

/* each device's block, from I2S_BASE */
static const u32 dev_block[N_DEV] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0x3000, 0x4000, 0x2000,
};

static const char *const dev_name[N_DEV] = {
	"ai0", "ai1", "ai2", "ai3", "ai4", "ai5", "ai6", "ai7",
	"ai", "ao", "hdmi",
};
#elif defined(I2S_XM8536E_EXT)
static const struct i2s_block blocks[] = {
	{ 94, 0x0000, DEV_AI, DEV_AO, 160, true },
	{ 47, 0x1000, -1, DEV_AO1, 160 },
	{ 48, 0x2000, -1, DEV_HDMI, 160 },
};

/* each device's block, from I2S_BASE */
static const u32 dev_block[N_DEV] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x2000, 0x1000,
};

static const char *const dev_name[N_DEV] = {
	"ai0", "ai1", "ai2", "ai3", "ai4", "ai5", "ai6", "ai7",
	"ai", "ao", "hdmi", "ao1",
};
#else
static const struct i2s_block blocks[] = {
	{ 47, 0x1000, -1, DEV_AO1, 160 },
	{ 48, 0x2000, -1, DEV_HDMI, 160 },
	{ 49, 0x3000, DEV_AI, -1, 160 },
	{ 95, 0x4000, -1, DEV_AO, 160 },
};

/* each device's block, from I2S_BASE */
static const u32 dev_block[N_DEV] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0x3000, 0x4000, 0x2000, 0x1000,
};

static const char *const dev_name[N_DEV] = {
	"ai0", "ai1", "ai2", "ai3", "ai4", "ai5", "ai6", "ai7",
	"ai", "ao", "hdmi", "ao1",
};
#endif

static void __iomem *i2s, *codec, *hdmi, *pins;
#ifdef I2S_XM8536E_EXT
static void __iomem *sys;

/* open_i2c's */
int i2c_write(int bus, u8 dev, u32 reg, int reg_bytes, u32 val, int val_bytes);
#endif
static struct audio_chn chns[N_DEV];
static struct audio_log logs[N_DEV];
/* the eight-channel block's: receive overrun, full, almost full (left 0
 * without it, as theirs), and transmit events */
static u32 ahd_overrun, ahd_full, ahd_afull;
#if HAS_AHD
static u32 ahd_tx[3];
static s16 ahd_buf[960];
#endif
static DEFINE_SPINLOCK(pin_lock);
/* a block's control word, which a capture and a playback device can share */
static DEFINE_MUTEX(ctrl_lock);
static struct miscdevice devs[N_DEV];
/* each block its own scratch: their interrupts can run at once */
static s16 blk_bufs[ARRAY_SIZE(blocks)][BLK_MAX];

static u32 i2s_rd(u32 off)
{
	return readl(i2s + off);
}

static void i2s_wr(u32 off, u32 v)
{
	writel(v, i2s + off);
}

static void codec_wr(u32 off, u32 v)
{
	writel(v, codec + off);
}

#ifndef I2S_XM8520D
static void codec_set_adc_gain(int db)
{
	u32 v;

	if (db < -12)
		v = 0x20;
	else if (db > 19)
		v = 0x3f;
	else
		v = (db + 12) | 0x20;
	codec_wr(0x81c, v);
}

static void codec_set_dac_mute(int mute)
{
	codec_wr(0x828, !mute);
	codec_wr(0x82c, !mute);
}

#ifdef I2S_XM8536E
/* the codec's playback gain, 0..7 */
static void codec_set_dac_gain(int g)
{
	codec_wr(0xc98, 1);
	codec_wr(0xc9c, 0x40000);
	codec_wr(0x834, clamp(g, 0, 7));
}
#endif

#ifdef I2S_XM8536E_EXT
/* a codec clock divider, a byte of SYS +0x64, by the rate in kHz */
static void sys_codec_clk(int shift, int khz)
{
	u32 d = khz == 16 ? 0x8b : khz == 32 ? 0x85 : 0x97;
	u32 v = readl(sys + 0x64) & ~(0xffu << shift);

	if (shift == 0) /* the ES8311's own */
		d = khz == 16 ? 0x83 : khz == 32 ? 0x81 : 0x87;
	writel(1, sys);
	writel(v | d << shift, sys + 0x64);
	writel(0, sys);
}

static int es8311_wr(u8 reg, u8 v)
{
	return i2c_write(ES8311_BUS, ES8311_ADDR, reg, 1, v, 1);
}

/* the ES8311 set up as theirs, in their order */
static void codec_es8311_init(int khz)
{
	static const u8 regs[][2] = {
		{ 0x45, 0x00 }, { 0x01, 0x30 }, { 0x02, 0x10 }, { 0x02, 0xa0 },
		{ 0x03, 0x10 }, { 0x16, 0x24 }, { 0x04, 0x20 }, { 0x05, 0x00 },
		{ 0x06, 0x15 }, { 0x07, 0x05 }, { 0x08, 0xff }, { 0x09, 0x0c },
		{ 0x0a, 0x0c }, { 0x0b, 0x00 }, { 0x0c, 0x00 }, { 0x10, 0x03 },
		{ 0x11, 0x7f }, { 0x00, 0xc0 }, { 0x0d, 0x01 }, { 0x01, 0x3f },
		{ 0x14, 0x10 }, { 0x12, 0x28 }, { 0x13, 0x00 }, { 0x0e, 0x02 },
		{ 0x0f, 0x44 }, { 0x15, 0x00 }, { 0x1b, 0x0a }, { 0x1c, 0x6a },
		{ 0x37, 0x08 }, { 0x44, 0x00 }, { 0x17, 0xfa }, { 0x32, 0x96 },
	};
	int i, bad = 0;

	sys_codec_clk(0, khz);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		if (es8311_wr(regs[i][0], regs[i][1]))
			bad++;
	if (bad)
		pr_err("audio: the ES8311 refused %d of its writes\n", bad);
}
#endif

/* the codec's capture: bits (8, 16, 20, 24), rate in kHz */
int codec_ai_init(int bits, int khz)
{
	codec_wr(0xa04, 1);
	codec_wr(0xac4, 1);
	codec_wr(0xb1c, 1);
	codec_wr(0xbac, 1);
	codec_wr(0xbbc, 1);
	codec_set_adc_gain(5);
	codec_wr(0x80c, 4);
	codec_wr(0x804, 1);
	codec_wr(0x000, 0);
	switch (bits) {
	case 8:
		codec_wr(0x008, 0);
		break;
	case 20:
		codec_wr(0x008, 2);
		break;
	case 24:
		codec_wr(0x008, 3);
		break;
	default:
		codec_wr(0x008, 1);
	}
	codec_wr(0x804, 1);
	codec_wr(0x800, 1);
	codec_wr(0x814, 1);
	codec_wr(0x818, 0);
	codec_wr(0x810, 1);
	if (bits == 16) {
		codec_wr(0x034, 0);
		codec_wr(0x038, 2);
	} else if (bits == 24) {
		codec_wr(0x034, 2);
		codec_wr(0x038, 0);
	}
	codec_wr(0x830, 1);
#ifdef I2S_XM8536E_EXT
	sys_codec_clk(8, khz);
	codec_wr(0x820, 1);
	codec_wr(0x000, 1);
	codec_es8311_init(khz);
	pr_info("ai_init: %dbit, %dKHz.\n", bits, khz);
#else
	if (khz == 32) {
		codec_wr(0x04c, 0);
		codec_wr(0x050, 1);
	}
	codec_wr(0x820, 1);
	codec_wr(0x000, 1);
#endif
	return 0;
}
EXPORT_SYMBOL(codec_ai_init);

/* the codec's playback, rate in kHz */
int codec_ao_init(int khz)
{
	codec_wr(0xc04, 1);
	codec_wr(0xcc8, 0);
	codec_wr(0xd1c, 0);
	codec_wr(0xc90, 64);
	codec_wr(0xc94, 64);
	codec_wr(0xc98, 0);
	codec_wr(0xca0, 512);
	codec_wr(0xca4, 256);
	codec_wr(0xca8, 128);
	codec_wr(0xcac, 7130310);
	codec_wr(0xcb0, 83886);
	codec_wr(0xcb4, 5452590);
	codec_wr(0xcb8, 419430);
	codec_wr(0xcbc, 8);
	codec_wr(0xcc0, 2);
	codec_wr(0xcc4, 3);
	codec_wr(0x018, 0);
	codec_wr(0xc00, 0);
#ifdef I2S_XM8536E_EXT
	/* theirs is set up for 8 kHz whatever the rate, but for its clock */
	codec_wr(0x220, 0);
	codec_wr(0x3e8, 15);
	codec_wr(0x3ec, 524255231);
	sys_codec_clk(16, khz);
#else
	if (khz == 32) {
		codec_wr(0x220, 1);
		codec_wr(0x3e8, 14);
		codec_wr(0x3ec, 524255103);
	} else {
		codec_wr(0x220, 0);
		codec_wr(0x3e8, 15);
		codec_wr(0x3ec, 524255231);
	}
#endif
	codec_wr(0x020, 3);
	codec_wr(0x024, 1);
	codec_set_dac_mute(1);
	codec_wr(0x85c, 1);
	codec_wr(0x824, 1);
	codec_wr(0x018, 1);
#ifdef I2S_XM8536E
	codec_set_dac_gain(3);
#else
	codec_wr(0x834, 3);
#endif
#ifdef I2S_XM8536E_EXT
	/* the speaker stays off until something is played */
	codec_set_dac_mute(1);
	pr_info("Shut down SPK.\n");
	pr_info("ao_init: %dKHz.\n", khz);
#endif
	return 0;
}
EXPORT_SYMBOL(codec_ao_init);
#endif

static int dev_of(struct file *file)
{
	int i = iminor(file_inode(file)) - MINOR_BASE;

	return i >= 0 && i < N_DEV ? i : -1;
}

/* the HDMI audio's toggle when its block runs empty */
static void hdmi_kick(void)
{
	u32 v = readl(hdmi + 0x14);

	writel(v | 4, hdmi + 0x14);
	writel(v & ~4u, hdmi + 0x14);
}

#if HAS_AHD
/* the eight-channel capture */
static irqreturn_t ahd_int(int irq, void *data)
{
	u32 tx = i2s_rd(B_TX), rx = i2s_rd(B_RX);
	unsigned long flags;
	int i, c;

	if (tx & 1) {
		ahd_tx[0]++;
		i2s_wr(B_TX, 0);
	}
	if (tx & 4) {
		ahd_tx[2]++;
		for (i = 0; i < 960; i++)
			i2s_wr(B_DATA, 0);
	}
	if (tx & 2) {
		ahd_tx[1]++;
		for (i = 0; i < 1920; i++)
			i2s_wr(B_DATA, 0);
	}
	if (rx & 0x10) {
		ahd_afull++;
		/* sample i is channel i % 8 */
		for (i = 0; i < 960; i++)
			ahd_buf[120 * (i & 7) + (i >> 3)] = i2s_rd(B_DATA);
		for (c = 0; c < N_AHD; c++) {
			if (!atomic_read(&chns[c].open))
				continue;
			spin_lock_irqsave(&chns[c].lock, flags);
			if (kfifo_in(&chns[c].fifo, (u8 *)&ahd_buf[120 * c],
				     240) < 240)
				logs[c].buf_full++;
			spin_unlock_irqrestore(&chns[c].lock, flags);
			wake_up_interruptible(&chns[c].wq);
		}
	}
	if (rx & 8)
		ahd_full++;
	if (rx & 1) {
		ahd_overrun++;
		i2s_wr(B_RX, 0);
	}
	i2s_wr(B_TX, 1);
	i2s_wr(B_RX, 1);
	return IRQ_HANDLED;
}
#endif

/* one of the 160-sample blocks */
static irqreturn_t blk_int(int irq, void *data)
{
	const struct i2s_block *b = data;
	u32 base = b->off, tx = i2s_rd(base + B_TX), rx = i2s_rd(base + B_RX);
	s16 *blk_buf = blk_bufs[b - blocks];
	unsigned long flags;
	int i;

	if (tx & 1) {
		if (b->tx >= 0)
			logs[b->tx].underrun++;
		i2s_wr(base + B_TX, 0);
		if (b->tx == DEV_HDMI)
			hdmi_kick();
	}
	if ((tx & 4) && b->tx >= 0) {
		struct audio_chn *ch = &chns[b->tx];
		u32 n;

		logs[b->tx].aempty++;
		memset(blk_buf, 0, 2 * b->n);
		spin_lock_irqsave(&ch->lock, flags);
		n = kfifo_out(&ch->fifo, (u8 *)blk_buf, 2 * b->n);
		spin_unlock_irqrestore(&ch->lock, flags);
		if (n < 2 * b->n)
			logs[b->tx].buf_empty++;
		wake_up_interruptible(&ch->wq);
		for (i = 0; i < b->n; i++)
			writew(blk_buf[i], i2s + base + B_DATA);
	}
	if (tx & 2) {
		if (b->tx >= 0)
			logs[b->tx].empty++;
		if (b->tx == DEV_HDMI)
			hdmi_kick();
		for (i = 0; i < 2 * b->n; i++)
			writew(0, i2s + base + B_DATA);
	}
	if (rx & 0x10) {
		for (i = 0; i < b->n; i++)
			blk_buf[i] = readw(i2s + base + B_DATA);
		if (b->rx >= 0 &&
		    (!b->rx_open || atomic_read(&chns[b->rx].open))) {
			struct audio_chn *ch = &chns[b->rx];

			logs[b->rx].afull++;
			spin_lock_irqsave(&ch->lock, flags);
			/* the ES8311's capture counts a FIFO full only when
			 * less than 40 bytes went in, as theirs */
			if (kfifo_in(&ch->fifo, (u8 *)blk_buf, 2 * b->n) <
			    (b->rx_open ? 40 : 2 * b->n))
				logs[b->rx].buf_full++;
			spin_unlock_irqrestore(&ch->lock, flags);
			wake_up_interruptible(&ch->wq);
		}
	}
	if ((rx & 8) && b->rx >= 0)
		logs[b->rx].full++;
	if (rx & 1) {
		if (b->rx >= 0)
			logs[b->rx].overrun++;
		i2s_wr(base + B_RX, 0);
	}
	i2s_wr(base + B_TX, 1);
	i2s_wr(base + B_RX, 1);
	return IRQ_HANDLED;
}

static void fifo_reset(struct audio_chn *ch)
{
	unsigned long flags;

	spin_lock_irqsave(&ch->lock, flags);
	kfifo_reset(&ch->fifo);
	spin_unlock_irqrestore(&ch->lock, flags);
}

static int ai_open(struct inode *inode, struct file *file)
{
	int i = dev_of(file);
	u32 ctrl;

	if (i < 0)
		return -ENODEV;
	/* the count and its first open's writes together, against a close */
	mutex_lock(&ctrl_lock);
	if (atomic_inc_return(&chns[i].open) != 1)
		goto out;
	fifo_reset(&chns[i]);
	/* ai0 and ai start their block */
	if (i == 0 || i == DEV_AI) {
		ctrl = i2s_rd(dev_block[i]) & ~0x20u;
		i2s_wr(dev_block[i], ctrl);
		mdelay(1);
		i2s_wr(dev_block[i], ctrl | 0x25);
	}
out:
	mutex_unlock(&ctrl_lock);
	return 0;
}

static int ai_release(struct inode *inode, struct file *file)
{
	int i = dev_of(file);
	u32 ctrl;

	if (i < 0)
		return 0;
	mutex_lock(&ctrl_lock);
	if (atomic_dec_and_test(&chns[i].open) && (i == 0 || i == DEV_AI)) {
		ctrl = i2s_rd(dev_block[i]);
		if (i < N_AHD)
			ctrl &= ~1u;
		i2s_wr(dev_block[i], ctrl & ~4u);
	}
	mutex_unlock(&ctrl_lock);
	return 0;
}

static ssize_t ai_read(struct file *file, char __user *buf, size_t count,
		       loff_t *ppos)
{
	int i = dev_of(file);
	struct audio_chn *ch;
	unsigned long flags;
	u32 n;
	u8 *tmp;

	if (i < 0)
		return -ENODEV;
	ch = &chns[i];
	if (file->f_flags & O_NONBLOCK) {
		if (kfifo_is_empty(&ch->fifo))
			return -EAGAIN;
	}
	/* no more than the FIFO holds, or the wait never ends */
	count = min_t(size_t, count, kfifo_size(&ch->fifo));
	if (!(file->f_flags & O_NONBLOCK) &&
	    wait_event_interruptible(ch->wq, kfifo_len(&ch->fifo) >= count)) {
		return -ERESTARTSYS;
	}
	tmp = kmalloc(count, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	spin_lock_irqsave(&ch->lock, flags);
	n = kfifo_out(&ch->fifo, tmp, count);
	spin_unlock_irqrestore(&ch->lock, flags);
	if (copy_to_user(buf, tmp, n)) {
		kfree(tmp);
		pr_err("audio: ai_read copy_to_user error.\n");
		return -1;
	}
	kfree(tmp);
	return n;
}

static int ao_open(struct inode *inode, struct file *file)
{
	int i = dev_of(file);
	unsigned long flags;
	u32 b;

	if (i < 0)
		return -ENODEV;
	mutex_lock(&ctrl_lock);
	if (atomic_inc_return(&chns[i].open) != 1) {
		mutex_unlock(&ctrl_lock);
		return 0;
	}
	b = dev_block[i];
	if (i == DEV_AO && gpio > 0) {
		/* the speaker amplifier on */
		spin_lock_irqsave(&pin_lock, flags);
		writel(0xc00, pins + 4 * gpio);
		spin_unlock_irqrestore(&pin_lock, flags);
	} else if (i == DEV_HDMI) {
		writel(60, hdmi + 0xe0);
		writel(4, hdmi + 0x14);
		writel(0, hdmi + 0x14);
	}
	fifo_reset(&chns[i]);
	i2s_wr(b, i2s_rd(b) | 3);
	mutex_unlock(&ctrl_lock);
	return 0;
}

static int ao_release(struct inode *inode, struct file *file)
{
	int i = dev_of(file);
	u32 b;

	if (i < 0)
		return 0;
	mutex_lock(&ctrl_lock);
	if (!atomic_dec_and_test(&chns[i].open)) {
		mutex_unlock(&ctrl_lock);
		return 0;
	}
#ifdef I2S_XM8520D
	if (i == DEV_AO && gpio > 0)
		writel(0x400, pins + 4 * gpio); /* the amplifier off */
	else
#endif
	if (i == DEV_HDMI)
		writel(0, hdmi + 0xe0);
	b = dev_block[i];
	i2s_wr(b, i2s_rd(b) & ~2u);
	mutex_unlock(&ctrl_lock);
	return 0;
}

static ssize_t ao_write(struct file *file, const char __user *buf,
			size_t count, loff_t *ppos)
{
	int i = dev_of(file);
	struct audio_chn *ch;
	unsigned long flags;
	u32 n;
	u8 *tmp;

	if (i < 0)
		return -ENODEV;
	ch = &chns[i];
	if (file->f_flags & O_NONBLOCK) {
		if (kfifo_is_full(&ch->fifo))
			return -EAGAIN;
	}
	count = min_t(size_t, count, kfifo_size(&ch->fifo));
	if (!(file->f_flags & O_NONBLOCK) &&
	    wait_event_interruptible(ch->wq, kfifo_avail(&ch->fifo) >= count)) {
		return -ERESTARTSYS;
	}
	tmp = kmalloc(count, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;
	if (copy_from_user(tmp, buf, count)) {
		kfree(tmp);
		pr_err("audio: ao_hdmi_write copy_from_user error.\n");
		return -1;
	}
	spin_lock_irqsave(&ch->lock, flags);
	n = kfifo_in(&ch->fifo, tmp, count);
	spin_unlock_irqrestore(&ch->lock, flags);
	kfree(tmp);
	return n;
}

#ifdef I2S_XM8520D
static long ao_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int i = dev_of(file);
	u32 v;

	switch (cmd) {
	case AO_SET_MUTE:
		if (get_user(v, (u32 __user *)arg))
			return -EFAULT;
		if (i == DEV_AO) {
			codec_wr(0x98, v ? 0 : 0xc0);
		} else if (i == DEV_HDMI) {
			if (v)
				writel(readl(hdmi + 0x14) | 2, hdmi + 0x14);
			else
				writel(readl(hdmi + 0x14) & ~2u, hdmi + 0x14);
		} else {
			return -1;
		}
		return 0;
	case AO_GET_MUTE:
		if (i == DEV_AO)
			v = !readl(codec + 0x98);
		else if (i == DEV_HDMI)
			v = (readl(hdmi + 0x14) >> 1) & 1;
		else
			v = 0;
		/* copy_to_user: 3.10's put_user() trips -Wdiscarded-qualifiers */
		if (copy_to_user((void __user *)arg, &v, sizeof(v)))
			return -EFAULT;
		return i == DEV_AO || i == DEV_HDMI ? 0 : -1;
	}
	return 0;
}
#elif defined(I2S_XM8536E_EXT)
/* on ai and ao alike: the ES8311's ADC or DAC volume, the HDMI mute */
static long ao_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int i = dev_of(file);
	u32 v;

	if (cmd != AO_SET_VOLUME || get_user(v, (u32 __user *)arg))
		return -1;
	switch (i) {
	case DEV_AI:
		if (v >= 50 && v <= 100)
			return es8311_wr(0x17, v / 10 + 0xf5);
		if (v >= 1 && v < 50)
			return es8311_wr(0x17, v * 5);
		return -1;
	case DEV_AO:
		if (v >= 50 && v <= 100)
			return es8311_wr(0x32, (v + 25) * 2);
		if (v < 50)
			return es8311_wr(0x32, v * 3);
		return -1;
	case DEV_HDMI:
		if (v)
			writel(readl(hdmi + 0x14) & ~2u, hdmi + 0x14);
		else
			writel(readl(hdmi + 0x14) | 2, hdmi + 0x14);
		return 0;
	}
	return -1;
}
#else
static long ao_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int i = dev_of(file);
	u32 v;

	if (cmd != AO_SET_VOLUME || get_user(v, (u32 __user *)arg))
		return -1;
	switch (i) {
	case DEV_AO:
		codec_set_dac_mute(!v);
		if (v > 100)
			return -1;
#ifdef I2S_XM8536E
		codec_set_dac_gain(v / 13);
#else
		codec_wr(0x834, v / 13);
#endif
		return 0;
	case DEV_HDMI:
		if (v)
			writel(readl(hdmi + 0x14) & ~2u, hdmi + 0x14);
		else
			writel(readl(hdmi + 0x14) | 2, hdmi + 0x14);
		return 0;
	}
	return -1;
}
#endif

static const struct file_operations ai_fops = {
	.owner = THIS_MODULE,
#ifdef I2S_XM8536E_EXT
	.unlocked_ioctl = ao_ioctl,
#endif
	.read = ai_read,
	.open = ai_open,
	.release = ai_release,
};

static const struct file_operations ao_fops = {
	.owner = THIS_MODULE,
	.write = ao_write,
	.unlocked_ioctl = ao_ioctl,
	.open = ao_open,
	.release = ao_release,
};

static int audio_show(struct seq_file *m, void *v)
{
#if defined(I2S_XM8520D) || defined(I2S_XM8536E)
	static const int ao_dev[] = { DEV_HDMI, DEV_AO };
#else
	static const int ao_dev[] = { DEV_HDMI, DEV_AO1, DEV_AO };
#endif
	int c;

	seq_printf(m, "[AUDIO] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_printf(m, "-----------AI CHN STATUS-----------------\n");
	seq_printf(m, "Chn  Overrun  Full  Afull  BufFull\n");
	for (c = 0; c < N_AHD; c++)
		seq_printf(m, "%-3d  %-7d  %-4d  %-5d  %-7d\n", c, ahd_overrun,
			   ahd_full, ahd_afull, logs[c].buf_full);
	seq_printf(m, "%-3d  %-7d  %-4d  %-5d  %-7d\n", DEV_AI,
		   logs[DEV_AI].overrun, logs[DEV_AI].full, logs[DEV_AI].afull,
		   logs[DEV_AI].buf_full);
	seq_printf(m, "-----------AO CHN STATUS-----------------\n");
	seq_printf(m, "Chn  Underrun  Empty  AEmpty  BufEmpty\n");
	for (c = 0; c < ARRAY_SIZE(ao_dev); c++) {
		const struct audio_log *l = &logs[ao_dev[c]];

		seq_printf(m, "%-3d  %-8d  %-5d  %-6d  %-8d\n", c, l->underrun,
			   l->empty, l->aempty, l->buf_empty);
	}
	return 0;
}

static int audio_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, audio_show, NULL);
}

static const struct file_operations audio_proc_fops = {
	.owner = THIS_MODULE,
	.open = audio_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

/* a block's reset and set-up; enable its control word last */
static void block_init(u32 off, u32 w4, u32 wc, u32 samples, u32 ctrl)
{
	i2s_wr(off + B_CTRL, 0x30);
	mdelay(10);
	i2s_wr(off + B_TX, 0);
	i2s_wr(off + B_RX, 0);
	i2s_wr(off + 0x04, w4);
	i2s_wr(off + 0x08, 15);
	if (wc)
		i2s_wr(off + 0x0c, wc);
	i2s_wr(off + 0x18, samples);
	i2s_wr(off + 0x2c, samples);
	if (off == 0 && HAS_AHD)
		i2s_wr(off + 0x30, 0xff001f);
	if (ctrl)
		i2s_wr(off + B_CTRL, ctrl);
}

#ifdef I2S_XM8520D
static void hw_init(void)
{
	int k;

	for (k = 0; k < 3; k++)
		writel(0x84, pins + 0x28 + 4 * k);
	/* the XM8536D's leaves 0x44 alone */
	for (k = IS_ENABLED(I2S_XM8536D) ? 1 : 0; k < 3; k++)
		writel(0x88, pins + 0x44 + 4 * k);
	if (gpio > 0)
		writel(0x400, pins + 4 * gpio);
	block_init(0x0000, 0x61f, 16, 960, 0x200b0);
	block_init(0x1000, 0x61f, 6, 480, 0x283f8);
	block_init(0x2000, 0x61f, 8, 160, 0x2c2b8);
}
#elif defined(I2S_XM8536E)
static void hw_init(void)
{
	bool low = rate == 8000 || rate == 16000;
	static const u32 pin_off[] = { 0x208, 0x20c, 0x230 };
	int k;

	for (k = 0; k < 3; k++)
		writel(0x84, pins + pin_off[k]);
	block_init(0x0000, 0x61f, 16, 960, 0x200b0);
	block_init(0x2000, 0x61f, 6, 160, 0x283f8);
	block_init(0x3000, 0x605, low ? 8 : rate == 32000 ? 4 : 0, 160,
		   low ? 0x2e3f8 : rate == 32000 ? 0x2e2b8 : 0);
	block_init(0x4000, 0x1b, low ? 8 : rate == 32000 ? 4 : 0, 160,
		   low ? 0x2c3f8 : rate == 32000 ? 0x2c2b8 : 0);
	codec_ai_init(16, rate / 1000);
	codec_ao_init(rate / 1000);
}
#elif defined(I2S_XM8536E_EXT)
static void hw_init(void)
{
	static const u32 pin_off[] = { 0x390, 0x398, 0x39c };
	int k;

	block_init(0x0000, 0x61f, 16, 160, 0x2c2b7);
	for (k = 0; k < 3; k++)
		writel(0x84, pins + pin_off[k]);
	block_init(0x1000, 0x61f, 96, 160, 0x2c2b8);
	block_init(0x2000, 0x61f, 6, 160, 0x283f8);
	/* the internal codec's, as theirs: for 8 kHz, with no interrupt */
	block_init(0x3000, 0x605, 8, 160, 0x2e3f8);
	block_init(0x4000, 0x1b, 8, 160, 0x2c3f8);
	codec_ai_init(16, ai_rate / 1000);
	codec_ao_init(ao_rate / 1000);
}
#else
static void hw_init(void)
{
	bool low = rate == 8000 || rate == 16000;
	static const u32 pin_off[] = { 0x040, 0x048, 0x04c, 0x390, 0x398,
				       0x39c };
	int k;

	for (k = 0; k < 3; k++)
		writel(0x84, pins + pin_off[k]);
	block_init(0x0000, 0x61f, 16, 960, 0x200b0);
	for (k = 3; k < 6; k++)
		writel(0x84, pins + pin_off[k]);
	block_init(0x1000, 0x61f, 96, 160, 0x2c2b8);
	block_init(0x2000, 0x61f, 6, 160, 0x283f8);
	block_init(0x3000, 0x605, low ? 8 : rate == 32000 ? 4 : 0, 160,
		   low ? 0x2e3f8 : rate == 32000 ? 0x2e2b8 : 0);
	block_init(0x4000, 0x1b, low ? 8 : rate == 32000 ? 4 : 0, 160,
		   low ? 0x2c3f8 : rate == 32000 ? 0x2c2b8 : 0);
	codec_ai_init(16, rate / 1000);
	codec_ao_init(rate / 1000);
}
#endif

/* the interrupting blocks' playback and capture off, as their last closes */
static void hw_stop(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(blocks); i++)
		i2s_wr(blocks[i].off + B_CTRL,
		       i2s_rd(blocks[i].off + B_CTRL) & ~6u);
}

static void unmap_all(void)
{
	if (i2s)
		iounmap(i2s);
	if (codec)
		iounmap(codec);
	if (hdmi)
		iounmap(hdmi);
	if (pins)
		iounmap(pins);
#ifdef I2S_XM8536E_EXT
	if (sys)
		iounmap(sys);
#endif
}

static int __init xm_dvr_i2s_init(void)
{
	int i, ret, n_irq = 0, n_dev = 0;

	i2s = ioremap(I2S_BASE, I2S_SIZE);
	codec = ioremap(CODEC_BASE, 0x1000);
	pins = ioremap(PIN_BASE, 0x1000);
	hdmi = ioremap(HDMI_BASE, 0x1000);
#ifdef I2S_XM8536E_EXT
	sys = ioremap(SYS_BASE, 0x100);
	if (!sys) {
		ret = -ENOMEM;
		goto unmap;
	}
#endif
	if (!i2s || !codec || !pins || !hdmi) {
		pr_err("audio: hdmi ioremap  in base failed!\n");
		ret = -ENOMEM;
		goto unmap;
	}
	hw_init();
	for (i = 0; i < N_DEV; i++) {
		init_waitqueue_head(&chns[i].wq);
		spin_lock_init(&chns[i].lock);
		atomic_set(&chns[i].open, 0);
		ret = kfifo_alloc(&chns[i].fifo, FIFO_SIZE, GFP_KERNEL);
		if (ret) {
			pr_err("audio: g_fifo alloc failed!\n");
			goto fifos;
		}
	}
	writel(0, hdmi + 0xe0);
#if HAS_AHD
	ret = request_irq(AHD_IRQ, ahd_int, 0, "audio", NULL);
	if (ret)
		goto irq;
#endif
	for (n_irq = 0; n_irq < ARRAY_SIZE(blocks); n_irq++) {
		ret = request_irq(blocks[n_irq].irq, blk_int, 0, "audio",
				  (void *)&blocks[n_irq]);
		if (ret)
			goto irqs;
	}
	for (n_dev = 0; n_dev < N_DEV; n_dev++) {
		devs[n_dev].minor = MINOR_BASE + n_dev;
		devs[n_dev].name = dev_name[n_dev];
		devs[n_dev].fops = n_dev <= DEV_AI ? &ai_fops : &ao_fops;
		ret = misc_register(&devs[n_dev]);
		if (ret) {
			pr_err("audio: ai register device failed!\n");
			goto misc;
		}
	}
	if (!proc_create("umap/audio", 0644, NULL, &audio_proc_fops))
		pr_err("audio proc crate failed!\n");
	return 0;
misc:
	while (n_dev--)
		misc_deregister(&devs[n_dev]);
irqs:
	while (n_irq--)
		free_irq(blocks[n_irq].irq, (void *)&blocks[n_irq]);
#if HAS_AHD
	free_irq(AHD_IRQ, NULL);
irq:
#endif
	pr_err("audio: request_irq failed!\n");
	i = N_DEV;
fifos:
	hw_stop();
	while (i--)
		kfifo_free(&chns[i].fifo);
unmap:
	unmap_all();
	return ret;
}

static void __exit xm_dvr_i2s_exit(void)
{
	int i;

	remove_proc_entry("umap/audio", NULL);
	for (i = 0; i < N_DEV; i++)
		misc_deregister(&devs[i]);
	hw_stop();
	for (i = 0; i < ARRAY_SIZE(blocks); i++)
		free_irq(blocks[i].irq, (void *)&blocks[i]);
#if HAS_AHD
	free_irq(AHD_IRQ, NULL);
#endif
	for (i = 0; i < N_DEV; i++)
		kfifo_free(&chns[i].fifo);
	unmap_all();
}

module_init(xm_dvr_i2s_init);
module_exit(xm_dvr_i2s_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8521DV200 and XM8520D DVR, XM8536E NVR audio, compatible with xm_i2s.ko");
