// SPDX-License-Identifier: GPL-2.0
/*
 * xm_v200_venc: the V200 series' VENC frame queue, a drop-in replacement for
 * the vendor's venc.ko (/dev/venc_info; built as open_venc.ko).
 *
 * VPSS (or VI) hands the pictures bound to VENC to vb.ko's VENC list. A
 * thread takes them from there, has rgn.ko draw the OSD regions on them
 * (osd_process) and queues them, up to fifo_depth; past that they go back
 * to the free list. User space takes them from the queue and gives them
 * back when they are encoded:
 *
 *   0xc0284902  the next picture, waiting up to 2 s: a 40-byte record
 *               {VENC chn, phys, width, height, stride, 0, pts lo, pts hi,
 *               ...} with the buffer's descriptor address at word 8 (the
 *               XM535: word 9, after a word of the descriptor's own)
 *   0x40284903  that record back: the picture goes to the free list
 *   0x4900      start (the queue empty); 0x41044901 (0x40c44901 on the
 *               XM533, 0x40c04901 on the XM535W1) a channel's settings, for
 *               /proc; 0x40104904 16 bytes kept; 0x40284905 (XM535) the
 *               OSD regions composed on a channel's picture
 *
 * The thread waits from the first open of the device until 0x4900. The
 * buffer descriptors are vb.ko's: VENC_LAYOUT=v200 (XM530V200, XM533),
 * xm535 or xm232 at build time, as for open_vb.
 *
 * The XM232's differ: its thread draws nothing (its rgn.ko has no
 * osd_process; user space has the encoder compose a channel's regions with
 * 0x40104905 {chn, address, width, height}), and its records are 48 bytes
 * (0xc0304902 get, 0xc0304906 get without waiting, 0x40304903 back):
 * {chn, address, chroma address, width, height, stride, 0, 0, pts lo,
 * pts hi, the descriptor's word 10, descriptor}, the chroma at address +
 * stride x (word 10, or the height without it). 0x4907 wakes a waiting get
 * empty-handed. Its channel settings are 0x41a04901, 416 bytes ending in
 * the version 0x20250902.
 *
 * VENC_LAYOUT=xm8521dv200, the XM8521DV200 DVR's venc.ko: vb.ko's 72-byte
 * descriptor (bind at word 14, PTS at 12, the descriptor's word 9 its
 * own), a 40-byte record with the descriptor's address at word 8 and its
 * word 9 at word 5; a picture whose word 9 is 2 has rgn.ko composite the
 * channel's regions when it is taken (comp_osd_process). Its settings are
 * 0x40c04901 (192 bytes, kept whole), 0x40084904 takes 8 bytes, and it
 * imports hevc.ko's query_8x8_dec_err_cnt() for /proc/umap/venc.
 *
 * VENC_LAYOUT=xm8520d, the XM8520D DVR's venc.ko (2021): vb.ko's 64-byte
 * descriptor (phys at word 4, width 7, height 8, PTS 10, bind 12, the VENC
 * channel at 14), and a 32-byte record {chn, phys, width, height, pts lo,
 * pts hi, descriptor, 0}. The thread draws every picture's OSD
 * (osd_process with {width, height, phys, phys}) and runs whenever the
 * device is open; 0x4900 only empties the queue. Its settings are
 * 0x40b44901 (180 bytes, kept when word 1 is set), and the other commands
 * up to 4 are reported and taken, with 0.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/kthread.h>
#include <linux/list.h>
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

/* vb.ko and rgn.ko */
int vb_get_buf(u32 list, u32 size, void **buf, int ms);
int vb_put_buf(u32 list, void *buf);
#ifndef VENC_LAYOUT_XM232
int osd_process(void *frame, void *bind);
#endif
#ifdef VENC_LAYOUT_XM8521DV200
#define VENC_LAYOUT_DVR
#endif
#ifdef VENC_LAYOUT_XM8520D
#define W_PHYS 4
#define W_STRIDE 7 /* the OSD's picture width: the vendor's, not a stride */
#define W_WIDTH 7
#define W_HEIGHT 8
#define W_PTS 10
#define W_BIND 12
#define REC_WORDS 8
#define REC_BUF 6
#endif
#if defined(VENC_LAYOUT_XM535) || defined(VENC_LAYOUT_XM232) || \
	defined(VENC_LAYOUT_DVR)
int comp_osd_process(void *frame, void *bind);
#endif

#if defined(VENC_LAYOUT_XM232)
#define W_ADDR 4  /* the address the encoder reads (a compressed view) */
#define W_STRIDE 7
#define W_WIDTH 8
#define W_HEIGHT 9
#define W_LINES 10 /* when set, the luma's lines in the buffer */
#define W_PTS 12
#define W_BIND 16
#define REC_WORDS 12
#define REC_BUF 11
#elif defined(VENC_LAYOUT_XM8520D)
#elif defined(VENC_LAYOUT_DVR)
#define W_OWN 9	   /* 2: composite the regions when the picture is taken */
#define W_BIND 14
#define W_PTS 12
#define REC_BUF 8
#elif defined(VENC_LAYOUT_XM535)
#define W_OWN 9	   /* the XM535's word: set, the OSD is done already */
#define W_BIND 14  /* id, dev, chn */
#define W_PTS 12
#define REC_BUF 9  /* the descriptor's address in the record */
#else
#define W_BIND 12
#define W_PTS 10
#define REC_BUF 8
#endif
#if !defined(W_ADDR) && !defined(VENC_LAYOUT_XM8520D)
#define W_PHYS 4
#define W_STRIDE 6
#define W_WIDTH 7
#define W_HEIGHT 8
#define REC_WORDS 10
#endif

#define VB_FREE 0
#define VB_VENC 2

#define VENC_GET (0xc0004902 | (REC_WORDS * 4) << 16)
#define VENC_RELEASE (0x40004903 | (REC_WORDS * 4) << 16)
#define VENC_INIT 0x4900
#ifdef VENC_LAYOUT_DVR
#define VENC_SET4 0x40084904
#else
#define VENC_SET4 0x40104904
#endif
#define VENC_NR_CFG 1
#define N_CHN 33
#ifdef VENC_LAYOUT_XM232
#define VENC_OSD 0x40104905
#define VENC_GET_NOWAIT 0xc0304906
#define VENC_WAKE 0x4907
#define VENC_NR_MAX 8
#define CFG_MAX 0x1a0
#define CFG_VERSION 0x20250902 /* the settings' last word */
#elif defined(VENC_LAYOUT_DVR)
#define VENC_NR_MAX 5
#define CFG_MAX 0xc0
#elif defined(VENC_LAYOUT_XM8520D)
#define VENC_NR_MAX 4
#define CFG_MAX 0xb4
#else
#define VENC_OSD 0x40284905
#define VENC_NR_MAX 5
#define CFG_MAX 0x104
#endif

static unsigned int fifo_depth = 4;
module_param(fifo_depth, uint, 0644);
MODULE_PARM_DESC(fifo_depth, "venc list fifo depth");

/* a picture: vb.ko's descriptor, words 0 and 1 its list link */
struct pic {
	struct list_head node;
	u32 w[];
};
#define WORD(p, n) ((p)->w[(n) - 2])

static LIST_HEAD(fifo);
static DEFINE_SPINLOCK(fifo_lock);
static DECLARE_WAIT_QUEUE_HEAD(fifo_wq);
static struct {
	u32 vb_fail, fifo_full, fifo_empty, count, max;
} state;
static u8 chn_cfg[N_CHN][CFG_MAX];
static u32 chn_cfg_size;
#ifdef VENC_LAYOUT_XM232
/* the settings: written by the ioctl, read whole for /proc */
static DEFINE_MUTEX(cfg_lock);
#define CFG_LOCK() mutex_lock(&cfg_lock)
#define CFG_UNLOCK() mutex_unlock(&cfg_lock)
#else
#define CFG_LOCK() do { } while (0)
#define CFG_UNLOCK() do { } while (0)
#endif
#ifdef VENC_LAYOUT_DVR
static u32 set4[2];
#elif !defined(VENC_LAYOUT_XM8520D)
static u32 set4[4];
#endif
static atomic_t opens = ATOMIC_INIT(0);
static volatile int wait_init;
#ifdef VENC_LAYOUT_XM232
static volatile int force_wake;
#endif
static struct task_struct *thread;

/* the pictures user space holds, to take back only those */
#define MAX_OUT 64
static void *out[MAX_OUT];

static void out_add(void *p)
{
	int i;

	for (i = 0; i < MAX_OUT; i++)
		if (!out[i]) {
			out[i] = p;
			return;
		}
}

static bool out_take(void *p)
{
	int i;

	for (i = 0; i < MAX_OUT; i++)
		if (p && out[i] == p) {
			out[i] = NULL;
			return true;
		}
	return false;
}

static void drop(struct pic *p)
{
	memset(&WORD(p, W_BIND), 0, 12);
	if (vb_put_buf(VB_FREE, p))
		pr_err("venc: put buffer %p failed\n", p);
}

static int venc_thread(void *arg)
{
	while (!kthread_should_stop()) {
		struct pic *p;
		unsigned long flags;
		u32 frame[4];

#ifdef VENC_LAYOUT_XM8520D
		/* theirs runs whenever the device is open */
		if (!atomic_read(&opens)) {
#else
		if (!atomic_read(&opens) || wait_init) {
#endif
			schedule_timeout_interruptible(1);
			continue;
		}
		if (vb_get_buf(VB_VENC, 0, (void **)&p, 2000)) {
			state.vb_fail++;
			schedule_timeout_interruptible(1);
			continue;
		}
		if (state.count >= fifo_depth) {
			state.fifo_full++;
			drop(p);
			continue;
		}
#if defined(VENC_LAYOUT_XM535) || defined(VENC_LAYOUT_DVR)
		if (!WORD(p, W_OWN))
#endif
#ifndef VENC_LAYOUT_XM232
		{
			frame[0] = WORD(p, W_STRIDE);
			frame[1] = WORD(p, W_HEIGHT);
			frame[2] = frame[3] = WORD(p, W_PHYS);
			osd_process(frame, &WORD(p, W_BIND));
		}
#else
		(void)frame;
#endif
		spin_lock_irqsave(&fifo_lock, flags);
		list_add_tail(&p->node, &fifo);
		state.count++;
		if (state.count > state.max)
			state.max = state.count;
		spin_unlock_irqrestore(&fifo_lock, flags);
		wake_up(&fifo_wq);
	}
	return 0;
}

static void venc_start(void)
{
	unsigned long flags;

	spin_lock_irqsave(&fifo_lock, flags);
	INIT_LIST_HEAD(&fifo);
	memset(&state, 0, sizeof(state));
	spin_unlock_irqrestore(&fifo_lock, flags);
#ifndef VENC_LAYOUT_XM8520D
	/* the XM8520D's keeps the settings and the pictures handed out */
	CFG_LOCK();
	memset(chn_cfg, 0, sizeof(chn_cfg));
	CFG_UNLOCK();
	memset(set4, 0, sizeof(set4));
	memset(out, 0, sizeof(out));
#endif
	wait_init = 0;
}

static long venc_get(void __user *arg, bool wait)
{
	struct pic *p = NULL;
	unsigned long flags;
	u32 r[REC_WORDS];
	long t;

#ifdef VENC_LAYOUT_XM232
	if (wait) {
		force_wake = 0;
		t = wait_event_interruptible_timeout(
			fifo_wq, !list_empty(&fifo) || force_wake,
			msecs_to_jiffies(2000));
		force_wake = 0;
		if (t <= 0) {
			state.fifo_empty++;
			return -ERESTARTSYS;
		}
	}
#else
	t = wait_event_interruptible_timeout(fifo_wq, !list_empty(&fifo),
					     msecs_to_jiffies(2000));
	if (t <= 0) {
		state.fifo_empty++;
		return -ERESTARTSYS;
	}
#endif
	spin_lock_irqsave(&fifo_lock, flags);
	if (!list_empty(&fifo)) {
		p = list_first_entry(&fifo, struct pic, node);
		list_del(&p->node);
		state.count--;
	}
	spin_unlock_irqrestore(&fifo_lock, flags);
	if (!p)
		return -ERESTARTSYS;
	memset(r, 0, sizeof(r));
	r[0] = WORD(p, W_BIND + 2);
#ifdef VENC_LAYOUT_XM232
	r[1] = WORD(p, W_ADDR);
	r[2] = WORD(p, W_ADDR) + WORD(p, W_STRIDE) *
		(WORD(p, W_LINES) ? WORD(p, W_LINES) : WORD(p, W_HEIGHT));
	r[3] = WORD(p, W_WIDTH);
	r[4] = WORD(p, W_HEIGHT);
	r[5] = WORD(p, W_STRIDE);
	r[8] = WORD(p, W_PTS);
	r[9] = WORD(p, W_PTS + 1);
	r[10] = WORD(p, W_LINES);
#elif defined(VENC_LAYOUT_XM8520D)
	r[1] = WORD(p, W_PHYS);
	r[2] = WORD(p, W_WIDTH);
	r[3] = WORD(p, W_HEIGHT);
	r[4] = WORD(p, W_PTS);
	r[5] = WORD(p, W_PTS + 1);
#else
	r[1] = WORD(p, W_PHYS);
	r[2] = WORD(p, W_WIDTH);
	r[3] = WORD(p, W_HEIGHT);
	r[4] = WORD(p, W_STRIDE);
	r[6] = WORD(p, W_PTS);
	r[7] = WORD(p, W_PTS + 1);
#endif
#ifdef VENC_LAYOUT_XM535
	r[8] = WORD(p, W_OWN);
#endif
#ifdef VENC_LAYOUT_DVR
	r[5] = WORD(p, W_OWN);
#endif
	r[REC_BUF] = (u32)(uintptr_t)p;
	out_add(p);
	if (copy_to_user(arg, r, sizeof(r))) {
		/* the caller has no handle to release it with: back to VB */
		pr_err("venc: copy_to_user failed\n");
		out_take(p);
		drop(p);
		return -EFAULT;
	}
#ifdef VENC_LAYOUT_DVR
	if (r[5] == 2) {
		/* the regions composited onto the picture: {w, h, addr, addr} */
		u32 frame[4] = { r[2], r[3], r[1], r[1] };

		comp_osd_process(frame, &WORD(p, W_BIND));
	}
#endif
	return 0;
}

static long venc_release(void __user *arg)
{
	u32 r[REC_WORDS];
	struct pic *p;

	if (copy_from_user(r, arg, sizeof(r))) {
		pr_err("venc: copy_from_user failed\n");
		return -1;
	}
	p = (struct pic *)(uintptr_t)r[REC_BUF];
	if (!out_take(p)) {
		pr_err("venc: release of no picture %#x\n", r[REC_BUF]);
		return -1;
	}
	memset(&WORD(p, W_BIND), 0, 12);
	if (vb_put_buf(VB_FREE, p)) {
		pr_err("venc: put buffer failed\n");
		return -1;
	}
	return 0;
}

static long venc_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	u32 size = _IOC_SIZE(cmd);

	if (_IOC_TYPE(cmd) != 0x49 || _IOC_NR(cmd) > VENC_NR_MAX)
		return -ENOTTY;
	switch (cmd) {
	case VENC_GET:
		return venc_get(uarg, true);
	case VENC_RELEASE:
		return venc_release(uarg);
	case VENC_INIT:
		venc_start();
		return 0;
#ifndef VENC_LAYOUT_XM8520D
	case VENC_SET4:
		if (copy_from_user(set4, uarg, sizeof(set4)))
			break;
		return 0;
#endif
#ifdef VENC_LAYOUT_XM232
	case VENC_GET_NOWAIT:
		return venc_get(uarg, false);
	case VENC_WAKE:
		force_wake = 1;
		wake_up(&fifo_wq);
		return 0;
	case VENC_OSD: {
		/* {chn, address, width, height}: picture {w, h, addr, addr} */
		u32 r[4], frame[4], bind[3] = {7, 0, 0};

		if (copy_from_user(r, uarg, sizeof(r)))
			break;
		frame[0] = r[2];
		frame[1] = r[3];
		frame[2] = frame[3] = r[1];
		bind[2] = r[0];
		comp_osd_process(frame, bind);
		return 0;
	}
#endif
#ifdef VENC_LAYOUT_XM535
	case VENC_OSD: {
		u32 r[10], frame[4] = {0}, bind[3] = {7, 0, 0};

		if (copy_from_user(r, uarg, sizeof(r)))
			break;
		frame[0] = r[2];
		frame[1] = r[3];
		frame[2] = frame[3] = r[1];
		bind[2] = r[0];
		comp_osd_process(frame, bind);
		return 0;
	}
#endif
	}
	if (_IOC_NR(cmd) == VENC_NR_CFG && _IOC_DIR(cmd) == _IOC_WRITE &&
	    size >= 8 && size <= CFG_MAX) {
		/* a channel's settings: {chn, enabled, ...} */
		u8 c[CFG_MAX];
		u32 chn, on;

		if (copy_from_user(c, uarg, size))
			goto fault;
		memcpy(&chn, c, 4);
		memcpy(&on, c + 4, 4);
#ifdef VENC_LAYOUT_DVR
		/* theirs keeps the whole record, whatever word 1 says */
		if (size != CFG_MAX)
			goto bad;
		if (chn > 32) {
			pr_err("VENC_INFO err: chn invaild %d\n", chn);
			return 0;
		}
		memcpy(chn_cfg[chn], c, size);
		chn_cfg_size = size;
		return 0;
#endif
#ifdef VENC_LAYOUT_XM8520D
		/* kept whole while word 1 is set, else left as it was */
		if (size != CFG_MAX)
			goto bad;
		if (chn > 32) {
			pr_err("VENC_INFO err: chn invaild %d\n", chn);
			return 0;
		}
		if (on)
			memcpy(chn_cfg[chn], c, size);
		chn_cfg_size = size;
		return 0;
#endif
#ifdef CFG_VERSION
		if (size != CFG_MAX ||
		    *(u32 *)(c + CFG_MAX - 4) != CFG_VERSION) {
			pr_err("venc: settings version mismatch %x %x\n",
			       *(u32 *)(c + CFG_MAX - 4), CFG_VERSION);
			return -1;
		}
#endif
		if (chn >= N_CHN) {
			pr_err("venc: chn %u is invalid\n", chn);
			return 0;
		}
		CFG_LOCK();
		chn_cfg_size = size;
		if (on)
			memcpy(chn_cfg[chn], c, size);
		else
			memset(chn_cfg[chn] + 4, 0, 4);
		CFG_UNLOCK();
		return 0;
	}
#ifdef VENC_LAYOUT_DVR
bad:
	pr_err("VENC_INFO: unsupported cmd[%x]!\n", cmd);
	return -1;
#endif
#ifdef VENC_LAYOUT_XM8520D
bad:
	/* theirs reports the command and takes it */
	pr_err("VENC_INFO: unsupported cmd[%x]!\n", cmd);
	return 0;
#endif
	pr_err("venc: command error %x\n", cmd);
	return -1;
fault:
	pr_err("venc: copy_from_user failed\n");
	return -1;
}

static int venc_open(struct inode *inode, struct file *file)
{
	if (atomic_inc_return(&opens) == 1)
		wait_init = 1; /* until the pipeline says it starts */
	return 0;
}

static int venc_close(struct inode *inode, struct file *file)
{
	atomic_dec(&opens);
	return 0;
}

#ifdef VENC_LAYOUT_XM232
/*
 * XM232's venc.ko prints its /proc/umap/venc and /proc/umap/h26x from the
 * channel settings user space hands it (0x41a04901, kept here as
 * chn_cfg), the VB FIFO counters, fifo_depth and the 16 bytes of 0x40104904
 * (the encoder thread's status). Word n of a channel's settings: rec[n].
 */
#define T_H264 0x60
#define T_H265 0x109
#define T_JPEG 0x1a

/* a copy of channel c's settings, whole */
static bool chn_rec(u32 c, u32 *rec)
{
	CFG_LOCK();
	memcpy(rec, chn_cfg[c], CFG_MAX);
	CFG_UNLOCK();
	return rec[1] != 0;
}

static u8 rec_b(const u32 *rec, u32 off)
{
	return ((const u8 *)rec)[off];
}

static const char *venc_type(u32 t)
{
	switch (t) {
	case T_H264:
		return "H264";
	case T_H265:
		return "H265";
	case T_JPEG:
		return "JPEG";
	}
	pr_info("unknow venc type %d\n", t);
	return "unknow";
}

static void venc_row(struct seq_file *s, u32 c, const u32 *v, int n)
{
	int i;

	seq_printf(s, "%-2d  ", c);
	for (i = 0; i < n; i++)
		seq_printf(s, "%-8d ", v[i]);
	seq_puts(s, "\n");
}

static void venc_names(struct seq_file *s, const char *const *names, int n,
		       int cols)
{
	int i;

	seq_puts(s, "NO. ");
	for (i = 0; i < cols; i++)
		seq_printf(s, "%-8s ", i < n ? names[i] : "Res");
	seq_puts(s, "\n");
}

static int venc_show(struct seq_file *s, void *v)
{
	static const char *const hw1[] = {
		"KnlTO", "ItfTO", "Floss", "NBslossV", "NBslossJ", "RBslossJ",
		"RBslossJ", "RDDV", "HostFS", "HostFS", "HostBsL"};
	static const char *const hw2[] = {"StLate", "EndLate", "TimeOut",
					  "EncSlow", "MulMatch"};
	static const char *const hw3[] = {"EndSta", "Halt"};
	u32 *rec = kmalloc(CFG_MAX, GFP_KERNEL); /* each reader its own */
	u32 c;
	int i;

	if (!rec)
		return -ENOMEM;
	seq_puts(s, "\n\n[VENC] openxiongmai xm_v200_venc\n");
	seq_puts(s, "-------VIBUF FIFO STATUS----------------------------------------------------------\n");
	seq_puts(s, "VbFail  FifoFull  FifoEmpty  FifoDepth  MaxDepth\n");
	seq_printf(s, "%-6d  %-8d  %-9d  %-9d  %-8d\n", state.vb_fail,
		   state.fifo_full, state.fifo_empty, state.count, fifo_depth);
	seq_puts(s, "-------THREAD STATUS----------------------------------------------------------\n");
	seq_puts(s, "     --264--            --jpg--                                               \n");
	seq_puts(s, "Count      Line     Count      Line     \n");
	seq_printf(s, "%-10u %-8d %-10u %-8d \n", set4[0], set4[1], set4[2],
		   set4[3]);
	seq_puts(s, "-------VENC CHN ATTR--------------------------------------------------------------\n");
	seq_puts(s, "NO. Width  Height  Type  Field  VIField  StreamType  Sequence  FreeBytes  BusyBytes\n");
	for (c = 0; c < N_CHN; c++)
		if (chn_rec(c, rec))
			seq_printf(s, "%-2d  %-5d  %-6d  %-4s  %-5d  %-7d  %-10d  %-8d  %-9d  %-9d\t\n",
				   c, rec[3], rec[4], venc_type(rec[5]),
				   rec_b(rec, 0x18), rec_b(rec, 0x19),
				   rec_b(rec, 0x1a), rec[7], rec[8], rec[9]);
	seq_puts(s, "-------VENC STREAM STATE--------------------------------------------------------------\n");
	seq_puts(s, "NO. Start  SucCnt   ErrCnt  BufErr  FreeCnt  BusyCnt  UserGet  UserRls  GetTimes  Interval(us)  Min(us)  Max(us)  Ave(us)  FramRate\n");
	for (c = 0; c < N_CHN; c++)
		if (chn_rec(c, rec))
			seq_printf(s, "%-2d  %-5s  %-8d %-6d  %-6d  %-7d  %-7d  %-7d  %-7d  %-8d  %-12d  %-7d  %-7d  %-7d  %-8d\n",
				   c, rec[0x16] ? "Y" : "N", rec[0x14],
				   rec[0x15], rec[0x18], rec[0xa], rec[0xb],
				   rec[0xc], rec[0xd], rec[0xe], rec[0xf],
				   rec[0x11], rec[0x10], rec[0x12], rec[0x13]);
	seq_puts(s, "-------VENC DEBUG STATUS--------------------------------------------------------------\n");
	seq_puts(s, "NO. MaxLast   MaxNow    CntNF     BoostNF   RcNf      ErrNF     SchedTO   7\n");
	for (c = 0; c < N_CHN; c++) {
		if (!chn_rec(c, rec))
			continue;
		seq_printf(s, "%-2d", c);
		for (i = 0; i < 8; i++)
			seq_printf(s, "  %-8d", rec[0x19 + i]);
		seq_puts(s, " \n");
	}
	seq_puts(s, "-------VENC HW STATUS--------------------------------------------------------------\n");
	venc_names(s, hw1, ARRAY_SIZE(hw1), 16);
	for (c = 0; c < N_CHN; c++)
		if (chn_rec(c, rec))
			venc_row(s, c, rec + 0x29, 16);
	venc_names(s, hw2, ARRAY_SIZE(hw2), 8);
	for (c = 0; c < N_CHN; c++)
		if (chn_rec(c, rec))
			venc_row(s, c, rec + 0x39, 8);
	venc_names(s, hw3, ARRAY_SIZE(hw3), 8);
	for (c = 0; c < N_CHN; c++)
		if (chn_rec(c, rec))
			venc_row(s, c, rec + 0x41, 8);
	kfree(rec);
	return 0;
}

static int h26x_show(struct seq_file *s, void *v)
{
	u32 *rec = kmalloc(CFG_MAX, GFP_KERNEL); /* each reader its own */
	const u32 *r; /* the vendor's view: r[-1] the channel */
	u32 c;

	if (!rec)
		return -ENOMEM;
	r = rec + 1;
	seq_puts(s, "\n\n[H26X] openxiongmai xm_v200_venc\n");
	seq_puts(s, "----------------------------------CHN ATTR------------------------------------\n");
	seq_puts(s, "ID  Width  Height  InLBase     InCbBase    InCrBase    MainStr  H26X+    1/4PixelMv  Ltr  Rfc  Rfw  Sb  Prv  Hcs  Fb\n");
	for (c = 0; c < N_CHN; c++) {
		if (!chn_rec(c, rec) || (r[1] != T_H265 && r[1] != T_H264))
			continue;
		seq_printf(s, "%-2d  %-5d  %-6d  0x%-8x  0x%-8x  0x%-8x  %-7s  %-7s  %-10s  %-3d  %-3d  %-3d  %-2d  %-3d  %-3d  %-2d\n",
			   r[-1], r[0x48], r[0x49], r[0x4a], r[0x4b], r[0x4c],
			   c ? "NO" : "YES", rec_b(r, 0x134) ? "enable" : "disable",
			   r[0x4e] ? "NO" : "YES", rec_b(r, 0x13c),
			   rec_b(r, 0x13d), rec_b(r, 0x13e), rec_b(r, 0x13f),
			   rec_b(r, 0x140), rec_b(r, 0x141), rec_b(r, 0x142));
	}
	seq_puts(s, "-------------------------------STREAM BUFFER----------------------------------\n");
	seq_puts(s, "ID  OutBase     Size      OverFlow  streamType\n");
	for (c = 0; c < N_CHN; c++) {
		if (!chn_rec(c, rec) || (r[1] != T_H265 && r[1] != T_H264))
			continue;
		seq_printf(s, "%-2d  0x%-8x  %-8d  %-8d %-10s\n", r[-1], r[0x51],
			   r[0x52], r[0x53],
			   rec_b(r, 0x150) == 1 ? " BYTE" : " NAL");
	}
	seq_puts(s, "-------------------------------RC  INFO -----------------------------------\n");
	seq_puts(s, "ID  CamMode  CusId  Qp  IQpMin  IQpMax  PQpMin  PQpMax  GOPLen  FrameCnt  GopBitCnt  IFrameBit  FrameBit  RcMod  BitRate  SrcFR  DstFR\n");
	for (c = 0; c < N_CHN; c++) {
		static const char *const rc[] = {"VBR", "CBR", "FIXQP", "ADVBR"};
		const char *mode;

		if (!chn_rec(c, rec) || (r[1] != T_H265 && r[1] != T_H264))
			continue;
		if (r[0x61] < ARRAY_SIZE(rc)) {
			mode = rc[r[0x61]];
		} else {
			pr_info("unknow rcMode %d\n", r[0x61]);
			mode = "unknow";
		}
		seq_printf(s, "%-2d  %-7d  %-5d  %-2d  %-6d  %-6d  %-6d  %-6d  %-6d  %-8d  %-9d  %-9d  %-8d  %-5s  %-8d %-5d  %-5d\n",
			   r[-1], r[0x5a], r[0x5b], r[0x55], r[0x56], r[0x57],
			   r[0x58], r[0x59], r[0x5c], r[0x5d], r[0x5e], r[0x5f],
			   r[0x60], mode, r[0x62], r[0x63], r[0x64]);
	}
	seq_puts(s, "\n\n[JPEG] openxiongmai xm_v200_venc\n");
	seq_puts(s, "-------------------------------JPEG INFO -----------------------------------\n");
	seq_puts(s, "ID  Width  Height  Rotation\tCodingType  CodedSize  UseJpeg422  Prv\n");
	for (c = 0; c < N_CHN; c++) {
		const char *rot;

		if (!chn_rec(c, rec) || r[1] != T_JPEG)
			continue;
		switch (r[0x4a]) {
		case 0:
			rot = "NONE";
			break;
		case 1:
			rot = "270";
			break;
		case 2:
			rot = "90";
			break;
		default:
			pr_info("unknow rotate type %d\n", r[0x4a]);
			rot = "unknow";
		}
		seq_printf(s, "%-2d  %-5d  %-6d  %-8s\t%-10s  %-9d  %-10s  %-3d\n",
			   r[-1], r[0x48], r[0x49], rot,
			   r[0x4b] == 1 ? "SLICE" : "WHOLE", r[0x4c],
			   r[0x4d] ? "TRUE" : "FALSE", rec_b(r, 0x138));
	}
	kfree(rec);
	return 0;
}

static int h26x_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, h26x_show, NULL);
}

static const struct file_operations h26x_proc_fops = {
	.owner = THIS_MODULE,
	.open = h26x_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
#elif defined(VENC_LAYOUT_XM8520D)
/*
 * The XM8520D's venc.ko prints /proc/umap/venc and /proc/umap/h26x from
 * the 180-byte channel records user space hands it (0x40b44901), the VB
 * FIFO counters and fifo_depth. A record's word or byte at offset n: R(n),
 * B(n). /proc/umap/venc's type is the byte at 20 (1 H.265, 2 H.264,
 * 4 JPEG), /proc/umap/h26x's the word at 8.
 */
#define R(n) (*(const u32 *)(rec + (n)))
#define B(n) (rec[(n)])
#define T_H264 0x60
#define T_H265 0x109
#define T_JPEG 0x1a

static int venc_show(struct seq_file *s, void *v)
{
	const u8 *rec;
	const char *t;
	u32 c;

	seq_puts(s, "\n\n[VENC] openxiongmai xm_v200_venc\n");
	seq_puts(s, "-------VIBUF FIFO STATUS----------------------------------------------------------\n");
	seq_puts(s, "VbFail  FifoFull  FifoEmpty  FifoDepth  MaxDepth\n");
	seq_printf(s, "%-6d  %-8d  %-9d  %-9d  %-8d\n", state.vb_fail,
		   state.fifo_full, state.fifo_empty, state.count, fifo_depth);
	seq_puts(s, "-------VENC CHN ATTR--------------------------------------------------------------\n");
	seq_puts(s, "NO. Width  Height  Type  Field  VIField  StreamType  Sequence  freeBytes  busyBytes\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4))
			continue;
		switch (B(20)) {
		case 1:
			t = "H265";
			break;
		case 2:
			t = "H264";
			break;
		case 4:
			t = "JPEG";
			break;
		default:
			pr_info("unknow venc type %d\n", B(20));
			t = "unknow";
		}
		seq_printf(s, "%-2d  %-5d  %-6d  %-4s  %-5d  %-7d  %-10d  %-8d  %-9d  %-9d\t\n",
			   c, R(12), R(16), t, B(21), B(22), B(23), R(24),
			   R(28), R(32));
	}
	seq_puts(s, "-------VENC STREAM STATE--------------------------------------------------------------\n");
	seq_puts(s, "NO. Start  SucCnt   ErrCnt  GetFrErr  BufErr  FreeCnt  BusyCnt  UserGet  UserRls  GetTimes  Interval(us)  min(us)  max(us)  FramRate\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4))
			continue;
		seq_printf(s, "%-2d  %-5s  %-8d %-6d  %-8d  %-6d  %-7d  %-7d  %-7d  %-7d  %-8d  %-12d  %-7d  %-7d  %-8d\n",
			   c, R(80) ? "Y" : "N", R(72), R(76), R(84), R(88),
			   R(36), R(40), R(44), R(48), R(52), R(56), R(64),
			   R(60), R(68));
	}
	return 0;
}

static int h26x_show(struct seq_file *s, void *v)
{
	const char *rot;
	const u8 *rec;
	u32 c;

	seq_puts(s, "\n\n[H26X] openxiongmai xm_v200_venc\n");
	seq_puts(s, "----------------------------------CHN ATTR------------------------------------\n");
	seq_puts(s, "ID  Width  Height  InLBase     InCbBase    InCrBase    MainStr  H26X+    1/4PixelMv\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || (R(8) != T_H265 && R(8) != T_H264))
			continue;
		seq_printf(s, "%-2d  %-5d  %-6d  0x%-8x  0x%-8x  0x%-8x  %-7s  %-7s  %-10s\n",
			   R(0), R(92), R(96), R(100), R(104), R(108),
			   c ? "NO" : "YES", B(112) ? "enable" : "disable",
			   R(116) ? "NO" : "YES");
	}
	seq_puts(s, "-------------------------------STREAM BUFFER----------------------------------\n");
	seq_puts(s, "ID  OutBase     Size      OverFlow  streamType\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || (R(8) != T_H265 && R(8) != T_H264))
			continue;
		seq_printf(s, "%-2d  0x%-8x  %-8d  %-8d %-10s\n", R(0), R(120),
			   R(124), R(128), B(132) == 1 ? " BYTE" : " NAL");
	}
	seq_puts(s, "-------------------------------RC  INFO -----------------------------------\n");
	seq_puts(s, "ID  QP  QPMin  QPMax  GOPLen  frameCnt  QpDelta  gopBitCnt  gopAvgBitCnt  rcMod  bitRate  frameRate\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || (R(8) != T_H265 && R(8) != T_H264))
			continue;
		seq_printf(s, "%-2d  %-2d  %-5d  %-5d  %-6d  %-8d  %-7d  %-8d\t%-8d  %-5s  %-8d  %-8d \n",
			   R(0), R(136), R(140), R(144), R(148), R(152),
			   R(156), R(160), R(164), R(168) == 1 ? "CBR" : "VBR",
			   R(172), R(176));
	}
	seq_puts(s, "\n\n[JPEG] openxiongmai xm_v200_venc\n");
	seq_puts(s, "-------------------------------JPEG INFO -----------------------------------\n");
	seq_puts(s, "ID  Width  Height  rotation\tcodingType  CodedSize  \n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || R(8) != T_JPEG)
			continue;
		rot = !R(100) ? "Disable" : R(100) == 1 ? "R-90" : "L-90";
		seq_printf(s, "%-2d  %-5d  %-6d  %-8s\t%-10s  %-9d               \n",
			   R(0), R(92), R(96), rot,
			   R(104) == 1 ? "SLICE" : "WHOLE", R(108));
	}
	return 0;
}

static int h26x_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, h26x_show, NULL);
}

static const struct file_operations h26x_proc_fops = {
	.owner = THIS_MODULE,
	.open = h26x_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
#undef R
#undef B
#elif defined(VENC_LAYOUT_DVR)
/*
 * The XM8521DV200's venc.ko prints /proc/umap/venc and /proc/umap/h26x
 * from the 192-byte channel records user space hands it (0x40c04901, kept
 * as chn_cfg), the VB FIFO counters, fifo_depth, the 8 bytes of
 * 0x40084904 (the encoder thread's count and line) and hevc.ko's count of
 * failed pictures. A record's word or byte at offset n: R(n), B(n).
 */
u32 query_8x8_dec_err_cnt(void);

#define R(n) (*(const u32 *)(rec + (n)))
#define B(n) (rec[(n)])
#define T_H264 0x60
#define T_H265 0x109
#define T_JPEG 0x1a

static int venc_show(struct seq_file *s, void *v)
{
	const u8 *rec;
	const char *t;
	u32 c;

	seq_puts(s, "\n\n[VENC] openxiongmai xm_v200_venc\n");
	seq_puts(s, "-------VIBUF FIFO STATUS----------------------------------------------------------\n");
	seq_puts(s, "VbFail  FifoFull  FifoEmpty  FifoDepth  MaxDepth\n");
	seq_printf(s, "%-6d  %-8d  %-9d  %-9d  %-8d\n", state.vb_fail,
		   state.fifo_full, state.fifo_empty, state.count, fifo_depth);
	seq_puts(s, "-------8x8DEC STATUS----------------------------------------------------------\n");
	seq_puts(s, "DecFail\n");
	seq_printf(s, "%u\n", query_8x8_dec_err_cnt());
	seq_puts(s, "-------THREAD STATUS----------------------------------------------------------\n");
	seq_puts(s, "Count      Line\n");
	seq_printf(s, "%-10u %-8d\n", set4[0], set4[1]);
	seq_puts(s, "-------VENC CHN ATTR--------------------------------------------------------------\n");
	seq_puts(s, "NO. Width  Height  Type  Field  VIField  StreamType  Sequence  FreeBytes  BusyBytes\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4))
			continue;
		switch (R(20)) {
		case T_H264:
			t = "H264";
			break;
		case T_H265:
			t = "H265";
			break;
		case T_JPEG:
			t = "JPEG";
			break;
		default:
			pr_info("unknow venc type %d\n", R(20));
			t = "unknow";
		}
		seq_printf(s, "%-2d  %-5d  %-6d  %-4s  %-5d  %-7d  %-10d  %-8d  %-9d  %-9d\t\n",
			   c, R(12), R(16), t, B(24), B(25), B(26), R(28),
			   R(32), R(36));
	}
	seq_puts(s, "-------VENC STREAM STATE--------------------------------------------------------------\n");
	seq_puts(s, "NO. Start  SucCnt   ErrCnt  BufErr  FreeCnt  BusyCnt  UserGet  UserRls  GetTimes  Interval(us)  Min(us)  Max(us)  Ave(us)  FramRate\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4))
			continue;
		seq_printf(s, "%-2d  %-5s  %-8d %-6d  %-6d  %-7d  %-7d  %-7d  %-7d  %-8d  %-12d  %-7d  %-7d  %-7d  %-8d\n",
			   c, R(88) ? "Y" : "N", R(80), R(84), R(96), R(40),
			   R(44), R(48), R(52), R(56), R(60), R(68), R(64),
			   R(72), R(76));
	}
	return 0;
}

static int h26x_show(struct seq_file *s, void *v)
{
	const char *rot;
	const u8 *rec;
	u32 c;

	seq_puts(s, "\n\n[H26X] openxiongmai xm_v200_venc\n");
	seq_puts(s, "----------------------------------CHN ATTR------------------------------------\n");
	seq_puts(s, "ID  Width  Height  InLBase     InCbBase    InCrBase    MainStr  H26X+    1/4PixelMv  Ltr  Rfc  Rfw\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || (R(8) != T_H265 && R(8) != T_H264))
			continue;
		seq_printf(s, "%-2d  %-5d  %-6d  0x%-8x  0x%-8x  0x%-8x  %-7s  %-7s  %-10s  %-3d  %-3d  %-3d\n",
			   R(0), R(100), R(104), R(108), R(112), R(116),
			   c ? "NO" : "YES", B(120) ? "enable" : "disable",
			   R(124) ? "NO" : "YES", B(128), B(129), B(130));
	}
	seq_puts(s, "-------------------------------STREAM BUFFER----------------------------------\n");
	seq_puts(s, "ID  OutBase     Size      OverFlow  streamType\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || (R(8) != T_H265 && R(8) != T_H264))
			continue;
		seq_printf(s, "%-2d  0x%-8x  %-8d  %-8d %-10s\n", R(0), R(132),
			   R(136), R(140), B(144) == 1 ? " BYTE" : " NAL");
	}
	seq_puts(s, "-------------------------------RC  INFO -----------------------------------\n");
	seq_puts(s, "ID  QP  QPMin  QPMax  GOPLen  frameCnt  QpDelta  gopBitCnt  gopAvgBitCnt  rcMod  bitRate  frameRate\n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || (R(8) != T_H265 && R(8) != T_H264))
			continue;
		seq_printf(s, "%-2d  %-2d  %-5d  %-5d  %-6d  %-8d  %-7d  %-8d\t%-8d  %-5s  %-8d  %-8d \n",
			   R(0), R(148), R(152), R(156), R(160), R(164),
			   R(168), R(172), R(176), R(180) == 1 ? "CBR" : "VBR",
			   R(184), R(188));
	}
	seq_puts(s, "\n\n[JPEG] openxiongmai xm_v200_venc\n");
	seq_puts(s, "-------------------------------JPEG INFO -----------------------------------\n");
	seq_puts(s, "ID  Width  Height  rotation\tcodingType  CodedSize  \n");
	for (c = 0; c < N_CHN; c++) {
		rec = chn_cfg[c];
		if (!R(4) || R(8) != T_JPEG)
			continue;
		switch (R(108)) {
		case 0:
			rot = "NONE";
			break;
		case 1:
			rot = "90";
			break;
		case 2:
			rot = "180";
			break;
		case 4:
			rot = "270";
			break;
		default:
			pr_info("unknow rotate type %d\n", R(108));
			rot = "unknow";
		}
		seq_printf(s, "%-2d  %-5d  %-6d  %-8s\t%-10s  %-9d               \n",
			   R(0), R(100), R(104), rot,
			   R(112) == 1 ? "SLICE" : "WHOLE", R(116));
	}
	return 0;
}

static int h26x_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, h26x_show, NULL);
}

static const struct file_operations h26x_proc_fops = {
	.owner = THIS_MODULE,
	.open = h26x_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};
#undef R
#undef B
#else
static int venc_show(struct seq_file *s, void *v)
{
	u32 c, w[6];

	seq_puts(s, "[VENC] openxiongmai xm_v200_venc\n\n");
	seq_puts(s, "-------VIBUF FIFO STATUS----------------------------------------------------------\n");
	seq_puts(s, "VbFail  FifoFull  FifoEmpty  FifoDepth  MaxDepth\n");
	seq_printf(s, "%-6u  %-8u  %-9u  %-9u  %-8u\n", state.vb_fail,
		   state.fifo_full, state.fifo_empty, state.count, state.max);
	seq_puts(s, "\n-------CHANNELS--------------------------------------------------------------------\n");
	seq_puts(s, "Chn  Type   Width  Height  BufSize\n");
	for (c = 0; c < N_CHN; c++) {
		memcpy(w, chn_cfg[c], sizeof(w));
		if (w[1])
			seq_printf(s, "%-3u  %#-5x  %-5u  %-6u  %#x\n", c, w[2], w[3],
				   w[4], chn_cfg_size > 0x24 ? *(u32 *)(chn_cfg[c] + 0x20) : 0);
	}
	return 0;
}
#endif

static int venc_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, venc_show, NULL);
}

static const struct file_operations venc_proc_fops = {
	.owner = THIS_MODULE,
	.open = venc_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations venc_fops = {
	.owner = THIS_MODULE,
	.open = venc_open,
	.release = venc_close,
	.unlocked_ioctl = venc_ioctl,
};

static struct miscdevice venc_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "venc_info",
	.fops = &venc_fops,
};

#ifdef VENC_LAYOUT_XM535
/* The XM535's venc.ko also carries the encoder memory book-keeping
 * (/dev/venc_mem), the XM533's venc_mem.ko: the same code, started first */
#define VENC_MEM_EMBEDDED
#include "../xm533_venc_mem/xm533_venc_mem.c"
#endif

#if defined(VENC_LAYOUT_XM232) || defined(VENC_LAYOUT_DVR) || \
	defined(VENC_LAYOUT_XM8520D)
#define XM232_REMOVE_H26X() remove_proc_entry("umap/h26x", NULL)
#else
#define XM232_REMOVE_H26X() do { } while (0)
#endif
#ifdef VENC_LAYOUT_XM535
#define XM535_VENC_MEM_EXIT() xm533_venc_mem_exit()
#else
#define XM535_VENC_MEM_EXIT() do { } while (0)
#endif

static int __init xm_v200_venc_init(void)
{
	int ret;

#ifdef VENC_LAYOUT_XM535
	ret = xm533_venc_mem_init();
	if (ret)
		return ret;
#endif
	venc_start();
#if defined(VENC_LAYOUT_XM232) || defined(VENC_LAYOUT_DVR) || \
	defined(VENC_LAYOUT_XM8520D)
	if (!proc_create("umap/h26x", 0444, NULL, &h26x_proc_fops))
		pr_err("venc: create h26x proc fail!\n");
#endif
	if (!proc_create("umap/venc", 0444, NULL, &venc_proc_fops))
		pr_err("venc: create venc proc fail!\n");
	ret = misc_register(&venc_misc);
	if (ret) {
		pr_err("venc: register device failed!\n");
		remove_proc_entry("umap/venc", NULL);
		XM232_REMOVE_H26X();
		XM535_VENC_MEM_EXIT();
		return ret;
	}
	thread = kthread_run(venc_thread, NULL, "venc_thread");
	if (IS_ERR(thread)) {
		thread = NULL;
		misc_deregister(&venc_misc);
		remove_proc_entry("umap/venc", NULL);
		XM232_REMOVE_H26X();
		XM535_VENC_MEM_EXIT();
		return -ENOMEM;
	}
	pr_info("venc: openxiongmai xm_v200_venc init ok\n");
	return 0;
}

static void __exit xm_v200_venc_exit(void)
{
	if (thread)
		kthread_stop(thread);
	misc_deregister(&venc_misc);
	remove_proc_entry("umap/venc", NULL);
	XM232_REMOVE_H26X();
	XM535_VENC_MEM_EXIT();
}

module_init(xm_v200_venc_init);
module_exit(xm_v200_venc_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("V200-series VENC frame queue, compatible with venc.ko");
