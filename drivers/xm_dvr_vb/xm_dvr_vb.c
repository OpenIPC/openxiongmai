// SPDX-License-Identifier: GPL-2.0
/*
 * xm_dvr_vb: the video buffer pools of the XM8520D and XM8521DV200 DVRs, a
 * drop-in replacement for their vendor vb.ko (built as open_vb.ko).
 *
 * The media modules (vi, vpss, venc, vo, vdec) take their frame buffers from
 * here and hand them on to each other. A buffer is a descriptor they read
 * and write directly, so its layout is the vendor's:
 *
 *   word 0, 1    the list it is on          word 2, 3  the list of every one
 *   word 4       physical address           word 5     size
 *   word 6..8    stride, width, height      word 9     (XM8521DV200: set
 *                                                       by a put)
 *   XM8520D:     words 10, 11 the PTS, 12..14 the bind (id, dev, chn);
 *                64 bytes, no reference count
 *   XM8521DV200: word 10 the reference count, 12, 13 the PTS, 14..16 the
 *                bind; 72 bytes
 *
 * DVR_VB=xm8520d (default) or xm8521dv200 at build time.
 *
 * Lists: 0 the free buffers, in size order; 1 VPSS's, 2 VENC's, 3 var's,
 * each with a wait queue. vb_get_buf(list, size, &buf, ms) takes the first
 * buffer (from the free list the first at least that big), waiting forever
 * (ms < 0, -512 on a signal), not at all (0) or ms (-512 if none came).
 * vb_put_buf(list, buf) gives it to a list. On the XM8521DV200 a get from
 * the free list counts a reference, vb_add_buf_reference() another, and a
 * put to the free list returns the buffer only when the last goes.
 *
 * /dev/vb: 0x41044201 the pools ({count, {size, count}[32]}); 0x4200 makes
 * them, one MMZ block "vb[size][count]" per pool of count buffers of size +
 * 0x10 rounded to 32 bytes, each with the "MEMORY BARRIERS" marker in its
 * last 16 (the XM8521DV200's fills the buffers with 0xaa first). A new
 * 0x4200 frees the blocks it made before, where every buffer is back on the
 * free list and no MMZ reset came since they were made (open_mmz's
 * mmz_free_named checks that and the name at the address under its lock);
 * the vendor's leaves them in MMZ until a reset, and so does this with an
 * MMZ module without that call. The get and put calls take a record
 * {list, size, a copy of the descriptor, its address, ms}; a put sets the
 * picture fields, the PTS and the bind from the copy. The address is checked
 * here (the vendor's takes it on trust), and so is a buffer already on a
 * list.
 */

#include <linux/fs.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/stddef.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <asm/cacheflush.h>

int mmz_alloc(const char *name, u32 size, u32 *phys);
/* taken with symbol_get(): open_mmz has both, an MMZ module without them
 * keeps the vendor's behaviour (the blocks stay until an MMZ reset) */
extern u32 mmz_resets(void);
extern int mmz_free_named(const char *name, u32 phys, u32 gen);

#define N_LISTS 4
#define MAX_POOLS 32
#define VB_ERESTART (-512) /* what the vendor's returns for a timeout too */

struct vb_buf {
	struct list_head list; /* words 0, 1 */
	struct list_head all; /* words 2, 3 */
	u32 phys, size;
	u32 stride, width, height;
	u32 w9;
#ifdef DVR_VB_XM8521DV200
	u32 ref, w11;
#endif
	u64 pts;
	u32 bind_id, bind_dev, bind_chn;
	u32 pad;
};

#ifdef DVR_VB_XM8521DV200
#define DESC_LEN 72
#else
#define DESC_LEN 64
#endif

/* /dev/vb's get and put record: 80 bytes on the XM8520D, 88 */
struct vb_rec {
	u32 list, size;
	struct vb_buf desc;
	u32 buf;
	s32 ms;
};

#define VB_IOC_CREATE 0x4200
#define VB_IOC_POOLS 0x41044201
#define VB_IOC_GET (0xc0004202 | sizeof(struct vb_rec) << 16)
#define VB_IOC_PUT (0x40004202 | sizeof(struct vb_rec) << 16)

static struct {
	u32 count;
	struct {
		u32 size, count;
	} pool[MAX_POOLS];
} cfg;

static struct {
	u32 cur, min;
} counts[MAX_POOLS];

/* the MMZ block of each pool made, freed when the pools are made again */
static struct {
	char name[32];
	u32 phys, gen; /* gen: MMZ's resets before it was allocated */
	bool known; /* gen read: MMZ can tell it is still ours */
} blocks[MAX_POOLS];
static u32 nblocks;

static struct list_head lists[N_LISTS];
static wait_queue_head_t waits[N_LISTS];
static LIST_HEAD(all_bufs);
static DEFINE_SPINLOCK(vb_lock);
static DEFINE_MUTEX(create_lock);
static const char marker[16] = "MEMORY BARRIERS";

static u32 npools(void)
{
	return min_t(u32, cfg.count, MAX_POOLS);
}

/* the pool of buffers of this size, -1 for none */
static int pool_of(u32 size)
{
	u32 i;

	for (i = 0; i < npools(); i++)
		if (cfg.pool[i].size == size)
			return i;
	return -1;
}

/* where a buffer of this size goes in the free list: before the first at
 * least as big */
static struct list_head *free_slot(u32 size)
{
	struct vb_buf *b;

	list_for_each_entry (b, &lists[0], list)
		if (b->size >= size)
			return &b->list;
	return &lists[0];
}

/* list_del() leaves the poison, list_add() a link: on a list or not */
static bool listed(struct vb_buf *b)
{
	return b->list.next != LIST_POISON1 && b->list.next;
}

/* a buffer the request can have: on list 0 one at least size big */
static bool has_fit(u32 list, u32 size)
{
	struct vb_buf *c;
	unsigned long flags;
	bool ok = false;

	spin_lock_irqsave(&vb_lock, flags);
	if (list) {
		ok = !list_empty(&lists[list]);
	} else {
		list_for_each_entry (c, &lists[0], list)
			if (c->size >= size) {
				ok = true;
				break;
			}
	}
	spin_unlock_irqrestore(&vb_lock, flags);
	return ok;
}

int vb_get_buf(u32 list, u32 size, struct vb_buf **out, int ms)
{
	struct vb_buf *b = NULL, *c;
	struct list_head *l;
	unsigned long flags;
	int p;

	*out = NULL;
	if (list >= N_LISTS) {
		pr_err("VB: list_type %d not support \n", list);
		return -1;
	}
	l = &lists[list];
	if (ms > 0) {
		long left = wait_event_interruptible_timeout(
			waits[list], has_fit(list, size), msecs_to_jiffies(ms));

		if (!left)
			return VB_ERESTART;
		/* a signal: theirs goes on and tries the list */
	} else if (ms < 0) {
		if (wait_event_interruptible(waits[list], has_fit(list, size)))
			return VB_ERESTART;
	}

	spin_lock_irqsave(&vb_lock, flags);
	if (list == 0) {
		list_for_each_entry (c, l, list)
			if (c->size >= size) {
				b = c;
				break;
			}
	} else if (!list_empty(l)) {
		b = list_first_entry(l, struct vb_buf, list);
	}
	if (!b) {
		spin_unlock_irqrestore(&vb_lock, flags);
		return -1;
	}
	if (list == 0) {
#ifdef DVR_VB_XM8521DV200
		b->ref++;
#endif
		p = pool_of(b->size);
		if (p >= 0) {
			counts[p].cur--;
			if (counts[p].cur < counts[p].min)
				counts[p].min = counts[p].cur;
		}
	}
	list_del(&b->list);
	*out = b;
	spin_unlock_irqrestore(&vb_lock, flags);
	return 0;
}
EXPORT_SYMBOL(vb_get_buf);

int vb_put_buf(u32 list, struct vb_buf *b)
{
	unsigned long flags;
	int p;

	if (list >= N_LISTS) {
		pr_err("VB: list_type %d not support \n", list);
		return -1;
	}
	spin_lock_irqsave(&vb_lock, flags);
#ifdef DVR_VB_XM8521DV200
	if (list == 0) {
		/* a buffer nobody holds: put back twice */
		if (!b->ref) {
			spin_unlock_irqrestore(&vb_lock, flags);
			pr_err("VB: buffer %#x is not held\n", b->phys);
			return -1;
		}
		if (--b->ref) {
			spin_unlock_irqrestore(&vb_lock, flags);
			return 0;
		}
	}
#endif
	if (listed(b)) {
		/* theirs would link it twice */
		spin_unlock_irqrestore(&vb_lock, flags);
		pr_err("VB: buffer %#x is on a list already\n", b->phys);
		return -1;
	}
	if (list == 0) {
		list_add_tail(&b->list, free_slot(b->size));
		p = pool_of(b->size);
		if (p >= 0)
			counts[p].cur++;
	} else {
		list_add_tail(&b->list, &lists[list]);
	}
	spin_unlock_irqrestore(&vb_lock, flags);
	wake_up_interruptible(&waits[list]);
	return 0;
}
EXPORT_SYMBOL(vb_put_buf);

#ifdef DVR_VB_XM8521DV200
int vb_add_buf_reference(struct vb_buf *b)
{
	unsigned long flags;

	spin_lock_irqsave(&vb_lock, flags);
	b->ref++;
	spin_unlock_irqrestore(&vb_lock, flags);
	return 0;
}
EXPORT_SYMBOL(vb_add_buf_reference);
#endif

int vb_flush_dcache(u32 phys, void *virt, u32 size)
{
	__cpuc_flush_dcache_area(virt, size);
	return 0;
}
EXPORT_SYMBOL(vb_flush_dcache);

/* write the marker, or the XM8521DV200's fill, through a mapping */
static void fill_io(u32 phys, const void *src, int byte, u32 len)
{
	void __iomem *p = ioremap(phys, len);

	if (!p)
		return;
	if (src)
		memcpy_toio(p, src, len);
	else
		memset_io(p, byte, len);
	iounmap(p);
}

/* MMZ's reset count now, if it keeps one */
static bool mmz_gen(u32 *gen)
{
	u32 (*get)(void) = symbol_get(mmz_resets);

	if (!get)
		return false;
	*gen = get();
	symbol_put(mmz_resets);
	return true;
}

/* The blocks of the pools made before back to MMZ. MMZ checks under its
 * lock that each is still the block allocated (no reset since, the name at
 * that address), since after a reset the address may be another's. */
static void free_blocks(void)
{
	int (*free_named)(const char *name, u32 phys, u32 gen);
	u32 i;

	free_named = symbol_get(mmz_free_named);
	for (i = 0; free_named && i < nblocks; i++)
		if (blocks[i].known)
			free_named(blocks[i].name, blocks[i].phys,
				   blocks[i].gen);
	if (free_named)
		symbol_put(mmz_free_named);
	nblocks = 0;
}

/* The pools as configured, the blocks of the ones before freed */
static int vb_create(void)
{
	struct vb_buf *b, *n;
	unsigned long flags;
	LIST_HEAD(gone);
	bool idle = true;
	u32 i, j;
	int k;

	mutex_lock(&create_lock);
	spin_lock_irqsave(&vb_lock, flags);
	/* not while a client holds one: it would be freed under it */
	list_for_each_entry (b, &all_bufs, all)
		if (!listed(b)) {
			spin_unlock_irqrestore(&vb_lock, flags);
			mutex_unlock(&create_lock);
			pr_err("VB: a buffer is in use, the pools stay\n");
			return -EBUSY;
		}
	/* one queued for VPSS, VENC or var may still be read or written by
	 * the hardware: its block stays, as before */
	for (k = 1; k < N_LISTS; k++)
		if (!list_empty(&lists[k]))
			idle = false;
	list_splice_init(&all_bufs, &gone);
	for (k = 0; k < N_LISTS; k++)
		INIT_LIST_HEAD(&lists[k]);
	spin_unlock_irqrestore(&vb_lock, flags);
	list_for_each_entry_safe (b, n, &gone, all)
		kfree(b);
	if (idle)
		free_blocks();
	else
		nblocks = 0;

	for (i = 0; i < npools(); i++) {
		u32 size = cfg.pool[i].size, count = cfg.pool[i].count;
		u32 span = ALIGN(size + 0x10, 32), phys = 0;
		struct list_head *at;
		char name[32];

		/* sizes the vendor's would wrap */
		if (size > 0x7fffffff || (count && span > U32_MAX / count)) {
			pr_err("VB: mmz malloc memory failed\n");
			goto fail;
		}
		snprintf(name, sizeof(name), "vb[%x][%d]", size, count);
		/* read before: a reset in between makes it older, and the
		 * block is kept rather than freed */
		blocks[nblocks].known = mmz_gen(&blocks[nblocks].gen);
		if (mmz_alloc(name, count * span, &phys)) {
			pr_err("VB: mmz malloc memory failed\n");
			goto fail;
		}
		strlcpy(blocks[nblocks].name, name, sizeof(blocks[0].name));
		blocks[nblocks].phys = phys;
		nblocks++;
		spin_lock_irqsave(&vb_lock, flags);
		at = free_slot(size);
		spin_unlock_irqrestore(&vb_lock, flags);
		for (j = 0; j < count; j++, phys += span) {
			b = kzalloc(sizeof(*b), GFP_KERNEL);
			if (!b) {
				pr_err("VB: kmalloc failed\n");
				goto fail;
			}
			b->phys = phys;
			b->size = size;
#ifdef DVR_VB_XM8521DV200
			if (size)
				fill_io(phys, NULL, 0xaa, size);
#endif
			fill_io(phys + span - sizeof(marker), marker, 0,
				sizeof(marker));
			spin_lock_irqsave(&vb_lock, flags);
			list_add_tail(&b->list, at);
			list_add_tail(&b->all, &all_bufs);
			spin_unlock_irqrestore(&vb_lock, flags);
		}
		counts[i].cur = counts[i].min = count;
	}
	mutex_unlock(&create_lock);
	return 0;
fail:
	mutex_unlock(&create_lock);
	return -1;
}

/* a descriptor address from user space, if it is one of ours */
static struct vb_buf *known(u32 addr)
{
	struct vb_buf *b;

	list_for_each_entry (b, &all_bufs, all)
		if ((u32)(uintptr_t)b == addr)
			return b;
	return NULL;
}

/* the same for other modules (vdec) handed an address by user space */
void *vb_find_buf(u32 addr)
{
	unsigned long flags;
	struct vb_buf *b;

	spin_lock_irqsave(&vb_lock, flags);
	b = known(addr);
	spin_unlock_irqrestore(&vb_lock, flags);
	return b;
}
EXPORT_SYMBOL(vb_find_buf);

static long vb_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	struct vb_buf *b;
	struct vb_rec r;
	unsigned long flags;
	int ret;

	switch (cmd) {
	case VB_IOC_POOLS:
		if (copy_from_user(&cfg, uarg, sizeof(cfg))) {
			pr_err("vb_ioctl: copy_from_user error.\n");
			return -1;
		}
		return 0;
	case VB_IOC_CREATE:
		return vb_create();
	case VB_IOC_GET:
		if (copy_from_user(&r, uarg, sizeof(r))) {
			pr_err("vb_ioctl: copy_from_user error.\n");
			return -1;
		}
		ret = vb_get_buf(r.list, r.size, &b, r.ms);
		r.buf = (u32)(uintptr_t)b;
		if (!ret) {
			spin_lock_irqsave(&vb_lock, flags);
			memcpy(&r.desc, b, sizeof(r.desc));
			spin_unlock_irqrestore(&vb_lock, flags);
		}
		if (copy_to_user(uarg, &r, sizeof(r))) {
			pr_err("vb_ioctl: copy_to_user error.\n");
			/* the buffer back, not lost */
			if (!ret)
				vb_put_buf(r.list, b);
			return -1;
		}
		return ret;
	case VB_IOC_PUT:
		if (copy_from_user(&r, uarg, sizeof(r))) {
			pr_err("vb_ioctl: copy_from_user error.\n");
			return -1;
		}
		spin_lock_irqsave(&vb_lock, flags);
		b = known(r.buf);
		if (b) {
			b->stride = r.desc.stride;
			b->width = r.desc.width;
			b->height = r.desc.height;
#ifdef DVR_VB_XM8521DV200
			b->w9 = r.desc.w9;
#endif
			b->pts = r.desc.pts;
			b->bind_id = r.desc.bind_id;
			b->bind_dev = r.desc.bind_dev;
			b->bind_chn = r.desc.bind_chn;
		}
		spin_unlock_irqrestore(&vb_lock, flags);
		if (!b) {
			pr_err("VB: %#x is no buffer\n", r.buf);
			return -EINVAL;
		}
		return vb_put_buf(r.list, b);
	default:
		pr_err("vb_ioctl: cmd error\n");
		return 0;
	}
}

#define RULE "-----"

static void show_list(struct seq_file *s, const char *name,
		      struct list_head *l)
{
	struct vb_buf *b;

	seq_printf(s, RULE "VB %s LIST STATUS-------------------------------------------------------\n",
		   name);
	seq_puts(s, "Node      PhysAddr  Size      Stride  Width  Height  BindId  BindDev  BindChn\n");
	list_for_each_entry (b, l, list)
		seq_printf(s, "%-8p  %-8x  %-8x  %-6d  %-5d  %-6d  %-6d  %-7d  %-7d\n",
			   b, b->phys, b->size, b->stride, b->width,
			   b->height, b->bind_id, b->bind_dev, b->bind_chn);
}

static int vb_show(struct seq_file *s, void *v)
{
	static const char *const names[N_LISTS] = { "FREE", "VPSS", "VENC",
						    "VAR" };
	struct vb_buf *b;
	unsigned long flags;
	u32 i;

	seq_puts(s, "[VB] openxiongmai xm_dvr_vb\n\n");
	seq_puts(s, RULE "VB PUB CONFIG-------------------------------------------------------------\n");
	seq_printf(s, "Max Count of Pools:        %d\n", MAX_POOLS);
	seq_puts(s, RULE "COMMON POOL CONFIG--------------------------------------------------------\n");
	seq_puts(s, "PoolId  Count  Size      CurCnt  MinCnt\n");
	/* the marker check maps each buffer's last 16 bytes, which cannot be
	 * done under the spinlock: creating pools again is held off instead */
	mutex_lock(&create_lock);
	for (i = 0; i < npools(); i++)
		seq_printf(s, "%-6d  %-5d  %-8x  %-6d  %-6d\n", i,
			   cfg.pool[i].count, cfg.pool[i].size, counts[i].cur,
			   counts[i].min);
	seq_puts(s, RULE "VB ALL LIST STATUS--------------------------------------------------------\n");
#ifdef DVR_VB_XM8521DV200
	seq_puts(s, "Node      PhysAddr  Size      Stride  Width  Height  BindId  BindDev  BindChn  Reference  OverFlow\n");
#else
	seq_puts(s, "Node      PhysAddr  Size      Stride  Width  Height  BindId  BindDev  BindChn  OverFlow\n");
#endif
	list_for_each_entry (b, &all_bufs, all) {
		u32 end = b->phys + ALIGN(b->size + 0x10, 32) - sizeof(marker);
		void __iomem *p = ioremap(end, sizeof(marker));
		char got[sizeof(marker)];
		int over = 1;

		if (p) {
			memcpy_fromio(got, p, sizeof(got));
			iounmap(p);
			over = memcmp(got, marker, sizeof(got)) != 0;
		}
#ifdef DVR_VB_XM8521DV200
		seq_printf(s, "%-8p  %-8x  %-8x  %-6d  %-5d  %-6d  %-6d  %-7d  %-7d  %-9d  %-8d\n",
			   b, b->phys, b->size, b->stride, b->width,
			   b->height, b->bind_id, b->bind_dev, b->bind_chn,
			   b->ref, over);
#else
		seq_printf(s, "%-8p  %-8x  %-8x  %-6d  %-5d  %-6d  %-6d  %-7d  %-7d  %-8d\n",
			   b, b->phys, b->size, b->stride, b->width,
			   b->height, b->bind_id, b->bind_dev, b->bind_chn,
			   over);
#endif
	}
	spin_lock_irqsave(&vb_lock, flags);
	for (i = 0; i < N_LISTS; i++)
		show_list(s, names[i], &lists[i]);
	spin_unlock_irqrestore(&vb_lock, flags);
	mutex_unlock(&create_lock);
	return 0;
}

static int vb_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, vb_show, NULL);
}

static const struct file_operations vb_proc_fops = {
	.owner = THIS_MODULE,
	.open = vb_proc_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations vb_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = vb_ioctl,
};

static struct miscdevice vb_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vb",
	.fops = &vb_fops,
};

static int __init xm_dvr_vb_init(void)
{
	int i, ret;

	BUILD_BUG_ON(sizeof(struct vb_buf) != DESC_LEN);
	BUILD_BUG_ON(offsetof(struct vb_buf, phys) != 16);
	BUILD_BUG_ON(offsetof(struct vb_buf, bind_id) != DESC_LEN - 16);
	BUILD_BUG_ON(sizeof(struct vb_rec) != DESC_LEN + 16);
	for (i = 0; i < N_LISTS; i++) {
		INIT_LIST_HEAD(&lists[i]);
		init_waitqueue_head(&waits[i]);
	}
	if (!proc_create("umap/vb", 0444, NULL, &vb_proc_fops))
		pr_err("vb: create vb proc fail!\n");
	ret = misc_register(&vb_misc);
	if (ret) {
		pr_err("VB: register device failed!\n");
		remove_proc_entry("umap/vb", NULL);
		return ret;
	}
	pr_info("vb: openxiongmai xm_dvr_vb init ok, %d-byte buffers\n",
		DESC_LEN);
	return 0;
}

static void __exit xm_dvr_vb_exit(void)
{
	struct vb_buf *b, *n;

	misc_deregister(&vb_misc);
	remove_proc_entry("umap/vb", NULL);
	list_for_each_entry_safe (b, n, &all_bufs, all)
		kfree(b);
	/* the modules that queue buffers depend on this one, so are gone */
	free_blocks();
}

module_init(xm_dvr_vb_init);
module_exit(xm_dvr_vb_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8520D/XM8521DV200 video buffer pools, compatible with vb.ko");
