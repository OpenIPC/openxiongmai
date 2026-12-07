// SPDX-License-Identifier: GPL-2.0
/*
 * The XM8536D NVR's video input (/dev/xm_vi): a drop-in for its xm_vi.ko
 * (built as open_vi.ko with VI_CHIP=xm8536d). The chip has no video input,
 * and its module is a stub that keeps the XM8520D's interface:
 *
 *   0x5600      resets the channel table, 0
 *   0x40045603, 0x40045604, 0x4004560c, 0x4004560d
 *               take a word, -1
 *   0x40505601, 0x40505602, 0x40505605, 0x40505606, 0x40505608,
 *   0x4050560a, 0x4050560b
 *               take an 80-byte record, -1
 *   0x40505607  takes the record and hands it back unchanged, -1
 *   others      "cmd error", 0
 *
 * /proc/umap/vi says the chip does not support video input. The exports the
 * other media modules call fail: vi_set_chn_win(), vi_set_chn_line() and
 * vi_release_frame() return -1.
 */

#include <linux/fs.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#define VI_BASE 0x30000000
#define VI_SIZE 0x200000

void __iomem *reg_vi_base_va;
EXPORT_SYMBOL(reg_vi_base_va);
static atomic_t vi_dev_open;
static struct proc_dir_entry *vi_proc;

/* the XM8520D's signatures: the regions' covers and lines, a frame back */
int vi_set_chn_win(u32 dev, u32 chn, u32 n, void *w)
{
	return -1;
}
EXPORT_SYMBOL(vi_set_chn_win);

int vi_set_chn_line(u32 dev, u32 chn, u32 n, void *l)
{
	return -1;
}
EXPORT_SYMBOL(vi_set_chn_line);

int vi_release_frame(void *frame)
{
	return -1;
}
EXPORT_SYMBOL(vi_release_frame);

static int vi_open(struct inode *inode, struct file *file)
{
	atomic_inc(&vi_dev_open);
	return 0;
}

static int vi_release(struct inode *inode, struct file *file)
{
	atomic_dec(&vi_dev_open);
	return 0;
}

static long vi_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	u8 rec[0x50];
	u32 w;

	switch (cmd) {
	case 0x5600:
		return 0;
	case 0x40045603:
	case 0x40045604:
	case 0x4004560c:
	case 0x4004560d:
		if (copy_from_user(&w, u, sizeof(w)))
			pr_err("vi_ioctl: copy_from_user error.\n");
		return -1;
	case 0x40505601:
	case 0x40505602:
	case 0x40505605:
	case 0x40505606:
	case 0x40505608:
	case 0x4050560a:
	case 0x4050560b:
		if (copy_from_user(rec, u, sizeof(rec)))
			pr_err("vi_ioctl: copy_from_user error.\n");
		return -1;
	case 0x40505607:
		if (copy_from_user(rec, u, sizeof(rec)))
			pr_err("vi_ioctl: copy_from_user error.\n");
		else if (copy_to_user(u, rec, sizeof(rec)))
			pr_err("vi_ioctl: copy_to_user error.\n");
		return -1;
	}
	pr_err("vi_ioctl: cmd error\n");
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
	.name = "xm_vi",
	.fops = &vi_fops,
};

static int vi_show(struct seq_file *s, void *v)
{
	seq_printf(s, "[VI] BUILD TIME:[%s %s]\n\n", __DATE__, __TIME__);
	seq_puts(s, "This chip does not support video input\n");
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

static int __init xm8536d_vi_init(void)
{
	int ret;

	reg_vi_base_va = ioremap(VI_BASE, VI_SIZE);
	if (!reg_vi_base_va) {
		pr_err("VI: ioremap video in base failed!\n");
		return -ENOMEM;
	}
	/* the entry only if it is ours to remove later */
	vi_proc = proc_create("umap/vi", 0644, NULL, &vi_proc_fops);
	ret = misc_register(&vi_misc);
	if (ret) {
		pr_err("VI: register vi device failed!\n");
		if (vi_proc)
			proc_remove(vi_proc);
		iounmap(reg_vi_base_va);
		return ret;
	}
	return 0;
}

static void __exit xm8536d_vi_exit(void)
{
	misc_deregister(&vi_misc);
	if (vi_proc)
		proc_remove(vi_proc);
	iounmap(reg_vi_base_va);
}

module_init(xm8536d_vi_init);
module_exit(xm8536d_vi_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("XM8536D NVR video input stub, compatible with xm_vi.ko");
