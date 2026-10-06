// SPDX-License-Identifier: GPL-2.0-only
/*
 * Baseband guard: keep root shells away from unrecoverable partitions
 *
 * Based on https://github.com/vc-teahouse/Baseband-guard
 */

#define pr_fmt(fmt) "baseband_guard: " fmt

#include <linux/blkdev.h>
#include <linux/blkpg.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/io_uring/cmd.h>
#include <linux/lsm_hooks.h>
#include <linux/mman.h>
#include <linux/security.h>
#include <linux/string.h>

#include "blk.h"

static const char * const root_contexts[] = {
	"u:r:ksu:s0", "u:r:magisk:s0", "u:r:su:s0",
};

static const char * const writable_partitions[] = {
#ifndef CONFIG_BBG_BLOCK_BOOT
	"boot", "init_boot", "vendor_boot", "vendor_kernel_boot",
#endif
#ifndef CONFIG_BBG_BLOCK_RECOVERY
	"recovery",
#endif
	"cache", "dtbo", "metadata", "misc", "userdata",
	"vbmeta", "vbmeta_system", "vbmeta_vendor",
};

static bool current_is_root_domain(void)
{
	struct lsm_context cx;
	struct lsm_prop prop;
	bool ret;

	security_current_getlsmprop_subj(&prop);
	if (security_lsmprop_to_secctx(&prop, &cx, LSM_ID_SELINUX) < 0)
		return false;

	ret = match_string(root_contexts, ARRAY_SIZE(root_contexts), cx.context) >= 0;
	security_release_secctx(&cx);
	return ret;
}

/* Names match bare or with the suffix of the active slot. */
static bool partition_is_writable(const char *name)
{
	const char *slot = strstr(saved_command_line, "androidboot.slot_suffix=_");
	size_t len = strnlen(name, PARTITION_META_INFO_VOLNAMELTH);
	int i;

	if (slot)
		slot += strlen("androidboot.slot_suffix=_");
	if (len > 2 && name[len - 2] == '_' &&
	    (slot ? name[len - 1] == *slot : name[len - 1] == 'a' || name[len - 1] == 'b'))
		len -= 2;

	for (i = 0; i < ARRAY_SIZE(writable_partitions); i++)
		if (strlen(writable_partitions[i]) == len &&
		    !memcmp(writable_partitions[i], name, len))
			return true;

	return false;
}

static bool device_is_writable(dev_t dev)
{
	struct block_device *bdev = blkdev_get_no_open(dev, false);
	bool ret;

	if (!bdev)
		return false;

	ret = strstarts(bdev->bd_disk->disk_name, "zram") ||
	      (bdev->bd_meta_info && partition_is_writable(bdev->bd_meta_info->volname));
	blkdev_put_no_open(bdev);
	return ret;
}

static int bbg_check(struct inode *inode, const char *op)
{
	if (likely(!S_ISBLK(inode->i_mode)) || !current_is_root_domain() ||
	    device_is_writable(inode->i_rdev))
		return 0;

	pr_warn_ratelimited("denied %s on %u:%u to %s[%d]\n", op, MAJOR(inode->i_rdev),
			    MINOR(inode->i_rdev), current->comm, current->pid);
	return -EPERM;
}

static int bbg_file_permission(struct file *file, int mask)
{
	return mask & MAY_WRITE ? bbg_check(file_inode(file), "write") : 0;
}

/* Writes through a shared mapping reach the device without file_permission. */
static int bbg_mmap_file(struct file *file, unsigned long reqprot,
			 unsigned long prot, unsigned long flags)
{
	if (!file || !(file->f_mode & FMODE_WRITE) || (flags & MAP_TYPE) == MAP_PRIVATE)
		return 0;

	return bbg_check(file_inode(file), "shared mapping");
}

static int bbg_file_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case BLKDISCARD:
	case BLKPG:
	case BLKROSET:
	case BLKRRPART:
	case BLKSECDISCARD:
	case BLKZEROOUT:
		return bbg_check(file_inode(file), "ioctl");
	default:
		return 0;
	}
}

/* The only command block devices take is a discard. */
static int bbg_uring_cmd(struct io_uring_cmd *ioucmd)
{
	return bbg_check(file_inode(ioucmd->file), "io_uring command");
}

static int bbg_inode_setattr(struct mnt_idmap *idmap, struct dentry *dentry,
			     struct iattr *attr)
{
	return bbg_check(d_inode(dentry), "setattr");
}

static struct security_hook_list bbg_hooks[] __ro_after_init = {
	LSM_HOOK_INIT(file_permission, bbg_file_permission),
	LSM_HOOK_INIT(mmap_file, bbg_mmap_file),
	LSM_HOOK_INIT(file_ioctl, bbg_file_ioctl),
	LSM_HOOK_INIT(file_ioctl_compat, bbg_file_ioctl),
	LSM_HOOK_INIT(uring_cmd, bbg_uring_cmd),
	LSM_HOOK_INIT(inode_setattr, bbg_inode_setattr),
};

static const struct lsm_id bbg_lsmid = {
	.name = "baseband_guard",
	.id = 995,
};

static int __init bbg_init(void)
{
	security_add_hooks(bbg_hooks, ARRAY_SIZE(bbg_hooks), &bbg_lsmid);
	return 0;
}

/* Last, so that a configuration with an older CONFIG_LSM enables it as well. */
DEFINE_LSM(baseband_guard) = {
	.id = &bbg_lsmid,
	.order = LSM_ORDER_LAST,
	.init = bbg_init,
};
