// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal ashmem ioctl compatibility for memfds, for Android userspace,
 * which uses memfds instead of ashmem only if they answer these ioctls.
 *
 * The protection mask maps to the write seals: removing PROT_WRITE adds
 * F_SEAL_FUTURE_WRITE, as Android's libcutils does on memfds.
 */

#include <linux/dcache.h>
#include <linux/fs.h>
#include <linux/mman.h>
#include <linux/memfd.h>
#include <linux/shmem_fs.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define ASHMEM_NAME_LEN		256
#define __ASHMEMIOC		0x77
#define ASHMEM_SET_NAME		_IOW(__ASHMEMIOC, 1, char[ASHMEM_NAME_LEN])
#define ASHMEM_GET_NAME		_IOR(__ASHMEMIOC, 2, char[ASHMEM_NAME_LEN])
#define ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, size_t)
#define ASHMEM_GET_SIZE		_IO(__ASHMEMIOC, 4)
#define ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, unsigned long)
#define ASHMEM_GET_PROT_MASK	_IO(__ASHMEMIOC, 6)
#define ASHMEM_PIN		_IOW(__ASHMEMIOC, 7, u64)
#define ASHMEM_UNPIN		_IOW(__ASHMEMIOC, 8, u64)
#define ASHMEM_GET_PIN_STATUS	_IO(__ASHMEMIOC, 9)
#define ASHMEM_PURGE_ALL_CACHES	_IO(__ASHMEMIOC, 10)

#define ASHMEM_NOT_PURGED	0
#define ASHMEM_IS_PINNED	1

#define MEMFD_PREFIX		"memfd:"

long memfd_ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	char name[ASHMEM_NAME_LEN];
	const char *dname;
	int seals;

	switch (cmd) {
	case ASHMEM_GET_SIZE:
		return i_size_read(file_inode(file));

	case ASHMEM_GET_NAME:
		dname = file->f_path.dentry->d_name.name;
		if (str_has_prefix(dname, MEMFD_PREFIX))
			dname += strlen(MEMFD_PREFIX);
		strscpy(name, dname, sizeof(name));
		if (copy_to_user((void __user *)arg, name, strlen(name) + 1))
			return -EFAULT;
		return 0;

	case ASHMEM_GET_PROT_MASK:
		seals = memfd_get_seals(file);
		if (seals < 0)
			return seals;
		if (seals & (F_SEAL_WRITE | F_SEAL_FUTURE_WRITE))
			return PROT_READ | PROT_EXEC;
		return PROT_READ | PROT_WRITE | PROT_EXEC;

	case ASHMEM_SET_PROT_MASK:
		if (arg & PROT_WRITE)
			return 0;
		seals = memfd_get_seals(file);
		if (seals < 0)
			return seals;
		if (seals & (F_SEAL_WRITE | F_SEAL_FUTURE_WRITE))
			return 0;
		return memfd_add_seals(file, F_SEAL_FUTURE_WRITE);

	case ASHMEM_PIN:
	case ASHMEM_UNPIN:
		return ASHMEM_NOT_PURGED;

	case ASHMEM_GET_PIN_STATUS:
		return ASHMEM_IS_PINNED;

	case ASHMEM_PURGE_ALL_CACHES:
		return 0;

	/* Name and size come from memfd_create() and ftruncate() */
	case ASHMEM_SET_NAME:
	case ASHMEM_SET_SIZE:
		return -EINVAL;
	}

	return -ENOTTY;
}
