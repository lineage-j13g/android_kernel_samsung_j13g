/*
 * Userspace view of the Android ION interface for Spreadtrum hardware/sprd.
 *
 * The 3.18 driver's uapi (drivers/staging/android/uapi/ion.h) names the
 * handle ion_user_handle_t and the heap field heap_id_mask.  hardware/sprd's
 * sc8830 code that is not built with SOC_SCX30G_V2 (libmemoryheapion,
 * gralloc, ...) is written against the 3.10 BSP names, as gtel3g's kernel
 * exports them: struct ion_handle *handle and heap_mask.
 *
 * Both layouts are identical on 32-bit ARM (a pointer and an int are 4
 * bytes), so this header only renames: the ioctl numbers and sizes below
 * are the driver's.  Kernel code keeps including <linux/ion.h>, which
 * resolves to include/linux/ion.h (the staging ION header) first.
 *
 * Copyright (C) 2011 Google, Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 */

#ifndef _UAPI_LINUX_ION_SPRD_COMPAT_H
#define _UAPI_LINUX_ION_SPRD_COMPAT_H

#include <linux/ioctl.h>
#include <linux/types.h>

struct ion_handle;

enum ion_heap_type {
	ION_HEAP_TYPE_SYSTEM,
	ION_HEAP_TYPE_SYSTEM_CONTIG,
	ION_HEAP_TYPE_CARVEOUT,
	ION_HEAP_TYPE_CHUNK,
	ION_HEAP_TYPE_DMA,
	ION_HEAP_TYPE_CUSTOM, /* must be last so device specific heaps always
				 are at the end of this enum */
	ION_NUM_HEAPS = 16,
};

#define ION_HEAP_SYSTEM_MASK		(1 << ION_HEAP_TYPE_SYSTEM)
#define ION_HEAP_SYSTEM_CONTIG_MASK	(1 << ION_HEAP_TYPE_SYSTEM_CONTIG)
#define ION_HEAP_CARVEOUT_MASK		(1 << ION_HEAP_TYPE_CARVEOUT)
#define ION_HEAP_TYPE_DMA_MASK		(1 << ION_HEAP_TYPE_DMA)

#define ION_NUM_HEAP_IDS		(sizeof(unsigned int) * 8)

#define ION_FLAG_CACHED 1		/* mappings of this buffer should be
					   cached, ion will do cache
					   maintenance when the buffer is
					   mapped for dma */
#define ION_FLAG_CACHED_NEEDS_SYNC 2	/* mappings of this buffer will created
					   at mmap time, if this is set
					   caches must be managed manually */

struct ion_allocation_data {
	size_t len;
	size_t align;
	unsigned int heap_mask;		/* the driver's heap_id_mask */
	unsigned int flags;
	struct ion_handle *handle;	/* the driver's ion_user_handle_t */
};

struct ion_fd_data {
	struct ion_handle *handle;
	int fd;
};

struct ion_handle_data {
	struct ion_handle *handle;
};

struct ion_custom_data {
	unsigned int cmd;
	unsigned long arg;
};

#define ION_IOC_MAGIC		'I'

#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, \
				      struct ion_allocation_data)
#define ION_IOC_FREE		_IOWR(ION_IOC_MAGIC, 1, struct ion_handle_data)
#define ION_IOC_MAP		_IOWR(ION_IOC_MAGIC, 2, struct ion_fd_data)
#define ION_IOC_SHARE		_IOWR(ION_IOC_MAGIC, 4, struct ion_fd_data)
#define ION_IOC_IMPORT		_IOWR(ION_IOC_MAGIC, 5, struct ion_fd_data)
#define ION_IOC_CUSTOM		_IOWR(ION_IOC_MAGIC, 6, struct ion_custom_data)
#define ION_IOC_SYNC		_IOWR(ION_IOC_MAGIC, 7, struct ion_fd_data)
#define ION_IOC_INVALIDATE	_IOWR(ION_IOC_MAGIC, 8, struct ion_fd_data)

#endif /* _UAPI_LINUX_ION_SPRD_COMPAT_H */
