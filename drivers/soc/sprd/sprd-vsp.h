/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Interface of /dev/sprd_vsp, the same as in Spreadtrum's kernels */
#ifndef __SPRD_VSP_H
#define __SPRD_VSP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define SPRD_VSP_MAP_SIZE	0xa000

/* clock: 0 is the fastest (256 MHz), 3 the slowest (76.8 MHz) */
#define VSP_CONFIG_FREQ		_IOW('m', 1, unsigned int)
#define VSP_GET_FREQ		_IOR('m', 2, unsigned int)
/* everything below needs VSP_ACQUIRE first */
#define VSP_ENABLE		_IO('m', 3)
#define VSP_DISABLE		_IO('m', 4)
#define VSP_ACQUIRE		_IO('m', 5)
#define VSP_RELEASE		_IO('m', 6)
/* waits for the interrupt; writes the status to the int at arg */
#define VSP_COMPLETE		_IO('m', 7)
#define VSP_RESET		_IO('m', 8)
/* these two write an int to arg and do not need the lock */
#define VSP_HW_INFO		_IO('m', 9)
#define VSP_CAPABILITY		_IO('m', 10)

/*
 * New here: the address of a dma-buf as the codec sees it.  The buffer must be
 * contiguous.  It stays pinned until the file is closed.
 */
struct sprd_vsp_buffer {
	__s32 fd;
	__u32 address;
	__u32 size;
};
#define VSP_MAP_BUFFER		_IOWR('m', 0x40, struct sprd_vsp_buffer)

#endif
