/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * What this driver uses from Linux 5.4 and 4.19 does not have.
 *
 * Also different, and handled where it is used: 4.19 has no reservation object
 * in struct drm_gem_object (see to_lima_resv()), no storing xarray (contexts
 * are in an IDR) and another way to recover the scheduler (lima_sched.c).
 */
#ifndef __LIMA_COMPAT_H__
#define __LIMA_COMPAT_H__

#include <linux/types.h>

struct dma_fence;
struct reservation_object;

/* the fences a task waits for, one for each context */
struct lima_deps {
	struct dma_fence **fences;
	unsigned int num, max, next;
};

int lima_deps_add(struct lima_deps *deps, struct dma_fence *fence);
int lima_deps_add_implicit(struct lima_deps *deps,
			   struct reservation_object *resv, bool write);
struct dma_fence *lima_deps_next(struct lima_deps *deps);
void lima_deps_fini(struct lima_deps *deps);

unsigned long lima_timeout_abs_to_jiffies(s64 timeout_ns);

#endif
