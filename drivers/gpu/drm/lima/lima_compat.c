// SPDX-License-Identifier: GPL-2.0 OR MIT
/* See lima_compat.h.  The rules for the fences are those of drm_gem.c, 5.4. */
#include <linux/dma-fence.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/reservation.h>
#include <linux/sched.h>
#include <linux/slab.h>

#include "lima_compat.h"

/* takes over the caller's reference unless it fails */
int lima_deps_add(struct lima_deps *deps, struct dma_fence *fence)
{
	struct dma_fence **fences;
	unsigned int i, max;

	if (!fence)
		return 0;

	/* only the latest of each context matters */
	for (i = 0; i < deps->num; i++) {
		if (deps->fences[i]->context != fence->context)
			continue;
		if (dma_fence_is_later(fence, deps->fences[i])) {
			dma_fence_put(deps->fences[i]);
			deps->fences[i] = fence;
		} else {
			dma_fence_put(fence);
		}
		return 0;
	}

	if (deps->num == deps->max) {
		max = deps->max ? 2 * deps->max : 4;
		fences = krealloc(deps->fences, max * sizeof(*fences),
				  GFP_KERNEL);
		if (!fences)
			return -ENOMEM;
		deps->fences = fences;
		deps->max = max;
	}
	deps->fences[deps->num++] = fence;
	return 0;
}

/* a writer waits for everybody, a reader for the last writer */
int lima_deps_add_implicit(struct lima_deps *deps,
			   struct reservation_object *resv, bool write)
{
	struct dma_fence **fences;
	unsigned int i, count;
	int ret;

	if (!write) {
		struct dma_fence *fence = reservation_object_get_excl_rcu(resv);

		ret = lima_deps_add(deps, fence);
		if (ret)
			dma_fence_put(fence);
		return ret;
	}

	ret = reservation_object_get_fences_rcu(resv, NULL, &count, &fences);
	if (ret || !count)
		return ret;

	for (i = 0; i < count; i++) {
		ret = lima_deps_add(deps, fences[i]);
		if (ret)
			break;
	}
	for (; i < count; i++)
		dma_fence_put(fences[i]);
	kfree(fences);
	return ret;
}

struct dma_fence *lima_deps_next(struct lima_deps *deps)
{
	struct dma_fence *fence;

	if (deps->next == deps->num)
		return NULL;
	fence = deps->fences[deps->next];
	deps->fences[deps->next++] = NULL;
	return fence;
}

void lima_deps_fini(struct lima_deps *deps)
{
	unsigned int i;

	for (i = deps->next; i < deps->num; i++)
		dma_fence_put(deps->fences[i]);
	kfree(deps->fences);
	memset(deps, 0, sizeof(*deps));
}

/* drm_timeout_abs_to_jiffies(), which 4.19 does not export */
unsigned long lima_timeout_abs_to_jiffies(s64 timeout_ns)
{
	s64 left;
	u64 j;

	if (!timeout_ns)
		return 0;
	left = ktime_to_ns(ktime_sub(ns_to_ktime(timeout_ns), ktime_get()));
	if (left <= 0)
		return 0;
	j = nsecs_to_jiffies64(left);
	if (j >= MAX_SCHEDULE_TIMEOUT - 1)
		return MAX_SCHEDULE_TIMEOUT - 1;
	return j + 1;
}
