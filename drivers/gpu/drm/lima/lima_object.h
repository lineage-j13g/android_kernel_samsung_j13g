/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/* Copyright 2018-2019 Qiang Yu <yuq825@gmail.com> */

#ifndef __LIMA_OBJECT_H__
#define __LIMA_OBJECT_H__

#include <drm/drm_gem.h>
#include <linux/reservation.h>

#include "lima_device.h"

struct lima_bo {
	struct drm_gem_object gem;

	struct page **pages;
	dma_addr_t *pages_dma_addr;
	struct sg_table *sgt;
	void *vaddr;

	/* of a buffer that grows: what has memory so far; otherwise 0 */
	size_t heap_size;

	struct mutex lock;
	struct list_head va;

	/* own_resv, or the exporter's for an imported buffer */
	struct reservation_object *resv;
	struct reservation_object own_resv;
};

static inline struct lima_bo *
to_lima_bo(struct drm_gem_object *obj)
{
	return container_of(obj, struct lima_bo, gem);
}

static inline struct reservation_object *
to_lima_resv(struct drm_gem_object *obj)
{
	return to_lima_bo(obj)->resv;
}

static inline size_t lima_bo_used(struct lima_bo *bo)
{
	return bo->heap_size ? bo->heap_size : bo->gem.size;
}

int lima_heap_alloc(struct lima_bo *bo, struct lima_vm *vm);
struct lima_bo *lima_bo_create(struct lima_device *dev, u32 size,
			       u32 flags, struct sg_table *sgt);
void lima_bo_destroy(struct lima_bo *bo);
void *lima_bo_vmap(struct lima_bo *bo);
void lima_bo_vunmap(struct lima_bo *bo);

#endif
