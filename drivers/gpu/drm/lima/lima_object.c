// SPDX-License-Identifier: GPL-2.0 OR MIT
/* Copyright 2018-2019 Qiang Yu <yuq825@gmail.com> */

#include <drm/drm_prime.h>
#include <linux/pagemap.h>
#include <linux/shmem_fs.h>
#include <linux/dma-mapping.h>

#include <drm/lima_drm.h>

#include "lima_drv.h"
#include "lima_object.h"
#include "lima_vm.h"

/*
 * Gives a heap buffer its first memory, then twice as much every time.  With
 * vm, the GPU sees the new part at once.
 */
int lima_heap_alloc(struct lima_bo *bo, struct lima_vm *vm)
{
	struct address_space *mapping = bo->gem.filp->f_mapping;
	struct device *dev = bo->gem.dev->dev;
	size_t old_size = bo->heap_size, new_size;
	int i, err, first = old_size >> PAGE_SHIFT;

	if (old_size >= bo->gem.size)
		return -ENOSPC;
	new_size = old_size ? old_size * 2 :
		   (size_t)max(lima_heap_init_nr_pages, 1u) << PAGE_SHIFT;
	new_size = min(new_size, bo->gem.size);

	for (i = first; i < new_size >> PAGE_SHIFT; i++) {
		struct page *page = shmem_read_mapping_page(mapping, i);

		if (IS_ERR(page)) {
			err = PTR_ERR(page);
			goto err_out;
		}
		bo->pages_dma_addr[i] = dma_map_page(dev, page, 0, PAGE_SIZE,
						     DMA_BIDIRECTIONAL);
		if (dma_mapping_error(dev, bo->pages_dma_addr[i])) {
			bo->pages_dma_addr[i] = 0;
			put_page(page);
			err = -EFAULT;
			goto err_out;
		}
		bo->pages[i] = page;
	}

	if (vm) {
		err = lima_vm_map_bo(vm, bo, old_size, new_size);
		if (err)
			goto err_out;
	}
	bo->heap_size = new_size;
	return 0;

err_out:
	while (--i >= first) {
		dma_unmap_page(dev, bo->pages_dma_addr[i], PAGE_SIZE,
			       DMA_BIDIRECTIONAL);
		bo->pages_dma_addr[i] = 0;
		put_page(bo->pages[i]);
		bo->pages[i] = NULL;
	}
	return err;
}

void lima_bo_destroy(struct lima_bo *bo)
{
	if (bo->sgt) {
		kvfree(bo->pages);
		drm_prime_gem_destroy(&bo->gem, bo->sgt);
	} else {
		if (bo->pages_dma_addr) {
			int i, npages = bo->gem.size >> PAGE_SHIFT;

			for (i = 0; i < npages; i++) {
				if (bo->pages_dma_addr[i])
					dma_unmap_page(bo->gem.dev->dev,
						       bo->pages_dma_addr[i],
						       PAGE_SIZE, DMA_BIDIRECTIONAL);
			}
		}

		if (bo->heap_size) {
			release_pages(bo->pages, bo->heap_size >> PAGE_SHIFT);
			kvfree(bo->pages);
		} else if (bo->pages) {
			drm_gem_put_pages(&bo->gem, bo->pages, true, true);
		}
	}

	kvfree(bo->pages_dma_addr);
	reservation_object_fini(&bo->own_resv);
	drm_gem_object_release(&bo->gem);
	kfree(bo);
}

static struct lima_bo *lima_bo_create_struct(struct lima_device *dev, u32 size, u32 flags)
{
	struct lima_bo *bo;
	int err;

	size = PAGE_ALIGN(size);

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	mutex_init(&bo->lock);
	INIT_LIST_HEAD(&bo->va);
	reservation_object_init(&bo->own_resv);
	bo->resv = &bo->own_resv;

	err = drm_gem_object_init(dev->ddev, &bo->gem, size);
	if (err) {
		reservation_object_fini(&bo->own_resv);
		kfree(bo);
		return ERR_PTR(err);
	}

	return bo;
}

struct lima_bo *lima_bo_create(struct lima_device *dev, u32 size,
			       u32 flags, struct sg_table *sgt)
{
	int i, err;
	size_t npages;
	struct lima_bo *bo, *ret;

	bo = lima_bo_create_struct(dev, size, flags);
	if (IS_ERR(bo))
		return bo;

	npages = bo->gem.size >> PAGE_SHIFT;

	bo->pages_dma_addr = kvcalloc(npages, sizeof(dma_addr_t), GFP_KERNEL);
	if (!bo->pages_dma_addr) {
		ret = ERR_PTR(-ENOMEM);
		goto err_out;
	}

	if (sgt) {
		bo->sgt = sgt;

		bo->pages = kvcalloc(npages, sizeof(*bo->pages), GFP_KERNEL);
		if (!bo->pages) {
			ret = ERR_PTR(-ENOMEM);
			goto err_out;
		}

		err = drm_prime_sg_to_page_addr_arrays(
			sgt, bo->pages, bo->pages_dma_addr, npages);
		if (err) {
			ret = ERR_PTR(err);
			goto err_out;
		}
	} else {
		/*
		 * GFP_DMA32 alone does not let the kernel free anything first,
		 * which fails as soon as the page cache has filled the memory.
		 */
		mapping_set_gfp_mask(bo->gem.filp->f_mapping,
				     GFP_USER | __GFP_DMA32);
		if (flags & LIMA_BO_FLAG_HEAP) {
			bo->pages = kvcalloc(npages, sizeof(*bo->pages),
					     GFP_KERNEL);
			err = bo->pages ? lima_heap_alloc(bo, NULL) : -ENOMEM;
			if (err) {
				kvfree(bo->pages);
				bo->pages = NULL;
				ret = ERR_PTR(err);
				goto err_out;
			}
			return bo;
		}
		bo->pages = drm_gem_get_pages(&bo->gem);
		if (IS_ERR(bo->pages)) {
			ret = ERR_CAST(bo->pages);
			bo->pages = NULL;
			goto err_out;
		}

		for (i = 0; i < npages; i++) {
			dma_addr_t addr = dma_map_page(dev->dev, bo->pages[i], 0,
						       PAGE_SIZE, DMA_BIDIRECTIONAL);
			if (dma_mapping_error(dev->dev, addr)) {
				ret = ERR_PTR(-EFAULT);
				goto err_out;
			}
			bo->pages_dma_addr[i] = addr;
		}

	}

	return bo;

err_out:
	lima_bo_destroy(bo);
	return ret;
}
