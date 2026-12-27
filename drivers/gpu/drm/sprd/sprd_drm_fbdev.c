// SPDX-License-Identifier: GPL-2.0
/*
 * /dev/fb0 for programs that do not know DRM
 *
 * Why not the common helper: it only offers bytes in the order B, G, R, X.
 * Everything written for these phones expects R, G, B, X.
 */
#include <drm/drmP.h>
#include <drm/drm_client.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem_cma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_helper.h>
#include <linux/dma-mapping.h>

#include "sprd_drm.h"

static int sprd_fbdev_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	struct drm_fb_helper *helper = info->par;
	struct drm_gem_cma_object *cma =
			to_drm_gem_cma_obj(helper->fb->obj[0]);

	return dma_mmap_wc(helper->dev->dev, vma, cma->vaddr, cma->paddr,
			   info->fix.smem_len);
}

static struct fb_ops sprd_fbdev_ops = {
	.owner		= THIS_MODULE,
	DRM_FB_HELPER_DEFAULT_OPS,
	.fb_read	= drm_fb_helper_sys_read,
	.fb_write	= drm_fb_helper_sys_write,
	.fb_fillrect	= drm_fb_helper_sys_fillrect,
	.fb_copyarea	= drm_fb_helper_sys_copyarea,
	.fb_imageblit	= drm_fb_helper_sys_imageblit,
	.fb_mmap	= sprd_fbdev_mmap,
};

static const struct drm_framebuffer_funcs sprd_fbdev_fb_funcs = {
	.destroy	= drm_gem_fb_destroy,
	.create_handle	= drm_gem_fb_create_handle,
};

static int sprd_fbdev_probe(struct drm_fb_helper *helper,
			    struct drm_fb_helper_surface_size *sizes)
{
	struct drm_device *drm = helper->dev;
	struct drm_mode_fb_cmd2 cmd = {
		.width		= sizes->surface_width,
		.height		= sizes->surface_height,
		.pixel_format	= DRM_FORMAT_XBGR8888,
		.pitches	= { sizes->surface_width * 4 },
	};
	struct drm_gem_cma_object *cma;
	struct drm_framebuffer *fb;
	struct fb_info *info;
	int ret;

	cma = drm_gem_cma_create(drm, cmd.pitches[0] * cmd.height);
	if (IS_ERR(cma))
		return PTR_ERR(cma);

	fb = kzalloc(sizeof(*fb), GFP_KERNEL);
	if (!fb) {
		drm_gem_object_put_unlocked(&cma->base);
		return -ENOMEM;
	}
	drm_helper_mode_fill_fb_struct(drm, fb, &cmd);
	fb->obj[0] = &cma->base;
	ret = drm_framebuffer_init(drm, fb, &sprd_fbdev_fb_funcs);
	if (ret) {
		kfree(fb);
		drm_gem_object_put_unlocked(&cma->base);
		return ret;
	}

	info = drm_fb_helper_alloc_fbi(helper);
	if (IS_ERR(info)) {
		drm_framebuffer_remove(fb);
		return PTR_ERR(info);
	}
	helper->fb = fb;
	info->par = helper;
	info->fbops = &sprd_fbdev_ops;
	strscpy(info->fix.id, "sprd-drm", sizeof(info->fix.id));
	drm_fb_helper_fill_fix(info, fb->pitches[0], fb->format->depth);
	drm_fb_helper_fill_var(info, helper, sizes->fb_width,
			       sizes->fb_height);
	info->var.red.offset = 0;
	info->var.blue.offset = 16;
	info->screen_buffer = cma->vaddr;
	info->screen_size = cma->base.size;
	info->fix.smem_len = cma->base.size;
	return 0;
}

static const struct drm_fb_helper_funcs sprd_fbdev_funcs = {
	.fb_probe = sprd_fbdev_probe,
};

void sprd_fbdev_init(struct drm_device *drm)
{
	struct drm_fb_helper *helper;
	int ret;

	/* lives as long as the device, which is never removed */
	helper = devm_kzalloc(drm->dev, sizeof(*helper), GFP_KERNEL);
	if (!helper)
		return;
	ret = drm_client_init(drm, &helper->client, "fbdev", NULL);
	if (ret)
		return;
	ret = drm_fb_helper_fbdev_setup(drm, helper, &sprd_fbdev_funcs, 32, 1);
	if (ret) {
		dev_warn(drm->dev, "no /dev/fb0 (%d)\n", ret);
		drm_client_release(&helper->client);
		return;
	}
	drm_client_add(&helper->client);
}
