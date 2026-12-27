// SPDX-License-Identifier: GPL-2.0
/*
 * DRM driver for the display of the Spreadtrum SCX30G
 *
 * The controller has no address translation, so its buffers are contiguous
 * (GEM CMA).  Drawing is another device's job: the Mali-400 has its own
 * driver, and buffers are passed around as dma-bufs.
 */
#include <drm/drmP.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_gem_cma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_helper.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#include "sprd_drm.h"

static void sprd_drm_commit_tail(struct drm_atomic_state *state)
{
	struct drm_device *drm = state->dev;

	/* the registers have no clock while the screen is off */
	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);
	sprd_dispc_wait_lit(drm, state);
	drm_atomic_helper_commit_hw_done(state);
	/* the old buffers are free once the new ones are on the screen */
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs sprd_mode_config_helpers = {
	.atomic_commit_tail = sprd_drm_commit_tail,
};

static const struct drm_mode_config_funcs sprd_mode_config_funcs = {
	.fb_create		= drm_gem_fb_create,
	.output_poll_changed	= drm_fb_helper_output_poll_changed,
	.atomic_check		= drm_atomic_helper_check,
	.atomic_commit		= drm_atomic_helper_commit,
};

static int sprd_drm_show(struct seq_file *m, void *unused)
{
	struct drm_info_node *node = m->private;

	sprd_dispc_show(node->minor->dev, m);
	return 0;
}

static const struct drm_info_list sprd_drm_debugfs[] = {
	{ "dispc", sprd_drm_show, 0 },
};

static int sprd_drm_debugfs_init(struct drm_minor *minor)
{
	return drm_debugfs_create_files(sprd_drm_debugfs,
					ARRAY_SIZE(sprd_drm_debugfs),
					minor->debugfs_root, minor);
}

DEFINE_DRM_GEM_CMA_FOPS(sprd_drm_fops);

static struct drm_driver sprd_drm_driver = {
	.driver_features	= DRIVER_MODESET | DRIVER_GEM | DRIVER_PRIME |
				  DRIVER_ATOMIC,
	.lastclose		= drm_fb_helper_lastclose,
	.fops			= &sprd_drm_fops,
	.name			= "sprd-drm",
	.desc			= "Spreadtrum SCX30G display",
	.date			= "20261227",
	.major			= 1,
	.dumb_create		= drm_gem_cma_dumb_create,
	.gem_free_object_unlocked = drm_gem_cma_free_object,
	.gem_vm_ops		= &drm_gem_cma_vm_ops,
	.debugfs_init		= sprd_drm_debugfs_init,

	.prime_handle_to_fd	= drm_gem_prime_handle_to_fd,
	.prime_fd_to_handle	= drm_gem_prime_fd_to_handle,
	.gem_prime_import	= drm_gem_prime_import,
	.gem_prime_export	= drm_gem_prime_export,
	.gem_prime_get_sg_table	= drm_gem_cma_prime_get_sg_table,
	.gem_prime_import_sg_table = drm_gem_cma_prime_import_sg_table,
	.gem_prime_vmap		= drm_gem_cma_prime_vmap,
	.gem_prime_vunmap	= drm_gem_cma_prime_vunmap,
	.gem_prime_mmap		= drm_gem_cma_prime_mmap,
};

static int sprd_drm_probe(struct platform_device *pdev)
{
	struct drm_device *drm;
	int ret;

	drm = drm_dev_alloc(&sprd_drm_driver, &pdev->dev);
	if (IS_ERR(drm))
		return PTR_ERR(drm);
	platform_set_drvdata(pdev, drm);

	drm_mode_config_init(drm);
	drm->mode_config.funcs = &sprd_mode_config_funcs;
	drm->mode_config.helper_private = &sprd_mode_config_helpers;
	drm->mode_config.max_width = 4095;	/* the pitch has 12 bits */
	drm->mode_config.max_height = 4095;
	drm->mode_config.preferred_depth = 24;

	ret = sprd_dispc_init(drm);
	if (ret)
		goto err_cleanup;

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_poll;

	sprd_fbdev_init(drm);
	return 0;

err_poll:
	drm_kms_helper_poll_fini(drm);
	sprd_dispc_stop(drm);
err_cleanup:
	drm_mode_config_cleanup(drm);
	drm_dev_put(drm);
	return ret;
}

/* a dark screen saves more than the rest of the phone uses asleep */
static int __maybe_unused sprd_drm_suspend(struct device *dev)
{
	return drm_mode_config_helper_suspend(dev_get_drvdata(dev));
}

static int __maybe_unused sprd_drm_resume(struct device *dev)
{
	return drm_mode_config_helper_resume(dev_get_drvdata(dev));
}

static SIMPLE_DEV_PM_OPS(sprd_drm_pm_ops, sprd_drm_suspend, sprd_drm_resume);

static const struct of_device_id sprd_drm_of_match[] = {
	{ .compatible = "sprd,scx30g-dispc" },
	{ }
};

/* built in, so that this is card0 and the picture stays from the start */
static struct platform_driver sprd_drm_platform_driver = {
	.probe	= sprd_drm_probe,
	.driver	= {
		.name			= "sprd-drm",
		.of_match_table		= sprd_drm_of_match,
		.pm			= &sprd_drm_pm_ops,
		.suppress_bind_attrs	= true,
	},
};
builtin_platform_driver(sprd_drm_platform_driver);
