/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SPRD_DRM_H
#define __SPRD_DRM_H

struct drm_atomic_state;
struct drm_device;
struct seq_file;
struct sprd_dispc;

/* one CRTC with two planes, an encoder and a connector */
int sprd_dispc_init(struct drm_device *drm);
void sprd_dispc_stop(struct drm_device *drm);
/* light only after there is something to see */
void sprd_dispc_wait_lit(struct drm_device *drm,
			 struct drm_atomic_state *state);
void sprd_dispc_show(struct drm_device *drm, struct seq_file *m);

#ifdef CONFIG_DRM_FBDEV_EMULATION
void sprd_fbdev_init(struct drm_device *drm);
#else
static inline void sprd_fbdev_init(struct drm_device *drm) { }
#endif

#endif
