// SPDX-License-Identifier: GPL-2.0
/*
 * Display controller (DISPC) of the Spreadtrum SCX30G
 *
 * Two layers in a fixed order: IMG below, for video or RGB, and OSD above,
 * RGB only.  Neither can scale.  OSD is the primary plane, because it is the
 * one that every picture uses; the overlay plane IMG shows where OSD has
 * transparent pixels or does not reach.
 *
 * New settings are written at any time and taken over together at the next
 * frame after DPI_UPDATE.  The controller then raises UPDATE_DONE.
 *
 * The boot loader leaves the controller, the link and the panel running.
 * The timing is read back, not repeated here.
 *
 * Registers and the order of switching from sprdfb_dispc.c of the vendor 3.10
 * kernel.
 */
#include <drm/drmP.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_fb_cma_helper.h>
#include <drm/drm_gem_cma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_plane_helper.h>
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/timer.h>

#include <soc/sprd/glb.h>
#include <soc/sprd/scx30g-dsi.h>

#include "sprd_drm.h"

#define DISPC_CTRL		0x00
#define   CTRL_ENABLE		BIT(0)
#define   CTRL_RUN		BIT(4)
#define   CTRL_DITHER		BIT(6)
#define   CTRL_POWER		BIT(7)
#define DISPC_SIZE_XY		0x04
#define DISPC_RSTN		0x08		/* the panel, on some boards */
#define DISPC_BUF_THRES		0x0c
/* fetch at 0x960 words left; less runs dry when the memory is slow to wake */
#define   BUF_THRES_SCX30G	(0x960 << 16 | 0x960)
#define DISPC_IMG_CTRL		0x20
#define DISPC_IMG_Y_BASE	0x24
#define DISPC_IMG_UV_BASE	0x28
#define DISPC_IMG_SIZE_XY	0x30
#define DISPC_IMG_PITCH		0x34		/* pitches are in pixels */
#define DISPC_IMG_DISP_XY	0x38
#define DISPC_BG_COLOR		0x3c
#define DISPC_OSD_CTRL		0x40
#define   LAYER_ENABLE		BIT(0)
#define   LAYER_BLOCK_ALPHA	BIT(2)		/* OSD only, like the next */
#define   LAYER_PREMULTIPLIED	(2 << 16)
#define   LAYER_FORMAT(x)	((x) << 4)
#define     FORMAT_YUV422	0
#define     FORMAT_YUV420	1
#define     FORMAT_8888		3
#define     FORMAT_565		5
#define   LAYER_ENDIAN(y, uv)	((y) << 8 | (uv) << 10)
#define   LAYER_SWAP		BIT(15)		/* red and blue, or U and V */
#define DISPC_OSD_BASE		0x44
#define DISPC_OSD_SIZE_XY	0x48
#define DISPC_OSD_PITCH		0x4c
#define DISPC_OSD_DISP_XY	0x50
#define DISPC_OSD_ALPHA		0x54
#define DISPC_Y2R_CTRL		0x60
#define DISPC_Y2R_Y		0x64
#define DISPC_Y2R_U		0x68
#define DISPC_Y2R_V		0x6c
#define DISPC_INT_EN		0x70
#define DISPC_INT_CLR		0x74
#define DISPC_INT_STATUS	0x78
#define   INT_ERR		BIT(2)		/* the buffer ran dry */
#define   INT_UPDATE_DONE	BIT(4)
#define   INT_VSYNC		BIT(5)
#define   INT_ALL		0x3f
#define DISPC_DPI_CTRL		0x80
#define   DPI_UPDATE_SW_ONLY	BIT(4)
#define   DPI_UPDATE		BIT(5)
#define DISPC_DPI_H_TIMING	0x84
#define DISPC_DPI_V_TIMING	0x88
/* read only: what the picture on the screen uses */
#define SHDW_IMG_CTRL		0xc0
#define SHDW_IMG_Y_BASE		0xc4
#define SHDW_OSD_CTRL		0xe0
#define SHDW_OSD_BASE		0xe4

/* AP_AHB */
#define AHB_EB			0x0000
#define AHB_RST			0x0004
#define   AHB_DISPC		BIT(1)
/* AON_APB */
#define APB_EB1			0x0004
#define   APB_DISP_EMC		BIT(11)

/* the pixel clock cannot be read; all these panels are made for this */
#define PANEL_FPS		60

/* a settings change without UPDATE_DONE counts as done after this many frames */
#define UPDATE_FRAMES		3
/* and after this time if there is no interrupt at all */
#define UPDATE_TIMEOUT		msecs_to_jiffies(100)

struct sprd_dispc {
	struct device *dev;
	void __iomem *regs;
	struct regmap *ahb, *aon;
	struct sprd_dsi *dsi;		/* NULL: the panel has to stay on */
	struct backlight_device *backlight;
	int irq;

	struct drm_crtc crtc;
	struct drm_plane osd, img;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_display_mode mode;

	/* what the boot loader chose */
	u32 ctrl, dpi_ctrl, h_timing, v_timing;
	u32 rstn, img_size, img_pitch;

	bool powered;			/* registers have a clock */
	bool dark;			/* light is off until the next picture */
	u32 osd_ctrl;
	bool osd_alpha, img_on;

	spinlock_t lock;		/* the interrupt and all below */
	u32 int_en;
	struct drm_pending_vblank_event *event;
	int event_frames;
	struct timer_list event_timer;
	unsigned int updates, frames, underflows, silent, early, lost;
};

static bool panel_off = true;
module_param(panel_off, bool, 0644);
MODULE_PARM_DESC(panel_off, "switch the panel off with the screen");

#define crtc_to_dispc(x)	container_of(x, struct sprd_dispc, crtc)
#define connector_to_dispc(x)	container_of(x, struct sprd_dispc, connector)

static u32 dispc_read(struct sprd_dispc *dispc, u32 reg)
{
	return readl(dispc->regs + reg);
}

static void dispc_write(struct sprd_dispc *dispc, u32 val, u32 reg)
{
	writel(val, dispc->regs + reg);
}

/* ---- power ---- */

/* everything but the layers */
static void dispc_setup(struct sprd_dispc *dispc)
{
	dispc_write(dispc, dispc->mode.vdisplay << 16 | dispc->mode.hdisplay,
		    DISPC_SIZE_XY);
	dispc_write(dispc, BUF_THRES_SCX30G, DISPC_BUF_THRES);
	dispc_write(dispc, 0, DISPC_BG_COLOR);
	dispc_write(dispc, 0xff, DISPC_OSD_ALPHA);
	/* BT.601, limited range */
	dispc_write(dispc, 1, DISPC_Y2R_CTRL);
	dispc_write(dispc, 0x02 << 16 | 0x12a, DISPC_Y2R_Y);
	dispc_write(dispc, 0x80 << 16 | 0x123, DISPC_Y2R_U);
	dispc_write(dispc, 0x80 << 16 | 0x123, DISPC_Y2R_V);
}

static void dispc_irq_on(struct sprd_dispc *dispc)
{
	unsigned long flags;

	spin_lock_irqsave(&dispc->lock, flags);
	dispc->int_en = INT_ERR | INT_UPDATE_DONE;
	dispc_write(dispc, INT_ALL, DISPC_INT_CLR);
	dispc_write(dispc, dispc->int_en, DISPC_INT_EN);
	spin_unlock_irqrestore(&dispc->lock, flags);
}

static void dispc_irq_off(struct sprd_dispc *dispc)
{
	unsigned long flags;

	spin_lock_irqsave(&dispc->lock, flags);
	dispc->int_en = 0;
	dispc_write(dispc, 0, DISPC_INT_EN);
	spin_unlock_irqrestore(&dispc->lock, flags);
	/* the handler reads registers, which are about to lose their clock */
	synchronize_irq(dispc->irq);
}

static void dispc_power_off(struct sprd_dispc *dispc)
{
	if (sprd_dsi_panel_off(dispc->dsi))
		dev_warn(dispc->dev, "the panel did not take the off commands\n");
	sprd_dsi_link_off(dispc->dsi);

	dispc_write(dispc, dispc->dpi_ctrl | DPI_UPDATE_SW_ONLY,
		    DISPC_DPI_CTRL);
	dispc_write(dispc, dispc_read(dispc, DISPC_CTRL) & ~CTRL_RUN,
		    DISPC_CTRL);
	msleep(50);		/* the controller finishes its frame */
	dispc_irq_off(dispc);
	sprd_glb_clr(dispc->aon, APB_EB1, APB_DISP_EMC);
	sprd_glb_clr(dispc->ahb, AHB_EB, AHB_DISPC);
	dispc->powered = false;
}

/* up to the point where only the layers are missing; dispc_update() starts it */
static void dispc_power_on(struct sprd_dispc *dispc)
{
	sprd_glb_set(dispc->ahb, AHB_EB, AHB_DISPC);
	sprd_glb_set(dispc->aon, APB_EB1, APB_DISP_EMC);
	/* it was stopped halfway: start with empty buffers, or the picture shakes */
	sprd_glb_set(dispc->ahb, AHB_RST, AHB_DISPC);
	udelay(10);
	sprd_glb_clr(dispc->ahb, AHB_RST, AHB_DISPC);
	udelay(10);
	dispc_write(dispc, dispc->ctrl & ~CTRL_RUN, DISPC_CTRL);
	dispc_write(dispc, dispc->rstn, DISPC_RSTN);
	dispc_write(dispc, dispc->img_size, DISPC_IMG_SIZE_XY);
	dispc_write(dispc, dispc->img_pitch, DISPC_IMG_PITCH);
	dispc_write(dispc, dispc->h_timing, DISPC_DPI_H_TIMING);
	dispc_write(dispc, dispc->v_timing, DISPC_DPI_V_TIMING);
	dispc_write(dispc, dispc->dpi_ctrl | DPI_UPDATE_SW_ONLY,
		    DISPC_DPI_CTRL);
	dispc_setup(dispc);

	/* the link must be waiting for video before the video starts */
	if (sprd_dsi_panel_on(dispc->dsi))
		dev_err(dispc->dev, "the panel did not come back\n");
	dispc_irq_on(dispc);
	dispc->powered = true;
}

/* what the planes have written counts from the next frame; under the lock */
static void dispc_update(struct sprd_dispc *dispc)
{
	u32 osd = dispc->osd_ctrl;

	/* transparency only where there is something below */
	if (!dispc->osd_alpha || !dispc->img_on)
		osd |= LAYER_BLOCK_ALPHA;
	dispc_write(dispc, osd, DISPC_OSD_CTRL);

	dispc_write(dispc, INT_UPDATE_DONE, DISPC_INT_CLR);
	if (dispc_read(dispc, DISPC_CTRL) & CTRL_RUN) {
		dispc_write(dispc, dispc->dpi_ctrl | DPI_UPDATE,
			    DISPC_DPI_CTRL);
	} else {
		dispc_write(dispc, dispc->dpi_ctrl | DPI_UPDATE_SW_ONLY |
			    DPI_UPDATE, DISPC_DPI_CTRL);
		udelay(30);
		dispc_write(dispc, dispc->dpi_ctrl, DISPC_DPI_CTRL);
		dispc_write(dispc, dispc->ctrl | CTRL_RUN, DISPC_CTRL);
	}
	dispc->updates++;
}

/* ---- interrupt ---- */

static void dispc_send_event(struct sprd_dispc *dispc,
			     struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	spin_lock_irqsave(&dispc->crtc.dev->event_lock, flags);
	drm_crtc_send_vblank_event(&dispc->crtc, event);
	spin_unlock_irqrestore(&dispc->crtc.dev->event_lock, flags);
	drm_crtc_vblank_put(&dispc->crtc);
}

static void dispc_event_timeout(struct timer_list *t)
{
	struct sprd_dispc *dispc = from_timer(dispc, t, event_timer);
	struct drm_pending_vblank_event *event = NULL;
	unsigned long flags;

	spin_lock_irqsave(&dispc->lock, flags);
	if (dispc->event) {
		dispc->lost++;
		swap(event, dispc->event);
	}
	spin_unlock_irqrestore(&dispc->lock, flags);
	if (event) {
		dev_warn_once(dispc->dev, "no interrupt after an update\n");
		dispc_send_event(dispc, event);
	}
}

static irqreturn_t dispc_irq(int irq, void *data)
{
	struct sprd_dispc *dispc = data;
	struct drm_pending_vblank_event *event = NULL;
	u32 status;

	spin_lock(&dispc->lock);
	if (!dispc->int_en) {
		spin_unlock(&dispc->lock);
		return IRQ_NONE;
	}
	status = dispc_read(dispc, DISPC_INT_STATUS);
	dispc_write(dispc, status, DISPC_INT_CLR);

	if (status & INT_ERR) {
		/* once per update, or a starved controller stops the CPU */
		dispc->underflows++;
		dispc->int_en &= ~INT_ERR;
		dispc_write(dispc, dispc->int_en, DISPC_INT_EN);
	}
	if (status & INT_VSYNC) {
		dispc->frames++;
		if (dispc->event && ++dispc->event_frames == UPDATE_FRAMES) {
			dispc->silent++;
			swap(event, dispc->event);
		}
	}
	if ((status & INT_UPDATE_DONE) && dispc->event) {
		if (dispc_read(dispc, SHDW_OSD_BASE) !=
		    dispc_read(dispc, DISPC_OSD_BASE))
			dispc->early++;
		swap(event, dispc->event);
	}
	spin_unlock(&dispc->lock);

	if (status & INT_VSYNC)
		drm_crtc_handle_vblank(&dispc->crtc);
	if (event)
		dispc_send_event(dispc, event);
	return status ? IRQ_HANDLED : IRQ_NONE;
}

static void dispc_vsync_irq(struct sprd_dispc *dispc, bool on)
{
	unsigned long flags;

	spin_lock_irqsave(&dispc->lock, flags);
	if (dispc->int_en) {
		if (on)
			dispc_write(dispc, INT_VSYNC, DISPC_INT_CLR);
		dispc->int_en &= ~INT_VSYNC;
		dispc->int_en |= on ? INT_VSYNC : 0;
		dispc_write(dispc, dispc->int_en, DISPC_INT_EN);
	}
	spin_unlock_irqrestore(&dispc->lock, flags);
}

/* ---- CRTC ---- */

static int sprd_crtc_enable_vblank(struct drm_crtc *crtc)
{
	dispc_vsync_irq(crtc_to_dispc(crtc), true);
	return 0;
}

static void sprd_crtc_disable_vblank(struct drm_crtc *crtc)
{
	dispc_vsync_irq(crtc_to_dispc(crtc), false);
}

static enum drm_mode_status
sprd_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	const struct drm_display_mode *own = &crtc_to_dispc(crtc)->mode;

	return mode->hdisplay == own->hdisplay &&
	       mode->vdisplay == own->vdisplay &&
	       mode->htotal == own->htotal && mode->vtotal == own->vtotal ?
	       MODE_OK : MODE_ONE_SIZE;
}

static void sprd_crtc_atomic_enable(struct drm_crtc *crtc,
				    struct drm_crtc_state *old_state)
{
	struct sprd_dispc *dispc = crtc_to_dispc(crtc);

	if (!dispc->powered)
		dispc_power_on(dispc);
	drm_crtc_vblank_on(crtc);
}

static void sprd_crtc_atomic_disable(struct drm_crtc *crtc,
				     struct drm_crtc_state *old_state)
{
	struct sprd_dispc *dispc = crtc_to_dispc(crtc);
	unsigned long flags;

	backlight_disable(dispc->backlight);
	dispc->dark = true;
	drm_crtc_vblank_off(crtc);

	/* the buffers go away now, whether the panel does or not */
	spin_lock_irqsave(&dispc->lock, flags);
	dispc->osd_ctrl = 0;
	dispc->img_on = false;
	dispc_write(dispc, 0, DISPC_IMG_CTRL);
	dispc_update(dispc);
	spin_unlock_irqrestore(&dispc->lock, flags);
	msleep(2 * 1000 / PANEL_FPS + 1);

	if (dispc->dsi && panel_off)
		dispc_power_off(dispc);

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		crtc->state->event = NULL;
	}
}

static void sprd_crtc_atomic_flush(struct drm_crtc *crtc,
				   struct drm_crtc_state *old_state)
{
	struct sprd_dispc *dispc = crtc_to_dispc(crtc);
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	crtc->state->event = NULL;
	if (event)
		WARN_ON(drm_crtc_vblank_get(crtc));

	spin_lock_irqsave(&dispc->lock, flags);
	dispc_update(dispc);
	WARN_ON(event && dispc->event);
	if (event)
		dispc->event = event;
	dispc->event_frames = 0;
	dispc->int_en |= INT_ERR;
	dispc_write(dispc, dispc->int_en, DISPC_INT_EN);
	spin_unlock_irqrestore(&dispc->lock, flags);
	if (event)
		mod_timer(&dispc->event_timer, jiffies + UPDATE_TIMEOUT);
}

/*
 * A program that flips without asking for an event has no way to know when
 * the previous flip is over.  TWRP is one, and gives up when told -EBUSY, so
 * let it wait here.  Everyone else gets the usual answer.
 */
static int sprd_crtc_page_flip(struct drm_crtc *crtc,
			       struct drm_framebuffer *fb,
			       struct drm_pending_vblank_event *event,
			       uint32_t flags,
			       struct drm_modeset_acquire_ctx *ctx)
{
	struct drm_crtc_commit *commit = crtc->state->commit;
	long ret;

	if (!event && commit) {
		ret = wait_for_completion_interruptible_timeout(
				&commit->flip_done, 2 * UPDATE_TIMEOUT);
		if (ret < 0)
			return ret;
	}
	return drm_atomic_helper_page_flip(crtc, fb, event, flags, ctx);
}

static const struct drm_crtc_helper_funcs sprd_crtc_helper_funcs = {
	.mode_valid	= sprd_crtc_mode_valid,
	.atomic_enable	= sprd_crtc_atomic_enable,
	.atomic_disable	= sprd_crtc_atomic_disable,
	.atomic_flush	= sprd_crtc_atomic_flush,
};

static const struct drm_crtc_funcs sprd_crtc_funcs = {
	.reset			= drm_atomic_helper_crtc_reset,
	.destroy		= drm_crtc_cleanup,
	.set_config		= drm_atomic_helper_set_config,
	.page_flip		= sprd_crtc_page_flip,
	.atomic_duplicate_state	= drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_crtc_destroy_state,
	.enable_vblank		= sprd_crtc_enable_vblank,
	.disable_vblank		= sprd_crtc_disable_vblank,
};

void sprd_dispc_wait_lit(struct drm_device *drm,
			 struct drm_atomic_state *state)
{
	struct sprd_dispc *dispc = drm->dev_private;

	if (!dispc->dark || !dispc->crtc.state->active)
		return;
	drm_atomic_helper_wait_for_flip_done(drm, state);
	msleep(2 * 1000 / PANEL_FPS + 1);
	dispc->dark = false;
	backlight_enable(dispc->backlight);
}

/* ---- planes ---- */

static const u32 sprd_osd_formats[] = {
	DRM_FORMAT_XBGR8888, DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888,
	DRM_FORMAT_RGB565,
};

static const u32 sprd_img_formats[] = {
	DRM_FORMAT_NV12, DRM_FORMAT_NV21, DRM_FORMAT_NV16, DRM_FORMAT_NV61,
	DRM_FORMAT_XBGR8888, DRM_FORMAT_XRGB8888,
};

static u32 sprd_layer_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return LAYER_FORMAT(FORMAT_8888) | LAYER_SWAP;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return LAYER_FORMAT(FORMAT_8888);
	case DRM_FORMAT_RGB565:
		return LAYER_FORMAT(FORMAT_565) | LAYER_ENDIAN(2, 0);
	case DRM_FORMAT_NV12:
		return LAYER_FORMAT(FORMAT_YUV420) | LAYER_ENDIAN(1, 1);
	case DRM_FORMAT_NV21:
		return LAYER_FORMAT(FORMAT_YUV420) | LAYER_ENDIAN(1, 1) |
		       LAYER_SWAP;
	case DRM_FORMAT_NV16:
		return LAYER_FORMAT(FORMAT_YUV422) | LAYER_ENDIAN(1, 1);
	case DRM_FORMAT_NV61:
	default:
		return LAYER_FORMAT(FORMAT_YUV422) | LAYER_ENDIAN(1, 1) |
		       LAYER_SWAP;
	}
}

static u32 plane_pos(struct drm_plane_state *state)
{
	return state->dst.y1 << 16 | state->dst.x1;
}

static u32 plane_size(struct drm_plane_state *state)
{
	return drm_rect_height(&state->dst) << 16 | drm_rect_width(&state->dst);
}

/* start of the visible part: src is clipped, src_x is not */
static dma_addr_t plane_addr(struct drm_plane_state *state, int i)
{
	struct drm_framebuffer *fb = state->fb;
	int x = state->src.x1 >> 16, y = state->src.y1 >> 16;

	if (i) {
		x /= fb->format->hsub;
		y /= fb->format->vsub;
	}
	return drm_fb_cma_get_gem_obj(fb, i)->paddr + fb->offsets[i] +
	       y * fb->pitches[i] + x * fb->format->cpp[i];
}

static int sprd_plane_atomic_check(struct drm_plane *plane,
				   struct drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->fb;
	struct drm_crtc_state *crtc_state;
	int ret, i;

	if (!state->crtc)
		return 0;
	crtc_state = drm_atomic_get_new_crtc_state(state->state, state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;
	ret = drm_atomic_helper_check_plane_state(state, crtc_state,
						  DRM_PLANE_HELPER_NO_SCALING,
						  DRM_PLANE_HELPER_NO_SCALING,
						  true, true);
	if (ret || !state->visible)
		return ret;

	if (fb->pitches[0] % fb->format->cpp[0])
		return -EINVAL;
	if (fb->format->is_yuv) {
		int x = state->src.x1 >> 16, y = state->src.y1 >> 16;

		/* one pitch register for both planes, chroma in pairs */
		if (fb->pitches[1] != fb->pitches[0] || x % 2 ||
		    y % fb->format->vsub ||
		    drm_rect_width(&state->dst) % 2)
			return -EINVAL;
	}
	/* the controller fetches 64 bits at a time */
	for (i = 0; i < fb->format->num_planes; i++)
		if (plane_addr(state, i) & 7)
			return -EINVAL;
	return 0;
}

static void sprd_osd_atomic_update(struct drm_plane *plane,
				   struct drm_plane_state *old_state)
{
	struct sprd_dispc *dispc = plane->dev->dev_private;
	struct drm_plane_state *state = plane->state;

	if (!state->visible) {
		dispc->osd_ctrl = 0;
		return;
	}
	dispc_write(dispc, plane_addr(state, 0), DISPC_OSD_BASE);
	dispc_write(dispc, plane_size(state), DISPC_OSD_SIZE_XY);
	dispc_write(dispc, state->fb->pitches[0] / state->fb->format->cpp[0],
		    DISPC_OSD_PITCH);
	dispc_write(dispc, plane_pos(state), DISPC_OSD_DISP_XY);
	dispc->osd_alpha = state->fb->format->has_alpha;
	dispc->osd_ctrl = LAYER_ENABLE | LAYER_PREMULTIPLIED |
			  sprd_layer_format(state->fb->format->format);
	if (!dispc->osd_alpha)
		dispc->osd_ctrl &= ~LAYER_PREMULTIPLIED;
}

static void sprd_osd_atomic_disable(struct drm_plane *plane,
				    struct drm_plane_state *old_state)
{
	struct sprd_dispc *dispc = plane->dev->dev_private;

	dispc->osd_ctrl = 0;
}

static void sprd_img_atomic_disable(struct drm_plane *plane,
				    struct drm_plane_state *old_state)
{
	struct sprd_dispc *dispc = plane->dev->dev_private;

	dispc_write(dispc, 0, DISPC_IMG_CTRL);
	dispc->img_on = false;
}

static void sprd_img_atomic_update(struct drm_plane *plane,
				   struct drm_plane_state *old_state)
{
	struct sprd_dispc *dispc = plane->dev->dev_private;
	struct drm_plane_state *state = plane->state;

	if (!state->visible) {
		sprd_img_atomic_disable(plane, old_state);
		return;
	}
	dispc_write(dispc, plane_addr(state, 0), DISPC_IMG_Y_BASE);
	if (state->fb->format->is_yuv)
		dispc_write(dispc, plane_addr(state, 1), DISPC_IMG_UV_BASE);
	dispc_write(dispc, plane_size(state), DISPC_IMG_SIZE_XY);
	dispc_write(dispc, state->fb->pitches[0] / state->fb->format->cpp[0],
		    DISPC_IMG_PITCH);
	dispc_write(dispc, plane_pos(state), DISPC_IMG_DISP_XY);
	dispc_write(dispc, LAYER_ENABLE |
		    sprd_layer_format(state->fb->format->format),
		    DISPC_IMG_CTRL);
	dispc->img_on = true;
}

static const struct drm_plane_helper_funcs sprd_osd_helper_funcs = {
	.prepare_fb	= drm_gem_fb_prepare_fb,
	.atomic_check	= sprd_plane_atomic_check,
	.atomic_update	= sprd_osd_atomic_update,
	.atomic_disable	= sprd_osd_atomic_disable,
};

static const struct drm_plane_helper_funcs sprd_img_helper_funcs = {
	.prepare_fb	= drm_gem_fb_prepare_fb,
	.atomic_check	= sprd_plane_atomic_check,
	.atomic_update	= sprd_img_atomic_update,
	.atomic_disable	= sprd_img_atomic_disable,
};

static const struct drm_plane_funcs sprd_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.destroy		= drm_plane_cleanup,
	.reset			= drm_atomic_helper_plane_reset,
	.atomic_duplicate_state	= drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_plane_destroy_state,
};

/* ---- encoder and connector: one panel that is always there ---- */

static const struct drm_encoder_funcs sprd_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int sprd_connector_get_modes(struct drm_connector *connector)
{
	struct sprd_dispc *dispc = connector_to_dispc(connector);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &dispc->mode);
	if (!mode)
		return 0;
	drm_mode_probed_add(connector, mode);
	return 1;
}

static const struct drm_connector_helper_funcs sprd_connector_helper_funcs = {
	.get_modes = sprd_connector_get_modes,
};

static const struct drm_connector_funcs sprd_connector_funcs = {
	.reset			= drm_atomic_helper_connector_reset,
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

/* ---- start ---- */

/* what is needed to switch off; without it the picture just stays on */
static int dispc_init_power(struct sprd_dispc *dispc)
{
	struct device *dev = dispc->dev;

	dispc->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(dispc->backlight)) {
		int ret = PTR_ERR(dispc->backlight);

		dispc->backlight = NULL;
		return ret;
	}
	dispc->ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "sprd,syscon-ap-ahb");
	dispc->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "sprd,syscon-aon-apb");
	if (IS_ERR(dispc->ahb) || IS_ERR(dispc->aon))
		return -EINVAL;
	dispc->dsi = sprd_dsi_init(dev);
	if (IS_ERR(dispc->dsi)) {
		int ret = PTR_ERR(dispc->dsi);

		dispc->dsi = NULL;
		return ret;
	}
	return 0;
}

static int dispc_read_mode(struct sprd_dispc *dispc)
{
	struct drm_display_mode *mode = &dispc->mode;
	u32 size = dispc_read(dispc, DISPC_SIZE_XY);
	u32 h, v;

	dispc->ctrl = dispc_read(dispc, DISPC_CTRL) | CTRL_DITHER | CTRL_POWER;
	dispc->dpi_ctrl = dispc_read(dispc, DISPC_DPI_CTRL) &
			  ~(DPI_UPDATE | DPI_UPDATE_SW_ONLY);
	h = dispc->h_timing = dispc_read(dispc, DISPC_DPI_H_TIMING);
	v = dispc->v_timing = dispc_read(dispc, DISPC_DPI_V_TIMING);
	dispc->rstn = dispc_read(dispc, DISPC_RSTN);
	dispc->img_size = dispc_read(dispc, DISPC_IMG_SIZE_XY);
	dispc->img_pitch = dispc_read(dispc, DISPC_IMG_PITCH);
	mode->hdisplay = size & 0xfff;
	mode->vdisplay = size >> 16 & 0xfff;
	if (!(dispc->ctrl & CTRL_ENABLE) || !(dispc->ctrl & CTRL_RUN) ||
	    !mode->hdisplay || !mode->vdisplay || !h || !v) {
		dev_err(dispc->dev, "the boot loader left no picture\n");
		return -ENODEV;
	}

	/* sync, back porch, front porch */
	mode->hsync_start = mode->hdisplay + (h >> 20);
	mode->hsync_end = mode->hsync_start + (h & 0xff);
	mode->htotal = mode->hsync_end + (h >> 8 & 0xfff);
	mode->vsync_start = mode->vdisplay + (v >> 20);
	mode->vsync_end = mode->vsync_start + (v & 0xff);
	mode->vtotal = mode->vsync_end + (v >> 8 & 0xfff);
	mode->clock = mode->htotal * mode->vtotal * PANEL_FPS / 1000;
	mode->vrefresh = PANEL_FPS;
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	of_property_read_u32(dispc->dev->of_node, "width-mm", &mode->width_mm);
	of_property_read_u32(dispc->dev->of_node, "height-mm",
			     &mode->height_mm);
	drm_mode_set_name(mode);
	return 0;
}

static int dispc_init_objects(struct sprd_dispc *dispc, struct drm_device *drm)
{
	int ret;

	ret = drm_universal_plane_init(drm, &dispc->osd, 1, &sprd_plane_funcs,
				       sprd_osd_formats,
				       ARRAY_SIZE(sprd_osd_formats), NULL,
				       DRM_PLANE_TYPE_PRIMARY, "OSD");
	if (ret)
		return ret;
	drm_plane_helper_add(&dispc->osd, &sprd_osd_helper_funcs);
	ret = drm_universal_plane_init(drm, &dispc->img, 1, &sprd_plane_funcs,
				       sprd_img_formats,
				       ARRAY_SIZE(sprd_img_formats), NULL,
				       DRM_PLANE_TYPE_OVERLAY, "IMG");
	if (ret)
		return ret;
	drm_plane_helper_add(&dispc->img, &sprd_img_helper_funcs);
	ret = drm_plane_create_zpos_immutable_property(&dispc->img, 0);
	if (!ret)
		ret = drm_plane_create_zpos_immutable_property(&dispc->osd, 1);
	if (ret)
		return ret;

	ret = drm_crtc_init_with_planes(drm, &dispc->crtc, &dispc->osd, NULL,
					&sprd_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dispc->crtc, &sprd_crtc_helper_funcs);

	dispc->encoder.possible_crtcs = drm_crtc_mask(&dispc->crtc);
	ret = drm_encoder_init(drm, &dispc->encoder, &sprd_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	ret = drm_connector_init(drm, &dispc->connector, &sprd_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&dispc->connector,
				 &sprd_connector_helper_funcs);
	dispc->connector.display_info.width_mm = dispc->mode.width_mm;
	dispc->connector.display_info.height_mm = dispc->mode.height_mm;
	ret = drm_connector_attach_encoder(&dispc->connector, &dispc->encoder);
	if (ret)
		return ret;

	return drm_vblank_init(drm, 1);
}

int sprd_dispc_init(struct drm_device *drm)
{
	struct platform_device *pdev = to_platform_device(drm->dev);
	struct device *dev = drm->dev;
	struct sprd_dispc *dispc;
	int ret;

	dispc = devm_kzalloc(dev, sizeof(*dispc), GFP_KERNEL);
	if (!dispc)
		return -ENOMEM;
	dispc->dev = dev;
	spin_lock_init(&dispc->lock);
	timer_setup(&dispc->event_timer, dispc_event_timeout, 0);
	drm->dev_private = dispc;

	dispc->regs = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(dispc->regs))
		return PTR_ERR(dispc->regs);
	dispc->irq = platform_get_irq(pdev, 0);
	if (dispc->irq < 0)
		return dispc->irq;

	ret = dispc_init_power(dispc);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_info(dev, "no panel power control (%d)\n", ret);
	ret = dispc_read_mode(dispc);
	if (ret)
		return ret;

	ret = dispc_init_objects(dispc, drm);
	if (ret)
		return ret;

	dispc_write(dispc, 0, DISPC_INT_EN);
	ret = devm_request_irq(dev, dispc->irq, dispc_irq, 0, dev_name(dev),
			       dispc);
	if (ret)
		return ret;

	/* the boot loader's picture stays until the first commit */
	dispc_write(dispc, dispc->ctrl, DISPC_CTRL);
	dispc_setup(dispc);
	dispc->powered = true;
	dispc_irq_on(dispc);
	dev_info(dev, "taking over %ux%u\n", dispc->mode.hdisplay,
		 dispc->mode.vdisplay);
	return 0;
}

void sprd_dispc_stop(struct drm_device *drm)
{
	struct sprd_dispc *dispc = drm->dev_private;

	dispc_irq_off(dispc);
	del_timer_sync(&dispc->event_timer);
}

void sprd_dispc_show(struct drm_device *drm, struct seq_file *m)
{
	struct sprd_dispc *dispc = drm->dev_private;
	unsigned long flags;

	spin_lock_irqsave(&dispc->lock, flags);
	seq_printf(m, "updates %u, frames %u, underflows %u, silent %u, early %u, lost %u\n",
		   dispc->updates, dispc->frames, dispc->underflows,
		   dispc->silent, dispc->early, dispc->lost);
	if (dispc->int_en)
		seq_printf(m, "OSD %08x at %08x, IMG %08x at %08x\n",
			   dispc_read(dispc, SHDW_OSD_CTRL),
			   dispc_read(dispc, SHDW_OSD_BASE),
			   dispc_read(dispc, SHDW_IMG_CTRL),
			   dispc_read(dispc, SHDW_IMG_Y_BASE));
	else
		seq_puts(m, "off\n");
	spin_unlock_irqrestore(&dispc->lock, flags);
}
