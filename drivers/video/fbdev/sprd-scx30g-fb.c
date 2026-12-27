// SPDX-License-Identifier: GPL-2.0
/*
 * Framebuffer on the display the boot loader left running (SCX30G DISPC)
 *
 * The boot loader has set up the panel, DSI and the pixel clock, and shows a
 * 16bpp picture.  This driver keeps all that and only changes layer OSD1 to
 * 32bpp with a second buffer for page flipping.  Blanking switches the panel,
 * the link and the controller off if the panel is known (sprd_dsi.c in
 * drivers/gpu/drm/sprd).
 *
 * Layer setup, buffer threshold and the order of switching from
 * sprdfb_dispc.c of the vendor 3.10 kernel.
 */
#include <linux/backlight.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#include <soc/sprd/glb.h>

#include <soc/sprd/scx30g-dsi.h>

#define DISPC_CTRL		0x00
#define   CTRL_ENABLE		BIT(0)
#define   CTRL_RUN		BIT(4)
#define   CTRL_DITHER		BIT(6)
#define   CTRL_POWER		BIT(7)
#define DISPC_SIZE_XY		0x04
#define DISPC_BUF_THRES		0x0c
/* fetch at 0x960 words left; less runs dry when the memory is slow to wake */
#define   BUF_THRES_SCX30G	(0x960 << 16 | 0x960)
#define DISPC_IMG_CTRL		0x20
#define DISPC_OSD_CTRL		0x40
#define   OSD_ENABLE		BIT(0)
#define   OSD_BLOCK_ALPHA	BIT(2)
#define   OSD_FORMAT_ABGR8888	(3 << 4)
#define   OSD_RB_SWITCH		BIT(15)
#define DISPC_OSD_BASE_ADDR	0x44
#define DISPC_OSD_SIZE_XY	0x48
#define DISPC_OSD_PITCH		0x4c		/* in pixels */
#define DISPC_OSD_DISP_XY	0x50
#define DISPC_OSD_ALPHA		0x54
#define DISPC_INT_EN		0x70
#define DISPC_INT_CLR		0x74
#define DISPC_INT_RAW		0x7c
#define   INT_UPDATE_DONE	BIT(4)
#define DISPC_DPI_CTRL		0x80
#define   DPI_UPDATE_SW_ONLY	BIT(4)
#define   DPI_UPDATE		BIT(5)
#define DISPC_DPI_V_TIMING	0x88

/* AP_AHB */
#define AHB_EB			0x0000
#define AHB_RST			0x0004
#define   AHB_DISPC		BIT(1)
/* AON_APB */
#define APB_EB1			0x0004
#define   APB_DISP_EMC		BIT(11)

#define SPRD_FB_BUFFERS		2

/* everything here runs under the console lock */
struct sprd_fb {
	struct device *dev;
	void __iomem *dispc;
	struct regmap *ahb, *aon;
	struct sprd_dsi *dsi;		/* NULL: the panel has to stay on */
	struct backlight_device *backlight;
	bool off, suspended;
	u32 saved[DISPC_DPI_V_TIMING / 4 + 1];
	u32 palette[16];
};

static bool panel_off = true;
module_param(panel_off, bool, 0644);
MODULE_PARM_DESC(panel_off, "switch the panel off when blanked");

/* Make the layer registers take effect at the next frame. */
static void sprd_fb_commit(struct sprd_fb *sfb)
{
	u32 val;

	writel(INT_UPDATE_DONE, sfb->dispc + DISPC_INT_CLR);
	val = readl(sfb->dispc + DISPC_DPI_CTRL) & ~DPI_UPDATE_SW_ONLY;
	writel(val | DPI_UPDATE, sfb->dispc + DISPC_DPI_CTRL);

	/* the text console draws from atomic context and need not wait */
	if (preemptible())
		readl_poll_timeout(sfb->dispc + DISPC_INT_RAW, val,
				   val & INT_UPDATE_DONE, 500, 40000);
}

static int sprd_fb_pan_display(struct fb_var_screeninfo *var,
			       struct fb_info *info)
{
	struct sprd_fb *sfb = info->par;
	u32 base;

	if (var->xoffset || var->yoffset + info->var.yres > info->var.yres_virtual)
		return -EINVAL;

	base = info->fix.smem_start + var->yoffset * info->fix.line_length;
	if (sfb->off) {
		sfb->saved[DISPC_OSD_BASE_ADDR / 4] = base;
		return 0;
	}
	writel(base, sfb->dispc + DISPC_OSD_BASE_ADDR);
	sprd_fb_commit(sfb);
	return 0;
}

/* One mode; only the visible part of the buffer can change. */
static int sprd_fb_check_var(struct fb_var_screeninfo *var,
			     struct fb_info *info)
{
	u32 yoffset = var->yoffset, activate = var->activate;

	if (var->xres > info->var.xres || var->yres > info->var.yres ||
	    var->yres_virtual > info->var.yres_virtual ||
	    var->bits_per_pixel != info->var.bits_per_pixel ||
	    yoffset + info->var.yres > info->var.yres_virtual)
		return -EINVAL;

	*var = info->var;
	var->yoffset = yoffset;
	var->activate = activate;
	return 0;
}

static int sprd_fb_setcolreg(u_int regno, u_int red, u_int green, u_int blue,
			     u_int transp, struct fb_info *info)
{
	u32 *palette = info->pseudo_palette;

	if (regno >= 16)
		return -EINVAL;
	palette[regno] = (red >> 8) << info->var.red.offset |
			 (green >> 8) << info->var.green.offset |
			 (blue >> 8) << info->var.blue.offset |
			 0xffu << info->var.transp.offset;
	return 0;
}

static void sprd_fb_power_off(struct sprd_fb *sfb)
{
	int i;

	backlight_disable(sfb->backlight);
	if (sprd_dsi_panel_off(sfb->dsi))
		dev_warn(sfb->dev, "the panel did not take the off commands\n");
	sprd_dsi_link_off(sfb->dsi);

	for (i = 0; i < ARRAY_SIZE(sfb->saved); i++)
		sfb->saved[i] = readl(sfb->dispc + i * 4);

	writel(readl(sfb->dispc + DISPC_DPI_CTRL) | DPI_UPDATE_SW_ONLY,
	       sfb->dispc + DISPC_DPI_CTRL);
	writel(readl(sfb->dispc + DISPC_CTRL) & ~CTRL_RUN,
	       sfb->dispc + DISPC_CTRL);
	msleep(50);		/* the controller finishes its frame */
	sprd_glb_clr(sfb->aon, APB_EB1, APB_DISP_EMC);
	sprd_glb_clr(sfb->ahb, AHB_EB, AHB_DISPC);
	sfb->off = true;
}

static void sprd_fb_power_on(struct sprd_fb *sfb)
{
	int i;

	sprd_glb_set(sfb->ahb, AHB_EB, AHB_DISPC);
	sprd_glb_set(sfb->aon, APB_EB1, APB_DISP_EMC);
	/* it was stopped halfway: start with empty buffers, or the picture shakes */
	sprd_glb_set(sfb->ahb, AHB_RST, AHB_DISPC);
	udelay(10);
	sprd_glb_clr(sfb->ahb, AHB_RST, AHB_DISPC);
	udelay(10);
	writel(sfb->saved[0] & ~CTRL_RUN, sfb->dispc + DISPC_CTRL);
	for (i = 1; i < ARRAY_SIZE(sfb->saved); i++)
		if (i < DISPC_INT_EN / 4 || i > DISPC_INT_RAW / 4)
			writel(sfb->saved[i], sfb->dispc + i * 4);
	writel(0, sfb->dispc + DISPC_INT_EN);
	writel(sfb->saved[DISPC_DPI_CTRL / 4] | DPI_UPDATE_SW_ONLY,
	       sfb->dispc + DISPC_DPI_CTRL);

	/* the link must be waiting for video before the video starts */
	if (sprd_dsi_panel_on(sfb->dsi))
		dev_err(sfb->dev, "the panel did not come back\n");

	writel(readl(sfb->dispc + DISPC_DPI_CTRL) | DPI_UPDATE,
	       sfb->dispc + DISPC_DPI_CTRL);
	udelay(30);
	writel(readl(sfb->dispc + DISPC_DPI_CTRL) & ~DPI_UPDATE_SW_ONLY,
	       sfb->dispc + DISPC_DPI_CTRL);
	writel(sfb->saved[0] | CTRL_RUN, sfb->dispc + DISPC_CTRL);
	sfb->off = false;
	msleep(34);		/* two frames, then light */
	backlight_enable(sfb->backlight);
}

static int sprd_fb_blank(int blank, struct fb_info *info)
{
	struct sprd_fb *sfb = info->par;
	bool off = blank != FB_BLANK_UNBLANK;

	/* an oops wants the screen at once, from any context */
	if (!sfb->dsi || oops_in_progress || off == sfb->off)
		return 0;
	if (!off)
		sprd_fb_power_on(sfb);
	else if (panel_off)
		sprd_fb_power_off(sfb);
	return 0;
}

static struct fb_ops sprd_fb_ops = {
	.owner		= THIS_MODULE,
	.fb_check_var	= sprd_fb_check_var,
	.fb_pan_display	= sprd_fb_pan_display,
	.fb_setcolreg	= sprd_fb_setcolreg,
	.fb_blank	= sprd_fb_blank,
	.fb_fillrect	= cfb_fillrect,
	.fb_copyarea	= cfb_copyarea,
	.fb_imageblit	= cfb_imageblit,
};

static void sprd_fb_setup_layer(struct sprd_fb *sfb, struct fb_info *info)
{
	void __iomem *dispc = sfb->dispc;

	writel(readl(dispc + DISPC_CTRL) | CTRL_DITHER | CTRL_POWER,
	       dispc + DISPC_CTRL);
	writel(BUF_THRES_SCX30G, dispc + DISPC_BUF_THRES);
	writel(0, dispc + DISPC_IMG_CTRL);
	writel(info->fix.smem_start, dispc + DISPC_OSD_BASE_ADDR);
	writel(info->var.yres << 16 | info->var.xres,
	       dispc + DISPC_OSD_SIZE_XY);
	writel(info->var.xres, dispc + DISPC_OSD_PITCH);
	writel(0, dispc + DISPC_OSD_DISP_XY);
	writel(0xff, dispc + DISPC_OSD_ALPHA);
	writel(OSD_ENABLE | OSD_BLOCK_ALPHA | OSD_FORMAT_ABGR8888 |
	       OSD_RB_SWITCH, dispc + DISPC_OSD_CTRL);
	sprd_fb_commit(sfb);
}

/* what is needed to switch off; without it the picture just stays on */
static int sprd_fb_init_power(struct sprd_fb *sfb)
{
	struct device *dev = sfb->dev;

	sfb->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(sfb->backlight))
		return PTR_ERR(sfb->backlight);
	sfb->ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-ap-ahb");
	sfb->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-aon-apb");
	if (IS_ERR(sfb->ahb) || IS_ERR(sfb->aon))
		return -EINVAL;
	sfb->dsi = sprd_dsi_init(dev);
	if (IS_ERR(sfb->dsi)) {
		int ret = PTR_ERR(sfb->dsi);

		sfb->dsi = NULL;
		return ret;
	}
	return 0;
}

static int sprd_fb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource *res, mem;
	struct fb_info *info;
	struct sprd_fb *sfb;
	u32 size, width, height, len;
	int ret;

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	ret = np ? of_address_to_resource(np, 0, &mem) : -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;

	info = framebuffer_alloc(sizeof(*sfb), dev);
	if (!info)
		return -ENOMEM;
	sfb = info->par;
	sfb->dev = dev;

	ret = sprd_fb_init_power(sfb);
	if (ret == -EPROBE_DEFER)
		goto err_release;
	if (ret)
		dev_info(dev, "no panel power control (%d)\n", ret);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	sfb->dispc = devm_ioremap_resource(dev, res);
	if (IS_ERR(sfb->dispc)) {
		ret = PTR_ERR(sfb->dispc);
		goto err_release;
	}

	size = readl(sfb->dispc + DISPC_SIZE_XY);
	width = size & 0xfff;
	height = size >> 16 & 0xfff;
	if (!(readl(sfb->dispc + DISPC_CTRL) & CTRL_ENABLE) || !width ||
	    !height) {
		dev_err(dev, "the boot loader left no picture\n");
		ret = -ENODEV;
		goto err_release;
	}
	dev_info(dev, "taking over %ux%u, layer format %#x\n", width, height,
		 readl(sfb->dispc + DISPC_OSD_CTRL));

	len = width * height * 4 * SPRD_FB_BUFFERS;
	if (len > resource_size(&mem)) {
		ret = -ENOMEM;
		goto err_release;
	}
	info->screen_base = devm_ioremap_wc(dev, mem.start, len);
	if (!info->screen_base) {
		ret = -ENOMEM;
		goto err_release;
	}
	/* the old picture means nothing in the new format */
	memset_io(info->screen_base, 0, len);

	strscpy(info->fix.id, "sprdfb", sizeof(info->fix.id));
	info->fix.type = FB_TYPE_PACKED_PIXELS;
	info->fix.visual = FB_VISUAL_TRUECOLOR;
	info->fix.smem_start = mem.start;
	info->fix.smem_len = len;
	info->fix.line_length = width * 4;
	info->fix.ypanstep = 1;
	info->fix.accel = FB_ACCEL_NONE;

	info->var.xres = info->var.xres_virtual = width;
	info->var.yres = height;
	info->var.yres_virtual = height * SPRD_FB_BUFFERS;
	info->var.bits_per_pixel = 32;
	info->var.red = (struct fb_bitfield){ 0, 8, 0 };
	info->var.green = (struct fb_bitfield){ 8, 8, 0 };
	info->var.blue = (struct fb_bitfield){ 16, 8, 0 };
	info->var.transp = (struct fb_bitfield){ 24, 8, 0 };
	info->var.activate = FB_ACTIVATE_NOW;
	info->var.vmode = FB_VMODE_NONINTERLACED;
	info->var.width = -1;
	info->var.height = -1;
	of_property_read_u32(dev->of_node, "width-mm", &info->var.width);
	of_property_read_u32(dev->of_node, "height-mm", &info->var.height);

	info->fbops = &sprd_fb_ops;
	info->flags = FBINFO_DEFAULT | FBINFO_HWACCEL_YPAN;
	info->screen_size = len;
	info->pseudo_palette = sfb->palette;

	sprd_fb_setup_layer(sfb, info);

	ret = register_framebuffer(info);
	if (ret)
		goto err_release;
	platform_set_drvdata(pdev, info);
	return 0;

err_release:
	framebuffer_release(info);
	return ret;
}

/* a screen that is still on when the system sleeps would eat the battery */
static int __maybe_unused sprd_fb_suspend(struct device *dev)
{
	struct fb_info *info = dev_get_drvdata(dev);
	struct sprd_fb *sfb = info->par;

	console_lock();
	fb_set_suspend(info, 1);
	if (sfb->dsi && !sfb->off && panel_off) {
		sprd_fb_power_off(sfb);
		sfb->suspended = true;
	}
	console_unlock();
	return 0;
}

static int __maybe_unused sprd_fb_resume(struct device *dev)
{
	struct fb_info *info = dev_get_drvdata(dev);
	struct sprd_fb *sfb = info->par;

	console_lock();
	if (sfb->suspended)
		sprd_fb_power_on(sfb);
	sfb->suspended = false;
	fb_set_suspend(info, 0);
	console_unlock();
	return 0;
}

static SIMPLE_DEV_PM_OPS(sprd_fb_pm_ops, sprd_fb_suspend, sprd_fb_resume);

static const struct of_device_id sprd_fb_of_match[] = {
	{ .compatible = "sprd,scx30g-dispc" },
	{ }
};

static struct platform_driver sprd_fb_driver = {
	.probe	= sprd_fb_probe,
	.driver	= {
		.name			= "sprd-scx30g-fb",
		.of_match_table		= sprd_fb_of_match,
		.pm			= &sprd_fb_pm_ops,
		.suppress_bind_attrs	= true,
	},
};
builtin_platform_driver(sprd_fb_driver);
