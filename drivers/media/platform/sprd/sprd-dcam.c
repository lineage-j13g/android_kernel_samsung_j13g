// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G camera interface (DCAM) and its MIPI CSI-2 receiver
 *
 * One video device; its inputs are the sensors, port N of the device tree
 * being input N.  Pictures take the way called "path 2", unscaled.
 *
 * Registers and sequences: sprd_dcam/sc8830g and sprd_sensor/csi2 of the
 * vendor 3.10 kernel.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include <soc/sprd/glb.h>
#include <soc/sprd/scx30g-mm.h>

/* DCAM */
#define DCAM_CFG		0x000
#define   CFG_PATH2_EN		BIT(2)
#define   CFG_CSI		BIT(9)
#define DCAM_CONTROL		0x004
#define   CTL_CAP_FORCE_COPY	BIT(0)
#define   CTL_CAP_EN		BIT(2)
#define   CTL_PATH2_FORCE_COPY	(BIT(12) | BIT(16))
#define   CTL_PATH2_AUTO_COPY	BIT(13)
#define DCAM_PATH2_CFG		0x024
#define   PATH2_SCALER_BYPASS	BIT(20)
#define DCAM_PATH2_SRC_SIZE	0x028
#define DCAM_PATH2_DST_SIZE	0x02c
#define DCAM_PATH2_TRIM_START	0x030
#define DCAM_PATH2_TRIM_SIZE	0x034
#define DCAM_INT_STS		0x03c
#define DCAM_INT_MASK		0x040		/* 1: enabled */
#define DCAM_INT_CLR		0x044
#define DCAM_INT_RAW		0x048
#define   INT_PATH2_DONE	BIT(8)
#define   INT_PATH2_OV		BIT(9)
#define   INT_LINE_ERR		BIT(10)
#define   INT_FRAME_ERR		BIT(11)
#define   INT_MIPI_OV		BIT(14)
#define   INT_PATH2_SOF		BIT(20)
#define   INT_ERRORS		(INT_PATH2_OV | INT_LINE_ERR |		\
				 INT_FRAME_ERR | INT_MIPI_OV)
#define   INT_USED		(INT_PATH2_DONE | INT_PATH2_SOF | INT_ERRORS)
#define   INT_ALL		GENMASK(23, 0)
#define DCAM_FRM_ADDR4		0x05c		/* path 2, Y */
#define DCAM_FRM_ADDR5		0x060		/* path 2, UV */
#define DCAM_ENDIAN_SEL		0x06c
#define   ENDIAN_PATH2_LITTLE	(BIT(10) | BIT(12) | BIT(18) | BIT(19))
#define DCAM_AHBM_STS		0x070
#define   AHBM_BUSY		BIT(0)
#define   AHBM_STOP_PATH2	BIT(5)
#define   AHBM_STOP_AXI		BIT(6)
#define   AHBM_ARBITER		BIT(8)
#define   AHBM_PATH2_BUSY	BIT(18)
#define CAP_MIPI_CTRL		0x128
#define   MIPI_MULTI_FRAME	BIT(6)
#define   MIPI_PATTERN_UYVY	(2 << 7)
#define CAP_MIPI_FRM_CTRL	0x12c
#define   MIPI_FRM_COUNT_CLR	BIT(22)
#define CAP_MIPI_START		0x130
#define CAP_MIPI_END		0x134
#define CAP_MIPI_IMG_DECI	0x138
#define CAP_MIPI_FRM_SIZE	0x140

/* CSI-2 host: DesignWare */
#define CSI_VERSION		0x00
#define   CSI_VERSION_KNOWN	0x3130332a
#define CSI_N_LANES		0x04
#define CSI_PHY_SHUTDOWNZ	0x08
#define CSI_DPHY_RSTZ		0x0c
#define CSI_RESETN		0x10
#define CSI_PHY_STATE		0x14
#define CSI_ERR1		0x20
#define CSI_ERR2		0x24
#define CSI_MASK1		0x28
#define CSI_MASK2		0x2c
#define CSI_PHY_TST_CTRL0	0x30
#define   TST_CLR		BIT(0)
#define   TST_CLK		BIT(1)
#define CSI_PHY_TST_CTRL1	0x34
#define   TST_EN		BIT(16)

/* AON_APB */
#define AON_PWR_CTRL		0x0024
#define   CSI0_PHY_PD		BIT(10)
#define   CSI1_PHY_PD		BIT(11)

/* MM_CLK */
#define MM_SENSOR_CFG		0x24
#define   SENSOR_48M		1
#define MM_DCAM_CFG		0x2c
#define   DCAM_256M		2

#define DCAM_INPUTS		2
#define SKIP_FRAMES		3
#define MAX_RESTARTS		20
#define MCLK_PARENT		48000000

static unsigned int lines_short;
module_param(lines_short, uint, 0644);
MODULE_PARM_DESC(lines_short, "leave out so many lines at the bottom (0)");

struct dcam_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct dcam_input {
	struct v4l2_async_subdev asd;
	struct v4l2_subdev *sd;
	unsigned int phy, lanes;
};

struct dcam {
	struct device *dev;
	void __iomem *base, *csi, *clk, *ahb;
	struct regmap *aon;
	struct clk *clk_dcam;
	struct clk_hw mclk;
	unsigned int mclk_div;
	int irq;

	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct v4l2_async_subdev *asds[DCAM_INPUTS];
	struct dcam_input inputs[DCAM_INPUTS];
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;
	unsigned int input;
	struct v4l2_pix_format fmt;
	bool on;			/* power domain in use */
	struct v4l2_subdev *awake;	/* the sensor that has power */
	struct v4l2_ctrl_handler ctrls;	/* those of the sensors */

	spinlock_t irq_lock;		/* all below */
	struct list_head buffers;
	struct dcam_buffer *current_buf, *next_buf;
	bool running;
	unsigned int sequence, restarts, frames, errors, dropped;
	u32 last_error;
};

static inline struct dcam_buffer *to_dcam_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct dcam_buffer, vb);
}

static u32 dcam_read(struct dcam *cam, u32 reg)
{
	return readl(cam->base + reg);
}

static void dcam_write(struct dcam *cam, u32 reg, u32 val)
{
	writel(val, cam->base + reg);
}

static void dcam_update(struct dcam *cam, u32 reg, u32 clear, u32 set)
{
	dcam_write(cam, reg, (dcam_read(cam, reg) & ~clear) | set);
}

/* sensor clock: exists only while the interface is on, as sensors do */

static struct dcam *mclk_to_dcam(struct clk_hw *hw)
{
	return container_of(hw, struct dcam, mclk);
}

static int dcam_mclk_prepare(struct clk_hw *hw)
{
	struct dcam *cam = mclk_to_dcam(hw);

	if (!cam->on)
		return -ENXIO;
	writel(SENSOR_48M | (cam->mclk_div - 1) << 8, cam->clk + MM_SENSOR_CFG);
	scx30g_mm_update(cam->ahb + MM_GEN_CKG_CFG, 0, MM_SENSOR_CKG_EN);
	return 0;
}

static void dcam_mclk_unprepare(struct clk_hw *hw)
{
	struct dcam *cam = mclk_to_dcam(hw);

	if (!WARN_ON(!cam->on))
		scx30g_mm_update(cam->ahb + MM_GEN_CKG_CFG,
				 MM_SENSOR_CKG_EN, 0);
}

static unsigned long dcam_mclk_recalc_rate(struct clk_hw *hw,
					   unsigned long parent)
{
	return parent / mclk_to_dcam(hw)->mclk_div;
}

static long dcam_mclk_round_rate(struct clk_hw *hw, unsigned long rate,
				 unsigned long *parent)
{
	unsigned long div = rate ? DIV_ROUND_UP(*parent, rate) : 8;

	return *parent / clamp(div, 1UL, 8UL);
}

static int dcam_mclk_set_rate(struct clk_hw *hw, unsigned long rate,
			      unsigned long parent)
{
	mclk_to_dcam(hw)->mclk_div = clamp(DIV_ROUND_UP(parent, rate),
					   1UL, 8UL);
	return 0;
}

static const struct clk_ops dcam_mclk_ops = {
	.prepare	= dcam_mclk_prepare,
	.unprepare	= dcam_mclk_unprepare,
	.recalc_rate	= dcam_mclk_recalc_rate,
	.round_rate	= dcam_mclk_round_rate,
	.set_rate	= dcam_mclk_set_rate,
};

/* CSI-2 receiver */

static const struct {
	u16 mbps;		/* below */
	u8 range, settle;
} dcam_phy_rates[] = {
	{   90, 0x00,  4 }, {  100, 0x10,  4 }, {  110, 0x20,  4 },
	{  130, 0x01,  6 }, {  140, 0x11,  6 }, {  150, 0x21,  6 },
	{  170, 0x02,  9 }, {  180, 0x12,  9 }, {  200, 0x22,  9 },
	{  220, 0x03, 10 }, {  240, 0x13, 10 }, {  250, 0x23, 10 },
	{  270, 0x04, 13 }, {  300, 0x14, 13 }, {  330, 0x05, 17 },
	{  360, 0x15, 17 }, {  400, 0x25, 17 }, {  450, 0x06, 25 },
	{  500, 0x16, 26 }, {  550, 0x07, 28 }, {  600, 0x17, 28 },
	{  650, 0x08, 34 }, {  700, 0x18, 37 }, {  750, 0x09, 38 },
	{  800, 0x19, 38 }, {  850, 0x29, 38 }, {  900, 0x39, 38 },
	{  950, 0x0a, 52 }, { 1000, 0x1a, 52 },
};

static void dcam_csi_write(struct dcam *cam, u32 reg, u32 val)
{
	writel(val, cam->csi + reg);
	udelay(1);
}

static void dcam_phy_write(struct dcam *cam, u8 code, u8 val)
{
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, code);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, code | TST_EN);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL0, 0);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, code);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, val);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL0, TST_CLK);
}

static int dcam_csi_start(struct dcam *cam, struct dcam_input *in)
{
	void __iomem *phy_ctrl = cam->ahb + MM_CSI_PHY_CTRL;
	struct v4l2_ctrl *rate;
	unsigned int i, mbps;
	u32 val;

	rate = v4l2_ctrl_find(in->sd->ctrl_handler, V4L2_CID_PIXEL_RATE);
	if (!rate)
		return -EINVAL;
	/* 16 bits per pixel */
	mbps = div_u64(v4l2_ctrl_g_ctrl_int64(rate) * 16,
		       in->lanes * 1000000);
	for (i = 0; i < ARRAY_SIZE(dcam_phy_rates) - 1; i++)
		if (mbps < dcam_phy_rates[i].mbps)
			break;

	sprd_glb_clr(cam->aon, AON_PWR_CTRL, in->phy ? CSI1_PHY_PD : CSI0_PHY_PD);
	scx30g_mm_update(cam->ahb + MM_AHB_EB, 0, MM_CSI_EB);
	scx30g_mm_update(cam->ahb + MM_GEN_CKG_CFG, 0,
			 MM_CSI_CKG_EN | MM_DCAM_MIPI_CKG_EN);
	scx30g_mm_update(cam->ahb + MM_AHB_RST, 0, MM_CSI_SOFT_RST);
	udelay(1);
	scx30g_mm_update(cam->ahb + MM_AHB_RST, MM_CSI_SOFT_RST, 0);
	val = readl(cam->csi + CSI_VERSION);
	if (val != CSI_VERSION_KNOWN) {
		dev_err(cam->dev, "unknown CSI-2 receiver %#x\n", val);
		return -ENODEV;
	}

	/* which of the two PHYs the test interface and the data belong to */
	scx30g_mm_update(phy_ctrl, 0x1f, in->phy ? 0x0f : 0x0c);

	dcam_csi_write(cam, CSI_PHY_SHUTDOWNZ, 0);
	dcam_csi_write(cam, CSI_DPHY_RSTZ, 0);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL0, TST_CLR);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL0, 0);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, 0);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL0, TST_CLK);
	dcam_phy_write(cam, 0x34, 0x14);
	dcam_phy_write(cam, 0x44, dcam_phy_rates[i].range << 1);
	dcam_phy_write(cam, 0x75, 0x80 | dcam_phy_rates[i].settle);
	dcam_phy_write(cam, 0x54, 0x14);
	dcam_phy_write(cam, 0x64, 0x14);
	dcam_phy_write(cam, 0x74, 0x14);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, 0);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL1, TST_EN);
	dcam_csi_write(cam, CSI_PHY_TST_CTRL0, 0);

	dcam_csi_write(cam, CSI_N_LANES, in->lanes - 1);
	dcam_csi_write(cam, CSI_PHY_SHUTDOWNZ, 1);
	dcam_csi_write(cam, CSI_DPHY_RSTZ, 1);
	dcam_csi_write(cam, CSI_RESETN, 0);
	dcam_csi_write(cam, CSI_RESETN, 1);
	/* errors are only looked at, see dcam_log_status() */
	dcam_csi_write(cam, CSI_MASK1, ~0);
	dcam_csi_write(cam, CSI_MASK2, ~0);
	dev_dbg(cam->dev, "PHY %u, %u lanes, %u Mbit/s\n", in->phy, in->lanes,
		mbps);
	return 0;
}

static void dcam_csi_stop(struct dcam *cam, struct dcam_input *in)
{
	dcam_csi_write(cam, CSI_PHY_SHUTDOWNZ, 0);
	dcam_csi_write(cam, CSI_RESETN, 0);
	scx30g_mm_update(cam->ahb + MM_GEN_CKG_CFG,
			 MM_CSI_CKG_EN | MM_DCAM_MIPI_CKG_EN, 0);
	scx30g_mm_update(cam->ahb + MM_AHB_EB, MM_CSI_EB, 0);
	sprd_glb_set(cam->aon, AON_PWR_CTRL, in->phy ? CSI1_PHY_PD : CSI0_PHY_PD);
}

/* DCAM: from here on, callers hold irq_lock or have the interrupt off */

static void dcam_wait_idle(struct dcam *cam, u32 busy)
{
	int tries = 1000;

	while ((dcam_read(cam, DCAM_AHBM_STS) & busy) && --tries)
		udelay(1);
	if (!tries)
		dev_warn_ratelimited(cam->dev, "still busy: %#x\n",
				     dcam_read(cam, DCAM_AHBM_STS));
}

static void dcam_reset(struct dcam *cam)
{
	dcam_update(cam, DCAM_AHBM_STS, 0, AHBM_STOP_AXI);
	dcam_wait_idle(cam, AHBM_BUSY);
	scx30g_mm_update(cam->ahb + MM_AHB_RST, 0, MM_DCAM_SOFT_RST);
	udelay(1);
	scx30g_mm_update(cam->ahb + MM_AHB_RST, MM_DCAM_SOFT_RST, 0);
	dcam_write(cam, DCAM_INT_MASK, 0);
	dcam_write(cam, DCAM_INT_CLR, INT_ALL);
	dcam_update(cam, DCAM_AHBM_STS, AHBM_STOP_AXI, 0);
}

/* takes effect at the start of a picture, if copied then */
static void dcam_set_buffer(struct dcam *cam, struct dcam_buffer *buf)
{
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);

	dcam_write(cam, DCAM_FRM_ADDR4, addr);
	dcam_write(cam, DCAM_FRM_ADDR5,
		   addr + cam->fmt.bytesperline * cam->fmt.height);
}

static void dcam_hw_start(struct dcam *cam)
{
	u32 width = cam->fmt.width, height = cam->fmt.height;
	u32 used = height - min(lines_short, height / 2);

	dcam_reset(cam);
	dcam_write(cam, DCAM_CFG, CFG_CSI);
	dcam_write(cam, CAP_MIPI_CTRL, MIPI_MULTI_FRAME | MIPI_PATTERN_UYVY);
	dcam_write(cam, CAP_MIPI_FRM_CTRL, MIPI_FRM_COUNT_CLR | SKIP_FRAMES);
	dcam_write(cam, CAP_MIPI_START, 0);
	dcam_write(cam, CAP_MIPI_END, (width - 1) | (height - 1) << 16);
	dcam_write(cam, CAP_MIPI_IMG_DECI, 0);

	dcam_write(cam, DCAM_PATH2_CFG, PATH2_SCALER_BYPASS);
	dcam_write(cam, DCAM_PATH2_SRC_SIZE, width | height << 16);
	dcam_write(cam, DCAM_PATH2_TRIM_START, 0);
	dcam_write(cam, DCAM_PATH2_TRIM_SIZE, width | used << 16);
	dcam_write(cam, DCAM_PATH2_DST_SIZE, width | used << 16);
	dcam_write(cam, DCAM_ENDIAN_SEL, ENDIAN_PATH2_LITTLE);
	dcam_update(cam, DCAM_AHBM_STS, 0, AHBM_ARBITER);

	dcam_set_buffer(cam, cam->next_buf);
	dcam_update(cam, DCAM_CONTROL, 0, CTL_PATH2_FORCE_COPY);
	dcam_update(cam, DCAM_CFG, 0, CFG_PATH2_EN);
	dcam_write(cam, DCAM_INT_MASK, INT_USED);
	dcam_update(cam, DCAM_CONTROL, 0, CTL_CAP_FORCE_COPY);
	dcam_update(cam, DCAM_CONTROL, 0, CTL_CAP_EN);
}

static void dcam_hw_stop(struct dcam *cam)
{
	dcam_write(cam, DCAM_INT_MASK, 0);
	dcam_update(cam, DCAM_CONTROL, CTL_CAP_EN, 0);
	dcam_update(cam, DCAM_AHBM_STS, 0, AHBM_STOP_PATH2);
	udelay(10);
	dcam_update(cam, DCAM_CFG, CFG_PATH2_EN, 0);
	dcam_update(cam, DCAM_CONTROL, 0, CTL_PATH2_FORCE_COPY);
	dcam_update(cam, DCAM_CONTROL, CTL_PATH2_FORCE_COPY, 0);
	dcam_wait_idle(cam, AHBM_PATH2_BUSY);
	dcam_update(cam, DCAM_AHBM_STS, AHBM_STOP_PATH2, 0);
	dcam_reset(cam);
}

/* a picture begins: it goes to next_buf; choose the one after it */
static void dcam_frame_start(struct dcam *cam)
{
	cam->current_buf = cam->next_buf;
	cam->sequence++;
	/* without another buffer, the same is filled again */
	if (list_empty(&cam->buffers))
		return;
	cam->next_buf = list_first_entry(&cam->buffers, struct dcam_buffer,
					 list);
	list_del(&cam->next_buf->list);
	dcam_set_buffer(cam, cam->next_buf);
	dcam_update(cam, DCAM_CONTROL, 0, CTL_PATH2_AUTO_COPY);
}

static void dcam_frame_done(struct dcam *cam)
{
	struct dcam_buffer *buf = cam->current_buf;

	if (!buf)
		return;
	cam->current_buf = NULL;
	cam->restarts = 0;
	if (buf == cam->next_buf) {
		cam->dropped++;
		return;
	}
	cam->frames++;
	buf->vb.sequence = cam->sequence - 1;
	buf->vb.field = V4L2_FIELD_NONE;
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static void dcam_error(struct dcam *cam, u32 status)
{
	cam->errors++;
	cam->last_error = status;
	dev_warn_ratelimited(cam->dev, "interface error %#x\n", status);
	dcam_hw_stop(cam);
	if (++cam->restarts > MAX_RESTARTS) {
		dev_err(cam->dev, "gave up after %u errors\n", cam->restarts);
		cam->running = false;
		vb2_queue_error(&cam->queue);
		return;
	}
	/* the unfinished buffer comes first again */
	if (cam->current_buf && cam->current_buf != cam->next_buf) {
		list_add(&cam->next_buf->list, &cam->buffers);
		cam->next_buf = cam->current_buf;
	}
	cam->current_buf = NULL;
	dcam_hw_start(cam);
}

static irqreturn_t dcam_interrupt(int irq, void *data)
{
	struct dcam *cam = data;
	u32 status;

	spin_lock(&cam->irq_lock);
	status = dcam_read(cam, DCAM_INT_STS) & INT_USED;
	dcam_write(cam, DCAM_INT_CLR, status);
	if (status && cam->running) {
		if (status & INT_PATH2_DONE)
			dcam_frame_done(cam);
		if (status & INT_ERRORS)
			dcam_error(cam, status);
		else if (status & INT_PATH2_SOF)
			dcam_frame_start(cam);
	}
	spin_unlock(&cam->irq_lock);
	return status ? IRQ_HANDLED : IRQ_NONE;
}

/* videobuf2 */

static int dcam_queue_setup(struct vb2_queue *q, unsigned int *n_buffers,
			    unsigned int *n_planes, unsigned int sizes[],
			    struct device *devs[])
{
	struct dcam *cam = vb2_get_drv_priv(q);

	if (*n_planes)
		return sizes[0] < cam->fmt.sizeimage ? -EINVAL : 0;
	*n_planes = 1;
	sizes[0] = cam->fmt.sizeimage;
	return 0;
}

static int dcam_buf_prepare(struct vb2_buffer *vb)
{
	struct dcam *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, cam->fmt.sizeimage);
	return 0;
}

static void dcam_buf_queue(struct vb2_buffer *vb)
{
	struct dcam *cam = vb2_get_drv_priv(vb->vb2_queue);
	unsigned long flags;

	spin_lock_irqsave(&cam->irq_lock, flags);
	list_add_tail(&to_dcam_buffer(vb)->list, &cam->buffers);
	spin_unlock_irqrestore(&cam->irq_lock, flags);
}

static void dcam_return_buffers(struct dcam *cam, enum vb2_buffer_state state)
{
	struct dcam_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&cam->irq_lock, flags);
	if (cam->current_buf && cam->current_buf != cam->next_buf)
		list_add(&cam->current_buf->list, &cam->buffers);
	if (cam->next_buf)
		list_add(&cam->next_buf->list, &cam->buffers);
	cam->current_buf = cam->next_buf = NULL;
	list_for_each_entry_safe(buf, tmp, &cam->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->irq_lock, flags);
}

static int dcam_power(struct dcam *cam, bool on)
{
	int ret;

	if (!on) {
		scx30g_mm_update(cam->ahb + MM_GEN_CKG_CFG, MM_DCAM_CKG_EN, 0);
		scx30g_mm_update(cam->ahb + MM_AHB_EB, MM_DCAM_EB, 0);
		cam->on = false;
		clk_disable_unprepare(cam->clk_dcam);
		pm_runtime_put_sync(cam->dev);
		pm_relax(cam->dev);
		return 0;
	}
	ret = pm_runtime_get_sync(cam->dev);
	if (ret >= 0)
		ret = clk_prepare_enable(cam->clk_dcam);
	if (ret) {
		pm_runtime_put(cam->dev);
		return ret;
	}
	pm_stay_awake(cam->dev);
	cam->on = true;
	/*
	 * The vendor takes 312 MHz, but that comes from the modem's PLL, which
	 * stops when the modem likes.  Then registers work, and nothing else.
	 */
	writel(DCAM_256M, cam->clk + MM_DCAM_CFG);
	scx30g_mm_update(cam->ahb + MM_AHB_EB, 0, MM_DCAM_EB);
	scx30g_mm_update(cam->ahb + MM_GEN_CKG_CFG, 0, MM_DCAM_CKG_EN);
	udelay(1);
	return 0;
}

static void dcam_sensor_off(struct dcam *cam)
{
	if (!cam->awake)
		return;
	v4l2_subdev_call(cam->awake, core, s_power, 0);
	cam->awake = NULL;
	dcam_power(cam, false);
}

/*
 * A sensor keeps its power, and with it exposure and focus, from one size to
 * the next: large pictures rely on what a small mode has found out before.
 */
static int dcam_sensor_on(struct dcam *cam, struct v4l2_subdev *sd)
{
	int ret;

	if (cam->awake == sd)
		return 0;
	dcam_sensor_off(cam);
	ret = dcam_power(cam, true);
	if (ret)
		return ret;
	ret = v4l2_subdev_call(sd, core, s_power, 1);
	if (ret)
		dcam_power(cam, false);
	else
		cam->awake = sd;
	return ret;
}

static int dcam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct dcam *cam = vb2_get_drv_priv(q);
	struct dcam_input *in = &cam->inputs[cam->input];
	unsigned long flags;
	int ret;

	ret = dcam_sensor_on(cam, in->sd);
	if (ret)
		goto buffers;
	ret = dcam_csi_start(cam, in);
	if (ret)
		goto csi;
	ret = v4l2_subdev_call(in->sd, video, s_stream, 1);
	if (ret)
		goto csi;

	spin_lock_irqsave(&cam->irq_lock, flags);
	cam->sequence = cam->restarts = 0;
	cam->frames = cam->errors = cam->dropped = 0;
	cam->next_buf = list_first_entry(&cam->buffers, struct dcam_buffer,
					 list);
	list_del(&cam->next_buf->list);
	cam->running = true;
	dcam_hw_start(cam);
	spin_unlock_irqrestore(&cam->irq_lock, flags);
	enable_irq(cam->irq);
	return 0;
csi:
	dcam_csi_stop(cam, in);
	dcam_sensor_off(cam);
buffers:
	dcam_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void dcam_stop_streaming(struct vb2_queue *q)
{
	struct dcam *cam = vb2_get_drv_priv(q);
	struct dcam_input *in = &cam->inputs[cam->input];
	bool failed;
	int ret;

	disable_irq(cam->irq);
	failed = !cam->running;
	cam->running = false;
	dcam_hw_stop(cam);
	ret = v4l2_subdev_call(in->sd, video, s_stream, 0);
	dcam_csi_stop(cam, in);
	if (ret || failed)
		dcam_sensor_off(cam);
	dcam_return_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops dcam_queue_ops = {
	.queue_setup		= dcam_queue_setup,
	.buf_prepare		= dcam_buf_prepare,
	.buf_queue		= dcam_buf_queue,
	.start_streaming	= dcam_start_streaming,
	.stop_streaming		= dcam_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

/* V4L2 */

static int dcam_querycap(struct file *file, void *priv,
			 struct v4l2_capability *cap)
{
	strlcpy(cap->driver, "sprd-dcam", sizeof(cap->driver));
	strlcpy(cap->card, "Spreadtrum camera interface", sizeof(cap->card));
	strlcpy(cap->bus_info, "platform:sprd-dcam", sizeof(cap->bus_info));
	return 0;
}

static int dcam_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV16;
	return 0;
}

static int dcam_set_sensor_fmt(struct dcam *cam, unsigned int input,
			       struct v4l2_pix_format *pix, u32 which)
{
	struct v4l2_subdev_format format = {
		.which	= which,
		.format	= {
			.width	= pix->width,
			.height	= pix->height,
			.code	= MEDIA_BUS_FMT_UYVY8_1X16,
		},
	};
	int ret;

	if (!cam->inputs[input].sd)
		return -ENODEV;
	ret = v4l2_subdev_call(cam->inputs[input].sd, pad, set_fmt, NULL,
			       &format);
	if (ret)
		return ret;
	v4l2_fill_pix_format(pix, &format.format);
	pix->pixelformat = V4L2_PIX_FMT_NV16;
	pix->bytesperline = pix->width;
	pix->sizeimage = pix->width * pix->height * 2;
	return 0;
}

static int dcam_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct dcam *cam = video_drvdata(file);

	/* no sensor has turned up yet */
	if (!cam->fmt.width)
		return -ENODEV;
	f->fmt.pix = cam->fmt;
	return 0;
}

static int dcam_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct dcam *cam = video_drvdata(file);

	return dcam_set_sensor_fmt(cam, cam->input, &f->fmt.pix,
				   V4L2_SUBDEV_FORMAT_TRY);
}

static int dcam_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct dcam *cam = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	ret = dcam_set_sensor_fmt(cam, cam->input, &f->fmt.pix,
				  V4L2_SUBDEV_FORMAT_ACTIVE);
	if (!ret)
		cam->fmt = f->fmt.pix;
	return ret;
}

static int dcam_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *f)
{
	struct dcam *cam = video_drvdata(file);
	struct v4l2_subdev_frame_size_enum fse = {
		.index	= f->index,
		.code	= MEDIA_BUS_FMT_UYVY8_1X16,
		.which	= V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	int ret;

	if (f->pixel_format != V4L2_PIX_FMT_NV16)
		return -EINVAL;
	if (!cam->inputs[cam->input].sd)
		return -ENODEV;
	ret = v4l2_subdev_call(cam->inputs[cam->input].sd, pad,
			       enum_frame_size, NULL, &fse);
	if (ret)
		return ret;
	f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	f->discrete.width = fse.max_width;
	f->discrete.height = fse.max_height;
	return 0;
}

static int dcam_enum_input(struct file *file, void *priv,
			   struct v4l2_input *inp)
{
	struct dcam *cam = video_drvdata(file);

	if (inp->index >= DCAM_INPUTS)
		return -EINVAL;
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	if (cam->inputs[inp->index].sd)
		strlcpy(inp->name, cam->inputs[inp->index].sd->name,
			sizeof(inp->name));
	else
		inp->status = V4L2_IN_ST_NO_POWER;
	return 0;
}

static int dcam_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = ((struct dcam *)video_drvdata(file))->input;
	return 0;
}

static int dcam_select_input(struct dcam *cam, unsigned int input)
{
	struct v4l2_pix_format fmt = { .width = 640, .height = 480 };
	int ret;

	ret = dcam_set_sensor_fmt(cam, input, &fmt, V4L2_SUBDEV_FORMAT_ACTIVE);
	if (ret)
		return ret;
	if (cam->awake != cam->inputs[input].sd)
		dcam_sensor_off(cam);
	cam->input = input;
	cam->fmt = fmt;
	return 0;
}

static int dcam_s_input(struct file *file, void *priv, unsigned int i)
{
	struct dcam *cam = video_drvdata(file);

	if (i >= DCAM_INPUTS)
		return -EINVAL;
	if (i == cam->input && cam->fmt.width)
		return 0;
	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	return dcam_select_input(cam, i);
}

static int dcam_log_status(struct file *file, void *priv)
{
	struct dcam *cam = video_drvdata(file);

	dev_info(cam->dev, "input %u, %ux%u, %u pictures, %u without a buffer, %u errors, last %#x\n",
		 cam->input, cam->fmt.width, cam->fmt.height, cam->frames,
		 cam->dropped, cam->errors, cam->last_error);
	if (!vb2_start_streaming_called(&cam->queue))
		return 0;
	dev_info(cam->dev, "PHY state %#x, errors %#x %#x, lanes %u\n",
		 readl(cam->csi + CSI_PHY_STATE), readl(cam->csi + CSI_ERR1),
		 readl(cam->csi + CSI_ERR2), readl(cam->csi + CSI_N_LANES) + 1);
	dev_info(cam->dev, "cfg %#x, control %#x, raw interrupts %#x, bus %#x\n",
		 dcam_read(cam, DCAM_CFG), dcam_read(cam, DCAM_CONTROL),
		 dcam_read(cam, DCAM_INT_RAW), dcam_read(cam, DCAM_AHBM_STS));
	dev_info(cam->dev, "capture %#x, count %#x, size seen %#x\n",
		 dcam_read(cam, CAP_MIPI_CTRL),
		 dcam_read(cam, CAP_MIPI_FRM_CTRL),
		 dcam_read(cam, CAP_MIPI_FRM_SIZE));
	return 0;
}

static const struct v4l2_ioctl_ops dcam_ioctl_ops = {
	.vidioc_querycap		= dcam_querycap,
	.vidioc_enum_fmt_vid_cap	= dcam_enum_fmt,
	.vidioc_g_fmt_vid_cap		= dcam_g_fmt,
	.vidioc_try_fmt_vid_cap		= dcam_try_fmt,
	.vidioc_s_fmt_vid_cap		= dcam_s_fmt,
	.vidioc_enum_framesizes		= dcam_enum_framesizes,
	.vidioc_enum_input		= dcam_enum_input,
	.vidioc_g_input			= dcam_g_input,
	.vidioc_s_input			= dcam_s_input,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_create_bufs		= vb2_ioctl_create_bufs,
	.vidioc_prepare_buf		= vb2_ioctl_prepare_buf,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
	.vidioc_log_status		= dcam_log_status,
};

static int dcam_release(struct file *file)
{
	struct dcam *cam = video_drvdata(file);
	bool last;

	mutex_lock(&cam->lock);
	last = v4l2_fh_is_singular_file(file);
	_vb2_fop_release(file, NULL);
	if (last)
		dcam_sensor_off(cam);
	mutex_unlock(&cam->lock);
	return 0;
}

static const struct v4l2_file_operations dcam_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= dcam_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

static int dcam_bound(struct v4l2_async_notifier *notifier,
		      struct v4l2_subdev *sd, struct v4l2_async_subdev *asd)
{
	struct dcam *cam = container_of(notifier, struct dcam, notifier);
	struct dcam_input *in = container_of(asd, struct dcam_input, asd);

	mutex_lock(&cam->lock);
	in->sd = sd;
	if (!cam->fmt.width)
		dcam_select_input(cam, in - cam->inputs);
	mutex_unlock(&cam->lock);
	dev_info(cam->dev, "input %d is %s\n", (int)(in - cam->inputs),
		 sd->name);
	return 0;
}

static void dcam_unbind(struct v4l2_async_notifier *notifier,
			struct v4l2_subdev *sd, struct v4l2_async_subdev *asd)
{
	struct dcam *cam = container_of(notifier, struct dcam, notifier);

	mutex_lock(&cam->lock);
	container_of(asd, struct dcam_input, asd)->sd = NULL;
	cam->fmt.width = 0;
	mutex_unlock(&cam->lock);
}

static const struct v4l2_async_notifier_operations dcam_notifier_ops = {
	.bound	= dcam_bound,
	.unbind	= dcam_unbind,
};

static int dcam_parse_inputs(struct dcam *cam)
{
	struct device_node *ep = NULL, *remote;
	struct v4l2_fwnode_endpoint bus;
	struct dcam_input *in;
	int ret;

	for_each_endpoint_of_node(cam->dev->of_node, ep) {
		ret = v4l2_fwnode_endpoint_parse(of_fwnode_handle(ep), &bus);
		if (ret)
			goto put;
		ret = -EINVAL;
		if (bus.base.port >= DCAM_INPUTS || bus.bus_type !=
		    V4L2_MBUS_CSI2 || !bus.bus.mipi_csi2.num_data_lanes ||
		    bus.bus.mipi_csi2.num_data_lanes > 2)
			goto put;
		in = &cam->inputs[bus.base.port];
		if (in->lanes)
			goto put;
		remote = of_graph_get_remote_port_parent(ep);
		if (!remote)
			goto put;
		in->phy = bus.base.port;
		in->lanes = bus.bus.mipi_csi2.num_data_lanes;
		in->asd.match_type = V4L2_ASYNC_MATCH_FWNODE;
		in->asd.match.fwnode = of_fwnode_handle(remote);
		cam->asds[cam->notifier.num_subdevs++] = &in->asd;
	}
	cam->notifier.subdevs = cam->asds;
	cam->notifier.ops = &dcam_notifier_ops;
	return cam->notifier.num_subdevs ? 0 : -ENODEV;
put:
	of_node_put(ep);
	dev_err(cam->dev, "bad endpoint\n");
	return ret;
}

static void dcam_put_inputs(struct dcam *cam)
{
	int i;

	for (i = 0; i < DCAM_INPUTS; i++)
		of_node_put(to_of_node(cam->inputs[i].asd.match.fwnode));
}

static int dcam_register_mclk(struct dcam *cam)
{
	struct clk *parent = devm_clk_get(cam->dev, "mclk-src");
	struct clk_init_data init = {
		.name		= "camera-mclk",
		.ops		= &dcam_mclk_ops,
		.num_parents	= 1,
	};
	const char *name;
	int ret;

	if (IS_ERR(parent))
		return PTR_ERR(parent);
	if (clk_get_rate(parent) != MCLK_PARENT)
		return -EINVAL;
	name = __clk_get_name(parent);
	init.parent_names = &name;
	cam->mclk.init = &init;
	cam->mclk_div = 2;
	ret = devm_clk_hw_register(cam->dev, &cam->mclk);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(cam->dev, of_clk_hw_simple_get,
					   &cam->mclk);
}

static int dcam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	struct device_node *np;
	struct vb2_queue *q;
	struct resource ahb;
	struct dcam *cam;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	mutex_init(&cam->lock);
	spin_lock_init(&cam->irq_lock);
	INIT_LIST_HEAD(&cam->buffers);
	platform_set_drvdata(pdev, cam);

	cam->base = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(cam->base))
		return PTR_ERR(cam->base);
	cam->csi = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 1));
	if (IS_ERR(cam->csi))
		return PTR_ERR(cam->csi);

	/* shared with the power domain, whose own registers are the clocks' */
	np = of_parse_phandle(dev->of_node, "sprd,syscon-mm-ahb", 0);
	ret = np ? of_address_to_resource(np, 0, &ahb) : -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;
	cam->ahb = devm_ioremap(dev, ahb.start, resource_size(&ahb));
	np = of_parse_phandle(dev->of_node, "power-domains", 0);
	ret = np ? of_address_to_resource(np, 0, &ahb) : -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;
	cam->clk = devm_ioremap(dev, ahb.start, resource_size(&ahb));
	if (!cam->ahb || !cam->clk)
		return -ENOMEM;
	cam->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-aon-apb");
	if (IS_ERR(cam->aon))
		return PTR_ERR(cam->aon);
	cam->clk_dcam = devm_clk_get(dev, "dcam");
	if (IS_ERR(cam->clk_dcam))
		return PTR_ERR(cam->clk_dcam);

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0)
		return cam->irq;
	irq_set_status_flags(cam->irq, IRQ_NOAUTOEN);
	ret = devm_request_irq(dev, cam->irq, dcam_interrupt, 0,
			       dev_name(dev), cam);
	if (ret)
		return ret;
	ret = dcam_register_mclk(cam);
	if (ret)
		return ret;
	ret = dcam_parse_inputs(cam);
	if (ret)
		goto inputs;

	/* every sensor's controls end up here, and with the video device */
	v4l2_ctrl_handler_init(&cam->ctrls, 8);
	cam->v4l2_dev.ctrl_handler = &cam->ctrls;
	ret = cam->ctrls.error;
	if (ret)
		goto ctrls;
	ret = v4l2_device_register(dev, &cam->v4l2_dev);
	if (ret)
		goto ctrls;

	q = &cam->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->dev = dev;
	q->drv_priv = cam;
	q->buf_struct_size = sizeof(struct dcam_buffer);
	q->ops = &dcam_queue_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_buffers_needed = 2;
	q->lock = &cam->lock;
	/* with an IOMMU, a buffer is in one piece here, however large */
	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		goto v4l2;
	ret = vb2_queue_init(q);
	if (ret) {
		vb2_dma_contig_clear_max_seg_size(dev);
		goto v4l2;
	}

	pm_runtime_enable(dev);
	device_init_wakeup(dev, true);

	vdev = &cam->vdev;
	strlcpy(vdev->name, "sprd-dcam", sizeof(vdev->name));
	vdev->fops = &dcam_fops;
	vdev->ioctl_ops = &dcam_ioctl_ops;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &cam->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &cam->lock;
	video_set_drvdata(vdev, cam);
	ret = video_register_device(vdev, VFL_TYPE_GRABBER, -1);
	if (ret)
		goto pm;
	ret = v4l2_async_notifier_register(&cam->v4l2_dev, &cam->notifier);
	if (!ret)
		return 0;

	video_unregister_device(vdev);
pm:
	device_init_wakeup(dev, false);
	pm_runtime_disable(dev);
	vb2_queue_release(q);
	vb2_dma_contig_clear_max_seg_size(dev);
v4l2:
	v4l2_device_unregister(&cam->v4l2_dev);
ctrls:
	v4l2_ctrl_handler_free(&cam->ctrls);
inputs:
	dcam_put_inputs(cam);
	return ret;
}

static int dcam_remove(struct platform_device *pdev)
{
	struct dcam *cam = platform_get_drvdata(pdev);

	video_unregister_device(&cam->vdev);
	v4l2_async_notifier_unregister(&cam->notifier);
	v4l2_device_unregister(&cam->v4l2_dev);
	v4l2_ctrl_handler_free(&cam->ctrls);
	vb2_queue_release(&cam->queue);
	vb2_dma_contig_clear_max_seg_size(cam->dev);
	device_init_wakeup(cam->dev, false);
	pm_runtime_disable(cam->dev);
	dcam_put_inputs(cam);
	return 0;
}

/* a wakeup source keeps the system awake; this is for those who insist */
static int __maybe_unused dcam_suspend(struct device *dev)
{
	struct dcam *cam = dev_get_drvdata(dev);

	return cam->on ? -EBUSY : 0;
}

static const struct dev_pm_ops dcam_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(dcam_suspend, NULL)
};

static const struct of_device_id dcam_of_match[] = {
	{ .compatible = "sprd,scx30g-dcam" },
	{ }
};
MODULE_DEVICE_TABLE(of, dcam_of_match);

static struct platform_driver dcam_driver = {
	.probe	= dcam_probe,
	.remove	= dcam_remove,
	.driver	= {
		.name			= "sprd-dcam",
		.of_match_table		= dcam_of_match,
		.pm			= &dcam_pm_ops,
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(dcam_driver);

MODULE_DESCRIPTION("Spreadtrum SCX30G camera interface");
MODULE_LICENSE("GPL v2");
