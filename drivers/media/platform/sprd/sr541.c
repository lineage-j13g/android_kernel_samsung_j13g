// SPDX-License-Identifier: GPL-2.0
/*
 * SiliconFile SR541 and SR200PC20 camera sensors
 *
 * Both contain an image processor and deliver finished pictures (YUV 4:2:2).
 * They need long tables of settings which belong to their maker, so those are
 * loaded as firmware:
 *
 *	char magic[4] = "YSN1"; __le16 n_modes, 0;
 *	per mode: __le16 width, height, mbps_per_lane, 0; __le32 n_regs;
 *		  { __le16 reg, value; } [n_regs];
 *
 * The first "mode", with neither width nor height, is the general set-up.
 *
 * Power-up order and delays: sprd_sensor/power of the vendor 3.10 kernel.
 *
 * SR541 moves its lens by itself, too: it gets told where to look and says
 * when it is done.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <asm/unaligned.h>

#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#include <soc/sprd/sprd-camera.h>

#define SR_MCLK			24000000
#define SR_MAX_MODES		16

struct sr_supply {
	const char *name;
	unsigned int delay_ms;
};

/* SR541: a register is the page and an address on it */
#define SR541_PAGE		0xffff
#define SR541_PAGE_ISP		0x0020
#define   ISP_FOCUS_QUIT	0x001c
#define   ISP_GAIN		0x02ec		/* high byte */
#define   ISP_FOCUS_RANGE1	0x05b0
#define   ISP_FOCUS_STATUS	0x05d4		/* high byte */
#define     FOCUS_DONE		BIT(0)
#define     FOCUS_SHARP		BIT(1)
#define   ISP_LENS_FAR		0x062a
#define   ISP_LENS_NEAR		0x062c
#define   ISP_WINDOW_X0		0x07c4
#define   ISP_WINDOW_X1		0x07c6
#define   ISP_WINDOW_Y0		0x07c8
#define   ISP_WINDOW_Y1		0x07ca
#define   ISP_DARK_GAIN		0x1272		/* low byte */
#define   ISP_FOCUS_RANGE2	0x2c0a
#define SR541_PAGE_FOCUS	0x0040
#define   FOCUS_PARAM		0x3824
#define   FOCUS_COMMAND		0x3826
#define     COMMAND_START	0xaf10
#define   FOCUS_HW_STATUS	0x484c
#define     FOCUS_HW_BUSY	BIT(15)

struct sr_chip {
	const char *name;
	const char *firmware;
	bool wide;			/* 16-bit registers and values */
	bool focus;			/* the lens can be moved */
	unsigned int lanes;
	u16 delay_reg;			/* not a register but a pause */
	unsigned int delay_unit;	/* in ms */
	u16 end_value;			/* of delay_reg; 0: none */
	const struct sr_supply *supplies;	/* in this order */
	unsigned int n_supplies;
	/* what the settings themselves do not do */
	const u16 (*start)[2], (*stop)[2];
	unsigned int n_start, n_stop;
};

struct sr_mode {
	u16 width, height, mbps;
	u32 n_regs;
	const __le16 *regs;
};

struct sr_sensor {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *range, *window;
	struct i2c_client *client;
	const struct sr_chip *chip;
	const struct firmware *fw;
	struct sr_mode modes[SR_MAX_MODES];
	unsigned int n_modes, mode;
	struct regulator_bulk_data supplies[4];
	struct gpio_desc *core, *standby, *reset;
	struct clk *mclk;
	struct mutex lock;		/* all of it, and the controls */
	bool powered;
	int range_set;			/* what the lens is prepared for */
	u32 focus;			/* V4L2_AUTO_FOCUS_STATUS_... */
};

static const struct sr_supply sr541_supplies[] = {
	{ "vaf", 2 }, { "vddio", 3 }, { "vdda", 3 },
};

static const struct sr_supply sr200_supplies[] = {
	{ "vddio", 0 }, { "vdda", 2 },
};

static const u16 sr541_stop[][2] = { { 0xffff, 0x0040 }, { 0x0100, 0x0000 } };
static const u16 sr200_start[][2] = { { 0x03, 0x00 }, { 0x01, 0x30 } };
static const u16 sr200_stop[][2] = { { 0x03, 0x00 }, { 0x01, 0x31 } };

static const struct sr_chip sr541 = {
	.name		= "sr541",
	.firmware	= "sr541.fw",
	.wide		= true,
	.focus		= true,
	.lanes		= 2,
	.delay_reg	= 0xdddd,
	.delay_unit	= 1,
	.supplies	= sr541_supplies,
	.n_supplies	= ARRAY_SIZE(sr541_supplies),
	.stop		= sr541_stop,
	.n_stop		= ARRAY_SIZE(sr541_stop),
};

static const struct sr_chip sr200pc20 = {
	.name		= "sr200pc20",
	.firmware	= "sr200pc20.fw",
	.lanes		= 1,
	.delay_reg	= 0x00ff,
	.delay_unit	= 10,
	.end_value	= 0x00ff,
	.supplies	= sr200_supplies,
	.n_supplies	= ARRAY_SIZE(sr200_supplies),
	.start		= sr200_start,
	.n_start	= ARRAY_SIZE(sr200_start),
	.stop		= sr200_stop,
	.n_stop		= ARRAY_SIZE(sr200_stop),
};

static inline struct sr_sensor *to_sr(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sr_sensor, sd);
}

static int sr_write(struct sr_sensor *sr, u16 reg, u16 value)
{
	u8 wide[] = { reg >> 8, reg, value >> 8, value };
	u8 narrow[] = { reg, value };
	int len = sr->chip->wide ? sizeof(wide) : sizeof(narrow);
	int ret, tries = 3;

	do {
		ret = i2c_master_send(sr->client,
				      sr->chip->wide ? wide : narrow, len);
	} while (ret != len && --tries);
	if (ret == len)
		return 0;
	dev_err(&sr->client->dev, "register %#x: error %d\n", reg, ret);
	return ret < 0 ? ret : -EIO;
}

/* SR541 only */
static int sr_read(struct sr_sensor *sr, u16 reg, u16 *value)
{
	__be16 addr = cpu_to_be16(reg), data;
	struct i2c_msg msgs[] = {
		{
			.addr = sr->client->addr, .len = sizeof(addr),
			.buf = (u8 *)&addr,
		}, {
			.addr = sr->client->addr, .len = sizeof(data),
			.buf = (u8 *)&data, .flags = I2C_M_RD,
		},
	};
	int ret, tries = 3;

	do {
		ret = i2c_transfer(sr->client->adapter, msgs, 2);
	} while (ret != 2 && --tries);
	if (ret == 2) {
		*value = be16_to_cpu(data);
		return 0;
	}
	dev_err(&sr->client->dev, "reading %#x: error %d\n", reg, ret);
	return ret < 0 ? ret : -EIO;
}

static int sr_write_mode(struct sr_sensor *sr, const struct sr_mode *mode)
{
	const struct sr_chip *chip = sr->chip;
	u32 i;
	int ret;

	for (i = 0; i < mode->n_regs; i++) {
		u16 reg = le16_to_cpu(mode->regs[2 * i]);
		u16 value = le16_to_cpu(mode->regs[2 * i + 1]);

		if (reg == chip->delay_reg) {
			if (chip->end_value && value == chip->end_value)
				break;
			msleep(value * chip->delay_unit);
			continue;
		}
		ret = sr_write(sr, reg, value);
		if (ret)
			return ret;
	}
	return 0;
}

static void sr_power_off(struct sr_sensor *sr)
{
	int i;

	gpiod_set_value_cansleep(sr->reset, 1);
	msleep(11);
	if (sr->mclk) {
		clk_disable_unprepare(sr->mclk);
		clk_put(sr->mclk);
		sr->mclk = NULL;
	}
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sr->standby, 1);
	msleep(10);
	gpiod_set_value_cansleep(sr->core, 0);
	for (i = sr->chip->n_supplies - 1; i >= 0; i--) {
		usleep_range(3000, 4000);
		regulator_disable(sr->supplies[i].consumer);
	}
	sr->powered = false;
	sr->range_set = -1;
	sr->focus = V4L2_AUTO_FOCUS_STATUS_IDLE;
}

static int sr_power_on(struct sr_sensor *sr)
{
	const struct sr_chip *chip = sr->chip;
	struct device *dev = &sr->client->dev;
	struct clk *clk;
	int i, ret;

	for (i = 0; i < chip->n_supplies; i++) {
		ret = regulator_enable(sr->supplies[i].consumer);
		if (ret) {
			while (--i >= 0)
				regulator_disable(sr->supplies[i].consumer);
			return ret;
		}
		msleep(chip->supplies[i].delay_ms);
	}
	sr->powered = true;
	gpiod_set_value_cansleep(sr->core, 1);
	if (sr->core)
		msleep(10);
	gpiod_set_value_cansleep(sr->standby, 0);
	usleep_range(2000, 3000);

	/*
	 * The clock comes from the camera interface, which holds on to this
	 * module: a permanent reference would keep both loaded for ever.
	 */
	clk = clk_get(dev, NULL);
	if (IS_ERR(clk)) {
		ret = PTR_ERR(clk);
		goto off;
	}
	ret = clk_set_rate(clk, SR_MCLK);
	if (!ret)
		ret = clk_prepare_enable(clk);
	if (ret) {
		clk_put(clk);
		goto off;
	}
	sr->mclk = clk;
	msleep(30);
	gpiod_set_value_cansleep(sr->reset, 0);
	usleep_range(3000, 4000);

	ret = sr_write_mode(sr, &sr->modes[0]);
	if (!ret)
		return 0;
off:
	dev_err(dev, "no answer after switching on: %d\n", ret);
	sr_power_off(sr);
	return ret;
}

static int sr_s_power(struct v4l2_subdev *sd, int on)
{
	struct sr_sensor *sr = to_sr(sd);
	int ret = 0;

	mutex_lock(&sr->lock);
	if (on && !sr->powered)
		ret = sr_power_on(sr);
	else if (!on && sr->powered)
		sr_power_off(sr);
	mutex_unlock(&sr->lock);
	return ret;
}

static int sr_write_few(struct sr_sensor *sr, const u16 (*regs)[2],
			unsigned int n)
{
	int ret = 0;

	for (; !ret && n; n--, regs++)
		ret = sr_write(sr, (*regs)[0], (*regs)[1]);
	return ret;
}

/* the lens goes to one end, and what will be looked through is chosen */
static int sr_focus_range(struct sr_sensor *sr, int range)
{
	bool macro = range == V4L2_AUTO_FOCUS_RANGE_MACRO;
	u16 lens;
	int ret;

	if (sr->range_set == range)
		return 0;
	ret = sr_write(sr, SR541_PAGE, SR541_PAGE_ISP) ?:
	      sr_read(sr, macro ? ISP_LENS_NEAR : ISP_LENS_FAR, &lens);
	if (!ret) {
		const u16 regs[][2] = {
			{ SR541_PAGE, SR541_PAGE_FOCUS },
			{ FOCUS_PARAM, 0x1400 },
			{ FOCUS_COMMAND, 0x0100 },
			{ FOCUS_PARAM, (lens & 0xf000) | 0x0a00 |
				       ((lens << 4) & 0xf0) | lens >> 12 },
			{ FOCUS_COMMAND, 0x0200 },
			{ SR541_PAGE, SR541_PAGE_ISP },
			{ ISP_FOCUS_RANGE1, macro ? 0x8616 : 0x9e16 },
			{ ISP_FOCUS_RANGE2, macro ? 0x0008 : 0x0408 },
		};

		ret = sr_write_few(sr, regs, ARRAY_SIZE(regs));
	}
	sr->range_set = ret ? -1 : range;
	return ret;
}

static int sr_focus_start(struct sr_sensor *sr)
{
	bool macro = sr->range->cur.val == V4L2_AUTO_FOCUS_RANGE_MACRO;
	const u16 *w = sr->window->p_cur.p_u16;
	u16 value, param = macro ? 0x0400 : 0x0200;
	int ret;

	ret = sr_focus_range(sr, sr->range->cur.val) ?:
	      sr_write(sr, SR541_PAGE, SR541_PAGE_ISP) ?:
	      sr_write(sr, ISP_FOCUS_STATUS, 0x0080) ?:
	      sr_write(sr, SR541_PAGE, SR541_PAGE_FOCUS) ?:
	      sr_read(sr, FOCUS_HW_STATUS, &value);
	if (ret)
		return ret;
	if (value & FOCUS_HW_BUSY)
		return -EBUSY;	/* the lens is still on its way */

	if (w[2] && w[3]) {
		/* these are read by the sensor's own processor, low byte first */
		const u16 regs[][2] = {
			{ SR541_PAGE, SR541_PAGE_ISP },
			{ ISP_WINDOW_X0, swab16(w[0]) },
			{ ISP_WINDOW_X1, swab16(w[0] + w[2] - 1) },
			{ ISP_WINDOW_Y0, swab16(w[1]) },
			{ ISP_WINDOW_Y1, swab16(w[1] + w[3] - 1) },
			{ SR541_PAGE, SR541_PAGE_FOCUS },
		};

		param = 0x0600;
		ret = sr_write_few(sr, regs, ARRAY_SIZE(regs));
	}
	ret = ret ?: sr_write(sr, FOCUS_PARAM, param) ?:
		     sr_write(sr, FOCUS_COMMAND, COMMAND_START);
	if (!ret)
		sr->focus = V4L2_AUTO_FOCUS_STATUS_BUSY;
	return ret;
}

static int sr_focus_stop(struct sr_sensor *sr)
{
	if (sr->focus != V4L2_AUTO_FOCUS_STATUS_BUSY)
		return 0;
	sr->focus = V4L2_AUTO_FOCUS_STATUS_IDLE;
	return sr_write(sr, SR541_PAGE, SR541_PAGE_ISP) ?:
	       sr_write(sr, ISP_FOCUS_QUIT, 0x1000);
}

static int sr_focus_update(struct sr_sensor *sr)
{
	u16 value;
	int ret;

	if (sr->focus != V4L2_AUTO_FOCUS_STATUS_BUSY)
		return 0;
	ret = sr_write(sr, SR541_PAGE, SR541_PAGE_ISP) ?:
	      sr_read(sr, ISP_FOCUS_STATUS, &value);
	if (ret)
		return ret;
	value >>= 8;
	if (value & FOCUS_DONE)
		sr->focus = value & FOCUS_SHARP ?
			    V4L2_AUTO_FOCUS_STATUS_REACHED :
			    V4L2_AUTO_FOCUS_STATUS_FAILED;
	return 0;
}

static int sr_low_light(struct sr_sensor *sr, s32 *dark)
{
	u16 gain, limit;
	int ret;

	ret = sr_write(sr, SR541_PAGE, SR541_PAGE_ISP) ?:
	      sr_read(sr, ISP_GAIN, &gain) ?:
	      sr_read(sr, ISP_DARK_GAIN, &limit);
	if (!ret)
		*dark = gain >> 8 > (limit & 0xff);
	return ret;
}

/* sr->lock is held: it is the controls' lock, too */
static int sr_get_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sr_sensor *sr = container_of(ctrl->handler, struct sr_sensor,
					    ctrls);
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_AUTO_FOCUS_STATUS:
		ret = sr->powered ? sr_focus_update(sr) : 0;
		ctrl->val = sr->focus;
		return ret;
	case SPRD_CID_LOW_LIGHT:
		return sr->powered ? sr_low_light(sr, &ctrl->val) : 0;
	default:
		return -EINVAL;
	}
}

static int sr_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sr_sensor *sr = container_of(ctrl->handler, struct sr_sensor,
					    ctrls);
	const u16 *w = ctrl->p_new.p_u16;

	switch (ctrl->id) {
	case V4L2_CID_AUTO_FOCUS_START:
		return sr->powered ? sr_focus_start(sr) : -EIO;
	case V4L2_CID_AUTO_FOCUS_STOP:
		return sr->powered ? sr_focus_stop(sr) : 0;
	case V4L2_CID_AUTO_FOCUS_RANGE:
		return 0;		/* for the next start */
	case SPRD_CID_FOCUS_WINDOW:
		return w[0] + w[2] > 2592 || w[1] + w[3] > 1944 ? -ERANGE : 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops sr_ctrl_ops = {
	.g_volatile_ctrl	= sr_get_ctrl,
	.s_ctrl			= sr_set_ctrl,
};

static const struct v4l2_ctrl_config sr_window_ctrl = {
	.ops	= &sr_ctrl_ops,
	.id	= SPRD_CID_FOCUS_WINDOW,
	.name	= "Focus Window",
	.type	= V4L2_CTRL_TYPE_U16,
	.max	= 2592,
	.step	= 1,
	.dims	= { 4 },
};

static const struct v4l2_ctrl_config sr_low_light_ctrl = {
	.ops	= &sr_ctrl_ops,
	.id	= SPRD_CID_LOW_LIGHT,
	.name	= "Low Light",
	.type	= V4L2_CTRL_TYPE_BOOLEAN,
	.max	= 1,
	.step	= 1,
	.flags	= V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
};

static void sr_add_focus_ctrls(struct sr_sensor *sr)
{
	struct v4l2_ctrl_handler *hdl = &sr->ctrls;
	struct v4l2_ctrl *status;

	v4l2_ctrl_new_std(hdl, &sr_ctrl_ops, V4L2_CID_AUTO_FOCUS_START,
			  0, 0, 0, 0);
	v4l2_ctrl_new_std(hdl, &sr_ctrl_ops, V4L2_CID_AUTO_FOCUS_STOP,
			  0, 0, 0, 0);
	status = v4l2_ctrl_new_std(hdl, &sr_ctrl_ops,
				   V4L2_CID_AUTO_FOCUS_STATUS, 0,
				   V4L2_AUTO_FOCUS_STATUS_BUSY |
				   V4L2_AUTO_FOCUS_STATUS_REACHED |
				   V4L2_AUTO_FOCUS_STATUS_FAILED, 0, 0);
	if (status)
		status->flags |= V4L2_CTRL_FLAG_VOLATILE;
	/* normal and macro */
	sr->range = v4l2_ctrl_new_std_menu(hdl, &sr_ctrl_ops,
					   V4L2_CID_AUTO_FOCUS_RANGE,
					   V4L2_AUTO_FOCUS_RANGE_MACRO,
					   BIT(V4L2_AUTO_FOCUS_RANGE_AUTO),
					   V4L2_AUTO_FOCUS_RANGE_NORMAL);
	sr->window = v4l2_ctrl_new_custom(hdl, &sr_window_ctrl, NULL);
	v4l2_ctrl_new_custom(hdl, &sr_low_light_ctrl, NULL);
}

static int sr_s_stream(struct v4l2_subdev *sd, int on)
{
	struct sr_sensor *sr = to_sr(sd);
	const struct sr_chip *chip = sr->chip;
	int ret;

	mutex_lock(&sr->lock);
	if (!sr->powered)
		ret = -EIO;
	else if (on)
		ret = sr_write_mode(sr, &sr->modes[sr->mode]) ?:
		      sr_write_few(sr, chip->start, chip->n_start);
	else
		ret = sr_write_few(sr, chip->stop, chip->n_stop);
	mutex_unlock(&sr->lock);
	return ret;
}

static int sr_enum_mbus_code(struct v4l2_subdev *sd,
			     struct v4l2_subdev_pad_config *cfg,
			     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_UYVY8_1X16;
	return 0;
}

static int sr_enum_frame_size(struct v4l2_subdev *sd,
			      struct v4l2_subdev_pad_config *cfg,
			      struct v4l2_subdev_frame_size_enum *fse)
{
	struct sr_sensor *sr = to_sr(sd);

	if (fse->index >= sr->n_modes - 1)
		return -EINVAL;
	fse->code = MEDIA_BUS_FMT_UYVY8_1X16;
	fse->min_width = fse->max_width = sr->modes[fse->index + 1].width;
	fse->min_height = fse->max_height = sr->modes[fse->index + 1].height;
	return 0;
}

static void sr_fill_fmt(struct sr_sensor *sr, unsigned int mode,
			struct v4l2_mbus_framefmt *fmt)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = sr->modes[mode].width;
	fmt->height = sr->modes[mode].height;
	fmt->code = MEDIA_BUS_FMT_UYVY8_1X16;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_JPEG;
}

static int sr_get_fmt(struct v4l2_subdev *sd,
		      struct v4l2_subdev_pad_config *cfg,
		      struct v4l2_subdev_format *format)
{
	struct sr_sensor *sr = to_sr(sd);

	mutex_lock(&sr->lock);
	sr_fill_fmt(sr, sr->mode, &format->format);
	mutex_unlock(&sr->lock);
	return 0;
}

static s64 sr_rate(struct sr_sensor *sr, unsigned int mode)
{
	return div_u64((u64)sr->modes[mode].mbps * 1000000 * sr->chip->lanes,
		       16);
}

static int sr_set_fmt(struct v4l2_subdev *sd,
		      struct v4l2_subdev_pad_config *cfg,
		      struct v4l2_subdev_format *format)
{
	struct sr_sensor *sr = to_sr(sd);
	unsigned int i, best = 1, diff, least = UINT_MAX;
	int ret = 0;

	for (i = 1; i < sr->n_modes; i++) {
		diff = abs((int)format->format.width - sr->modes[i].width) +
		       abs((int)format->format.height - sr->modes[i].height);
		if (diff < least) {
			least = diff;
			best = i;
		}
	}
	mutex_lock(&sr->lock);
	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		sr->mode = best;
		ret = __v4l2_ctrl_s_ctrl_int64(sr->pixel_rate, sr_rate(sr, best));
	}
	sr_fill_fmt(sr, best, &format->format);
	mutex_unlock(&sr->lock);
	return ret;
}

static const struct v4l2_subdev_core_ops sr_core_ops = {
	.s_power	= sr_s_power,
	.log_status	= v4l2_ctrl_subdev_log_status,
};

static const struct v4l2_subdev_video_ops sr_video_ops = {
	.s_stream	= sr_s_stream,
};

static const struct v4l2_subdev_pad_ops sr_pad_ops = {
	.enum_mbus_code	 = sr_enum_mbus_code,
	.enum_frame_size = sr_enum_frame_size,
	.get_fmt	 = sr_get_fmt,
	.set_fmt	 = sr_set_fmt,
};

static const struct v4l2_subdev_ops sr_ops = {
	.core	= &sr_core_ops,
	.video	= &sr_video_ops,
	.pad	= &sr_pad_ops,
};

static int sr_parse_firmware(struct sr_sensor *sr)
{
	const u8 *data = sr->fw->data;
	size_t left = sr->fw->size;
	unsigned int i, n;

	if (left < 8 || memcmp(data, "YSN1", 4))
		return -EINVAL;
	n = get_unaligned_le16(data + 4);
	if (n < 2 || n > SR_MAX_MODES)
		return -EINVAL;
	data += 8;
	left -= 8;
	for (i = 0; i < n; i++) {
		struct sr_mode *mode = &sr->modes[i];

		if (left < 12)
			return -EINVAL;
		mode->width = get_unaligned_le16(data);
		mode->height = get_unaligned_le16(data + 2);
		mode->mbps = get_unaligned_le16(data + 4);
		mode->n_regs = get_unaligned_le32(data + 8);
		mode->regs = (const __le16 *)(data + 12);
		data += 12;
		left -= 12;
		if (mode->n_regs > left / 4 ||
		    !i != !(mode->width && mode->height && mode->mbps))
			return -EINVAL;
		data += mode->n_regs * 4;
		left -= mode->n_regs * 4;
	}
	sr->n_modes = n;
	return 0;
}

static int sr_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct sr_sensor *sr;
	unsigned int i;
	int ret;

	sr = devm_kzalloc(dev, sizeof(*sr), GFP_KERNEL);
	if (!sr)
		return -ENOMEM;
	sr->client = client;
	sr->chip = of_device_get_match_data(dev);
	if (!sr->chip)
		return -EINVAL;
	mutex_init(&sr->lock);
	sr->range_set = -1;

	/* off, and held in standby and reset */
	sr->core = devm_gpiod_get_optional(dev, "core", GPIOD_OUT_LOW);
	if (IS_ERR(sr->core))
		return PTR_ERR(sr->core);
	sr->standby = devm_gpiod_get(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(sr->standby))
		return PTR_ERR(sr->standby);
	sr->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sr->reset))
		return PTR_ERR(sr->reset);
	for (i = 0; i < sr->chip->n_supplies; i++)
		sr->supplies[i].supply = sr->chip->supplies[i].name;
	ret = devm_regulator_bulk_get(dev, sr->chip->n_supplies, sr->supplies);
	if (ret)
		return ret;

	ret = request_firmware(&sr->fw, sr->chip->firmware, dev);
	if (ret) {
		dev_err(dev, "%s is missing: %d\n", sr->chip->firmware, ret);
		return ret;
	}
	ret = sr_parse_firmware(sr);
	if (ret) {
		dev_err(dev, "%s makes no sense\n", sr->chip->firmware);
		goto release;
	}
	sr->mode = 1;

	v4l2_i2c_subdev_init(&sr->sd, client, &sr_ops);
	snprintf(sr->sd.name, sizeof(sr->sd.name), "%s", sr->chip->name);
	v4l2_ctrl_handler_init(&sr->ctrls, 8);
	sr->ctrls.lock = &sr->lock;
	sr->pixel_rate = v4l2_ctrl_new_std(&sr->ctrls, NULL,
					   V4L2_CID_PIXEL_RATE, 1, INT_MAX, 1,
					   sr_rate(sr, sr->mode));
	if (sr->chip->focus)
		sr_add_focus_ctrls(sr);
	sr->sd.ctrl_handler = &sr->ctrls;
	ret = sr->ctrls.error;
	if (!ret)
		ret = v4l2_async_register_subdev(&sr->sd);
	if (!ret)
		return 0;
	v4l2_ctrl_handler_free(&sr->ctrls);
release:
	release_firmware(sr->fw);
	return ret;
}

static int sr_remove(struct i2c_client *client)
{
	struct sr_sensor *sr = to_sr(i2c_get_clientdata(client));

	v4l2_async_unregister_subdev(&sr->sd);
	v4l2_ctrl_handler_free(&sr->ctrls);
	sr_s_power(&sr->sd, 0);
	release_firmware(sr->fw);
	return 0;
}

static const struct of_device_id sr_of_match[] = {
	{ .compatible = "siliconfile,sr541", .data = &sr541 },
	{ .compatible = "siliconfile,sr200pc20", .data = &sr200pc20 },
	{ }
};
MODULE_DEVICE_TABLE(of, sr_of_match);

static const struct i2c_device_id sr_ids[] = {
	{ "sr541" }, { "sr200pc20" }, { }
};
MODULE_DEVICE_TABLE(i2c, sr_ids);

static struct i2c_driver sr_driver = {
	.probe		= sr_probe,
	.remove		= sr_remove,
	.id_table	= sr_ids,
	.driver	= {
		.name			= "sr541",
		.of_match_table		= sr_of_match,
		.suppress_bind_attrs	= true,	/* a camera may be in use */
	},
};
module_i2c_driver(sr_driver);

MODULE_FIRMWARE("sr541.fw");
MODULE_FIRMWARE("sr200pc20.fw");
MODULE_DESCRIPTION("SiliconFile SR541 and SR200PC20 camera sensors");
MODULE_LICENSE("GPL v2");
