// SPDX-License-Identifier: GPL-2.0
/*
 * Kinetic KTD2801 backlight driver, "ExpressWire" control
 *
 * The chip is set through one GPIO: a bit is a low and a high phase, and
 * whichever is longer gives its value.  Timing and brightness curve follow
 * ktd2801_bl.c of the vendor 3.10 kernel.
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/fb.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

/* microseconds */
#define EW_DELAY		150
#define EW_DETECT		270
#define EW_START		5
#define EW_SHORT		5
#define EW_LONG			20
#define EW_END_LOW		10
#define EW_END_HIGH		350

#define KTD2801_MAX_POINTS	8

struct ktd2801 {
	struct gpio_desc *ctrl;
	spinlock_t lock;		/* one byte must not be interrupted */
	bool on;
	int points;
	u32 curve[KTD2801_MAX_POINTS][2];	/* brightness, chip level */
};

static u8 ktd2801_level(struct ktd2801 *ktd, u32 brightness)
{
	u32 (*c)[2] = ktd->curve;
	int i;

	if (!brightness)
		return 0;
	for (i = 1; i < ktd->points - 1; i++)
		if (brightness <= c[i][0])
			break;
	if (i == 1)			/* no dimmer than the first step */
		return c[1][1];
	return c[i - 1][1] + (brightness - c[i - 1][0]) *
	       (c[i][1] - c[i - 1][1]) / (c[i][0] - c[i - 1][0]);
}

static void ktd2801_send(struct ktd2801 *ktd, u8 level)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&ktd->lock, flags);
	if (!ktd->on) {
		gpiod_set_value(ktd->ctrl, 1);
		udelay(EW_DELAY);
		gpiod_set_value(ktd->ctrl, 0);
		udelay(EW_DETECT);
	}

	gpiod_set_value(ktd->ctrl, 1);
	udelay(EW_START);
	for (i = 7; i >= 0; i--) {
		bool one = level & BIT(i);

		gpiod_set_value(ktd->ctrl, 0);
		udelay(one ? EW_SHORT : EW_LONG);
		gpiod_set_value(ktd->ctrl, 1);
		udelay(one ? EW_LONG : EW_SHORT);
	}
	gpiod_set_value(ktd->ctrl, 0);
	udelay(EW_END_LOW);
	gpiod_set_value(ktd->ctrl, 1);
	spin_unlock_irqrestore(&ktd->lock, flags);
	udelay(EW_END_HIGH);
}

static int ktd2801_update_status(struct backlight_device *bl)
{
	struct ktd2801 *ktd = bl_get_data(bl);
	u32 brightness = bl->props.brightness;
	u8 level;

	if (bl->props.power != FB_BLANK_UNBLANK ||
	    bl->props.fb_blank != FB_BLANK_UNBLANK ||
	    bl->props.state & (BL_CORE_SUSPENDED | BL_CORE_FBBLANK))
		brightness = 0;

	level = ktd2801_level(ktd, brightness);
	if (level) {
		ktd2801_send(ktd, level);
		ktd->on = true;
	} else {
		gpiod_set_value(ktd->ctrl, 0);
		ktd->on = false;
	}
	return 0;
}

static const struct backlight_ops ktd2801_ops = {
	.options	= BL_CORE_SUSPENDRESUME,
	.update_status	= ktd2801_update_status,
};

static int ktd2801_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct backlight_properties props = { .type = BACKLIGHT_RAW };
	struct backlight_device *bl;
	const char *name = "panel";
	struct ktd2801 *ktd;
	int n, i, ret;

	ktd = devm_kzalloc(dev, sizeof(*ktd), GFP_KERNEL);
	if (!ktd)
		return -ENOMEM;
	spin_lock_init(&ktd->lock);

	n = of_property_count_u32_elems(dev->of_node, "kinetic,curve");
	if (n < 6 || n > 2 * KTD2801_MAX_POINTS || n % 2)
		return -EINVAL;
	ktd->points = n / 2;
	ret = of_property_read_u32_array(dev->of_node, "kinetic,curve",
					 &ktd->curve[0][0], n);
	if (ret)
		return ret;
	for (i = 1; i < ktd->points; i++)
		if (ktd->curve[i][0] <= ktd->curve[i - 1][0] ||
		    ktd->curve[i][1] > 255)
			return -EINVAL;

	/* the boot loader leaves the backlight on; do not make it blink */
	ktd->ctrl = devm_gpiod_get(dev, "ctrl", GPIOD_OUT_HIGH);
	if (IS_ERR(ktd->ctrl))
		return PTR_ERR(ktd->ctrl);
	ktd->on = true;

	props.max_brightness = ktd->curve[ktd->points - 1][0];
	props.brightness = props.max_brightness / 2;
	of_property_read_u32(dev->of_node, "default-brightness-level",
			     &props.brightness);
	of_property_read_string(dev->of_node, "label", &name);

	bl = devm_backlight_device_register(dev, name, dev, ktd, &ktd2801_ops,
					    &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);
	return backlight_update_status(bl);
}

static const struct of_device_id ktd2801_of_match[] = {
	{ .compatible = "kinetic,ktd2801" },
	{ }
};
MODULE_DEVICE_TABLE(of, ktd2801_of_match);

static struct platform_driver ktd2801_driver = {
	.probe	= ktd2801_probe,
	.driver	= {
		.name		= "ktd2801-backlight",
		.of_match_table	= ktd2801_of_match,
	},
};
module_platform_driver(ktd2801_driver);

MODULE_DESCRIPTION("Kinetic KTD2801 backlight");
MODULE_LICENSE("GPL v2");
