// SPDX-License-Identifier: GPL-2.0
/*
 * Vibration motor on the Spreadtrum SC2723
 *
 * Offered as the LED "vibrator" with the files Android expects next to it:
 * write milliseconds to "duration", then 1 to "activate".  Android first writes
 * 1 to "state", as with the transient trigger; the motor only knows on and off.
 *
 * Registers from sprd_vibrator_2723.c of the vendor 3.10 kernel.
 */
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define SC2723_RTC_CLK_EN	0x808
#define   RTC_CLK_EN_VIBR	BIT(5)
#define SC2723_VIBR_CTRL0	0x8f8
#define   VIBR_SLEEP_OFF	BIT(9)
#define   VIBR_OFF		BIT(8)
#define   VIBR_VOLTAGE		0xff		/* 1.2 V + 10 mV steps */

#define VIBR_MIN_UV		1200000
#define VIBR_MAX_UV		3300000
#define VIBR_MAX_MS		10000		/* a stuck caller must not win */

struct sc2723_vibrator {
	struct led_classdev led;
	struct regmap *map;
	struct delayed_work stop;
	unsigned int duration;
};

static int sc2723_vibrator_set(struct led_classdev *led,
			       enum led_brightness on)
{
	struct sc2723_vibrator *vib = container_of(led, struct sc2723_vibrator,
						   led);

	return regmap_update_bits(vib->map, SC2723_VIBR_CTRL0,
				  VIBR_OFF | VIBR_SLEEP_OFF,
				  on ? 0 : VIBR_OFF | VIBR_SLEEP_OFF);
}

static void sc2723_vibrator_stop(struct work_struct *work)
{
	struct sc2723_vibrator *vib = container_of(work, struct sc2723_vibrator,
						   stop.work);

	led_set_brightness_sync(&vib->led, LED_OFF);
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct sc2723_vibrator *vib = dev_get_drvdata(dev->parent);

	return sprintf(buf, "%u\n", vib->duration);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t size)
{
	struct sc2723_vibrator *vib = dev_get_drvdata(dev->parent);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret)
		return ret;
	vib->duration = min_t(unsigned int, ms, VIBR_MAX_MS);
	return size;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct sc2723_vibrator *vib = dev_get_drvdata(dev->parent);

	return sprintf(buf, "%d\n", vib->led.brightness != LED_OFF);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t size)
{
	struct sc2723_vibrator *vib = dev_get_drvdata(dev->parent);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	cancel_delayed_work_sync(&vib->stop);
	on = on && vib->duration;
	ret = led_set_brightness_sync(&vib->led, on ? LED_ON : LED_OFF);
	if (on)
		schedule_delayed_work(&vib->stop,
				      msecs_to_jiffies(vib->duration));
	return ret ?: size;
}
static DEVICE_ATTR_RW(activate);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	return sprintf(buf, "1\n");
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t size)
{
	bool on;
	int ret = kstrtobool(buf, &on);

	if (ret)
		return ret;
	return on ? size : -EINVAL;
}
static DEVICE_ATTR_RW(state);

static struct attribute *sc2723_vibrator_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_duration.attr,
	&dev_attr_activate.attr,
	NULL
};
ATTRIBUTE_GROUPS(sc2723_vibrator);

static int sc2723_vibrator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc2723_vibrator *vib;
	u32 uv;
	int ret;

	vib = devm_kzalloc(dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;
	platform_set_drvdata(pdev, vib);
	INIT_DELAYED_WORK(&vib->stop, sc2723_vibrator_stop);

	vib->map = dev_get_regmap(dev->parent, NULL);
	if (!vib->map)
		return -ENODEV;
	ret = of_property_read_u32(dev->of_node, "voltage-microvolt", &uv);
	if (ret)
		return ret;
	uv = clamp_t(u32, uv, VIBR_MIN_UV, VIBR_MAX_UV);

	ret = regmap_update_bits(vib->map, SC2723_RTC_CLK_EN, RTC_CLK_EN_VIBR,
				 RTC_CLK_EN_VIBR);
	if (!ret)
		ret = regmap_update_bits(vib->map, SC2723_VIBR_CTRL0,
				VIBR_OFF | VIBR_SLEEP_OFF | VIBR_VOLTAGE,
				VIBR_OFF | VIBR_SLEEP_OFF |
				(uv - VIBR_MIN_UV) / 10000);
	if (ret)
		return ret;

	vib->led.name = "vibrator";
	vib->led.max_brightness = LED_ON;
	vib->led.brightness_set_blocking = sc2723_vibrator_set;
	vib->led.groups = sc2723_vibrator_groups;
	return led_classdev_register(dev, &vib->led);
}

static int sc2723_vibrator_remove(struct platform_device *pdev)
{
	struct sc2723_vibrator *vib = platform_get_drvdata(pdev);

	led_classdev_unregister(&vib->led);
	cancel_delayed_work_sync(&vib->stop);
	return sc2723_vibrator_set(&vib->led, LED_OFF);
}

static void sc2723_vibrator_shutdown(struct platform_device *pdev)
{
	struct sc2723_vibrator *vib = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&vib->stop);
	sc2723_vibrator_set(&vib->led, LED_OFF);
}

static const struct of_device_id sc2723_vibrator_of_match[] = {
	{ .compatible = "sprd,sc2723-vibrator" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_vibrator_of_match);

static struct platform_driver sc2723_vibrator_driver = {
	.probe		= sc2723_vibrator_probe,
	.remove		= sc2723_vibrator_remove,
	.shutdown	= sc2723_vibrator_shutdown,
	.driver		= {
		.name		= "sc2723-vibrator",
		.of_match_table	= sc2723_vibrator_of_match,
	},
};
module_platform_driver(sc2723_vibrator_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 vibration motor");
MODULE_LICENSE("GPL v2");
