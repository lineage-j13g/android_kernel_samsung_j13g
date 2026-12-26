// SPDX-License-Identifier: GPL-2.0
/*
 * Power for the Broadcom BCM47520 GPS receiver on Samsung phones
 *
 * The receiver hangs on a UART and speaks a protocol of its own, which only
 * Broadcom's daemon knows.  The daemon finds the switch at
 * /sys/class/sec/gps/GPS_PWR_EN/value, where Samsung's kernels have it.
 *
 * The I/O supply stays on as long as the driver is there, as in the vendor
 * kernel: without it the UART would feed the switched-off receiver through its
 * pins.
 *
 * From sec_gps_bcm47520.c of the vendor 3.10 kernel.
 */
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

struct samsung_gps {
	struct gpio_desc *enable;
	struct regulator *vddio;
	struct clk *clk;
	struct class *class;
	struct device *dev;
	struct mutex lock;	/* on */
	bool on;
};

static int samsung_gps_set(struct samsung_gps *gps, bool on)
{
	int ret = 0;

	mutex_lock(&gps->lock);
	if (on != gps->on) {
		if (on)
			ret = clk_prepare_enable(gps->clk);
		if (!ret) {
			gpiod_set_value_cansleep(gps->enable, on);
			gps->on = on;
			if (!on)
				clk_disable_unprepare(gps->clk);
		}
	}
	mutex_unlock(&gps->lock);
	return ret;
}

static ssize_t value_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct samsung_gps *gps = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", gps->on);
}

static ssize_t value_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct samsung_gps *gps = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (!ret)
		ret = samsung_gps_set(gps, on);
	return ret ?: count;
}
static DEVICE_ATTR_RW(value);

static struct attribute *samsung_gps_attrs[] = {
	&dev_attr_value.attr,
	NULL
};

static const struct attribute_group samsung_gps_group = {
	.name	= "GPS_PWR_EN",
	.attrs	= samsung_gps_attrs,
};

static const struct attribute_group *samsung_gps_groups[] = {
	&samsung_gps_group,
	NULL
};

static int samsung_gps_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct samsung_gps *gps;
	int ret;

	gps = devm_kzalloc(dev, sizeof(*gps), GFP_KERNEL);
	if (!gps)
		return -ENOMEM;
	mutex_init(&gps->lock);
	platform_set_drvdata(pdev, gps);

	gps->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(gps->enable))
		return PTR_ERR(gps->enable);
	gps->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(gps->clk))
		return PTR_ERR(gps->clk);
	gps->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(gps->vddio))
		return PTR_ERR(gps->vddio);
	ret = regulator_enable(gps->vddio);
	if (ret)
		return ret;

	gps->class = class_create(THIS_MODULE, "sec");
	if (IS_ERR(gps->class)) {
		ret = PTR_ERR(gps->class);
		goto err_vdd;
	}
	gps->dev = device_create_with_groups(gps->class, dev, 0, gps,
					     samsung_gps_groups, "gps");
	if (IS_ERR(gps->dev)) {
		ret = PTR_ERR(gps->dev);
		goto err_class;
	}
	return 0;

err_class:
	class_destroy(gps->class);
err_vdd:
	regulator_disable(gps->vddio);
	return ret;
}

static int samsung_gps_remove(struct platform_device *pdev)
{
	struct samsung_gps *gps = platform_get_drvdata(pdev);

	device_unregister(gps->dev);
	class_destroy(gps->class);
	samsung_gps_set(gps, false);
	regulator_disable(gps->vddio);
	return 0;
}

static const struct of_device_id samsung_gps_of_match[] = {
	{ .compatible = "samsung,sprd-gps-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, samsung_gps_of_match);

static struct platform_driver samsung_gps_driver = {
	.probe	= samsung_gps_probe,
	.remove	= samsung_gps_remove,
	.driver	= {
		.name		= "samsung-gps-power",
		.of_match_table	= samsung_gps_of_match,
	},
};
module_platform_driver(samsung_gps_driver);

MODULE_DESCRIPTION("GPS power switch of Samsung phones on Spreadtrum chips");
MODULE_LICENSE("GPL v2");
