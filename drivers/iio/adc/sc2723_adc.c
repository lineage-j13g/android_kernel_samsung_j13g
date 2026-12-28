// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SC2723 auxiliary ADC
 *
 * The converter resembles the one sc27xx_adc.c drives, but its clock gates
 * sit elsewhere and the modem uses it too, under a hardware spinlock.
 * Sequence from adc.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/hwspinlock.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define ADC_CTL			0x00
#define   ADC_EN		BIT(0)
#define   ADC_RUN		BIT(1)
#define   ADC_12BIT		BIT(2)
#define ADC_CH_CFG		0x04		/* channel in bits 0-4 */
#define   ADC_BIG_SCALE		BIT(5)
#define ADC_DATA		0x4c
#define ADC_INT_EN		0x50
#define ADC_INT_CLR		0x54
#define ADC_INT_RAW		0x5c

#define SC2723_MODULE_EN	0x800
#define   MODULE_EN_ADC		BIT(6)
#define SC2723_CLK_EN		0x804
#define   CLK_EN_AUXADC		(BIT(8) | BIT(9))
#define SC2723_XTL_WAIT_CTRL	0x8e8
#define   XTL_EN		BIT(8)

#define ADC_LOCK_TIMEOUT_MS	100

struct sc2723_adc {
	struct regmap *map;
	struct hwspinlock *lock;
	struct mutex mutex;
	u32 base;
};

static int sc2723_adc_convert(struct sc2723_adc *adc, u32 config, int *val)
{
	unsigned int raw = 0;
	int ret, i;

	mutex_lock(&adc->mutex);
	ret = hwspin_lock_timeout(adc->lock, ADC_LOCK_TIMEOUT_MS);
	if (ret)
		goto out;

	ret = regmap_write(adc->map, adc->base + ADC_CH_CFG, config);
	if (!ret)
		ret = regmap_write(adc->map, adc->base + ADC_CTL, 0);
	if (!ret)
		ret = regmap_write(adc->map, adc->base + ADC_INT_CLR, 1);
	if (!ret)
		ret = regmap_write(adc->map, adc->base + ADC_CTL,
				   ADC_EN | ADC_12BIT | ADC_RUN);

	for (i = 0; i < 20 && !ret; i++) {
		ret = regmap_read(adc->map, adc->base + ADC_INT_RAW, &raw);
		if (raw & 1)
			break;
		udelay(50);
	}
	if (!ret && !(raw & 1))
		ret = -ETIMEDOUT;
	if (!ret)
		ret = regmap_read(adc->map, adc->base + ADC_DATA, val);
	*val &= 0xfff;

	regmap_write(adc->map, adc->base + ADC_CTL, 0);
	hwspin_unlock(adc->lock);
out:
	mutex_unlock(&adc->mutex);
	return ret;
}

static int sc2723_adc_read_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int *val, int *val2, long mask)
{
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	*val = 0;
	ret = sc2723_adc_convert(iio_priv(indio_dev), chan->address, val);
	return ret ?: IIO_VAL_INT;
}

static const struct iio_info sc2723_adc_info = {
	.read_raw = sc2723_adc_read_raw,
};

#define SC2723_CHANNEL(_n, _config) {				\
	.type			= IIO_VOLTAGE,			\
	.indexed		= 1,				\
	.channel		= _n,				\
	.address		= _config,			\
	.info_mask_separate	= BIT(IIO_CHAN_INFO_RAW),	\
}

/*
 * 0 battery detection, 1 battery, 2 crystal, 3 board temperature,
 * 4 headset microphone, which the codec has to connect
 */
static const struct iio_chan_spec sc2723_adc_channels[] = {
	SC2723_CHANNEL(0, 0), SC2723_CHANNEL(1, 1),
	SC2723_CHANNEL(2, 2), SC2723_CHANNEL(3, 3),
	SC2723_CHANNEL(4, 20 | ADC_BIG_SCALE),
};

static int sc2723_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct sc2723_adc *adc;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;
	adc = iio_priv(indio_dev);
	mutex_init(&adc->mutex);

	adc->map = dev_get_regmap(dev->parent, NULL);
	if (!adc->map)
		return -ENODEV;
	ret = of_property_read_u32(dev->of_node, "reg", &adc->base);
	if (ret)
		return ret;

	ret = of_hwspin_lock_get_id(dev->of_node, 0);
	if (ret < 0)
		return ret;
	adc->lock = devm_hwspin_lock_request_specific(dev, ret);
	if (!adc->lock)
		return -ENXIO;

	ret = regmap_update_bits(adc->map, SC2723_MODULE_EN, MODULE_EN_ADC,
				 MODULE_EN_ADC);
	if (!ret)
		ret = regmap_update_bits(adc->map, SC2723_CLK_EN,
					 CLK_EN_AUXADC, CLK_EN_AUXADC);
	if (!ret)
		ret = regmap_update_bits(adc->map, SC2723_XTL_WAIT_CTRL,
					 XTL_EN, XTL_EN);
	if (!ret)
		ret = regmap_write(adc->map, adc->base + ADC_INT_EN, 0);
	if (ret)
		return ret;

	indio_dev->dev.parent = dev;
	indio_dev->name = "sc2723-adc";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &sc2723_adc_info;
	indio_dev->channels = sc2723_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(sc2723_adc_channels);
	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id sc2723_adc_of_match[] = {
	{ .compatible = "sprd,sc2723-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc2723_adc_of_match);

static struct platform_driver sc2723_adc_driver = {
	.probe	= sc2723_adc_probe,
	.driver	= {
		.name		= "sc2723-adc",
		.of_match_table	= sc2723_adc_of_match,
	},
};
module_platform_driver(sc2723_adc_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 ADC");
MODULE_LICENSE("GPL v2");
