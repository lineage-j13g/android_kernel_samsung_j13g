// SPDX-License-Identifier: GPL-2.0
/*
 * Capella CM36672P proximity sensor
 *
 * Measures on request; the infrared LED and the chip are off in between.
 * A higher value means something is nearer.
 *
 * Registers from cm36672p.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#define CM36672P_CONF1		0x03
#define   CONF1_ON		0x0320
#define   CONF1_OFF		0x0001
#define CM36672P_CONF3		0x04
#define   CONF3_VALUE		0x4200
#define CM36672P_CANCEL		0x05
#define CM36672P_DATA		0x08

struct cm36672p {
	struct i2c_client *client;
	struct mutex lock;		/* power and one measurement */
	struct regulator_bulk_data supplies[2];
};

static int cm36672p_measure(struct cm36672p *ps, int *val)
{
	struct i2c_client *client = ps->client;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ps->supplies), ps->supplies);
	if (ret)
		return ret;
	msleep(20);

	ret = i2c_smbus_write_word_data(client, CM36672P_CONF3, CONF3_VALUE);
	if (!ret)
		ret = i2c_smbus_write_word_data(client, CM36672P_CANCEL, 0);
	if (!ret)
		ret = i2c_smbus_write_word_data(client, CM36672P_CONF1,
						CONF1_ON);
	if (!ret) {
		msleep(50);
		ret = i2c_smbus_read_word_data(client, CM36672P_DATA);
	}
	i2c_smbus_write_word_data(client, CM36672P_CONF1, CONF1_OFF);
	regulator_bulk_disable(ARRAY_SIZE(ps->supplies), ps->supplies);
	if (ret < 0)
		return ret;
	*val = ret;
	return 0;
}

static int cm36672p_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan, int *val,
			     int *val2, long mask)
{
	struct cm36672p *ps = iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&ps->lock);
	ret = cm36672p_measure(ps, val);
	mutex_unlock(&ps->lock);
	return ret ?: IIO_VAL_INT;
}

static const struct iio_info cm36672p_info = {
	.read_raw = cm36672p_read_raw,
};

static const struct iio_chan_spec cm36672p_channels[] = {
	{
		.type			= IIO_PROXIMITY,
		.info_mask_separate	= BIT(IIO_CHAN_INFO_RAW),
	},
};

static int cm36672p_probe(struct i2c_client *client,
			  const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct cm36672p *ps;
	int ret, val;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*ps));
	if (!indio_dev)
		return -ENOMEM;
	ps = iio_priv(indio_dev);
	ps->client = client;
	mutex_init(&ps->lock);
	ps->supplies[0].supply = "vdd";
	ps->supplies[1].supply = "led";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ps->supplies),
				      ps->supplies);
	if (ret)
		return ret;

	ret = cm36672p_measure(ps, &val);
	if (ret) {
		dev_err(dev, "no answer: %d\n", ret);
		return ret;
	}

	indio_dev->dev.parent = dev;
	indio_dev->name = "cm36672p";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &cm36672p_info;
	indio_dev->channels = cm36672p_channels;
	indio_dev->num_channels = ARRAY_SIZE(cm36672p_channels);
	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id cm36672p_of_match[] = {
	{ .compatible = "capella,cm36672p" },
	{ }
};
MODULE_DEVICE_TABLE(of, cm36672p_of_match);

static const struct i2c_device_id cm36672p_id[] = {
	{ "cm36672p" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cm36672p_id);

static struct i2c_driver cm36672p_driver = {
	.probe		= cm36672p_probe,
	.id_table	= cm36672p_id,
	.driver		= {
		.name		= "cm36672p",
		.of_match_table	= cm36672p_of_match,
	},
};
module_i2c_driver(cm36672p_driver);

MODULE_DESCRIPTION("Capella CM36672P proximity sensor");
MODULE_LICENSE("GPL v2");
