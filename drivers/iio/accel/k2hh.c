// SPDX-License-Identifier: GPL-2.0
/*
 * STMicroelectronics K2HH accelerometer
 *
 * Measures on request at +-2 g and sleeps in between.
 *
 * Registers from k2hh.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>

#define K2HH_WHO_AM_I		0x0f
#define   K2HH_CHIP_ID		0x41
#define K2HH_CTRL1		0x20
#define   CTRL1_OFF		0x0f		/* block update, all axes */
#define   CTRL1_100HZ		0x3f
#define K2HH_CTRL4		0x23
#define   CTRL4_2G		0xcc		/* filter on, address counts */
#define K2HH_OUT		0x28

#define K2HH_SCALE_NANO		598206		/* 61 ug per step in m/s^2 */

struct k2hh {
	struct i2c_client *client;
	struct mutex lock;		/* power and one measurement */
	struct iio_mount_matrix orientation;
};

static int k2hh_read_axis(struct k2hh *acc, int axis, int *val)
{
	struct i2c_client *client = acc->client;
	__le16 raw;
	int ret, off;

	mutex_lock(&acc->lock);
	ret = i2c_smbus_write_byte_data(client, K2HH_CTRL1, CTRL1_100HZ);
	if (!ret) {
		msleep(30);		/* the first samples are not settled */
		ret = i2c_smbus_read_i2c_block_data(client, K2HH_OUT + axis * 2,
						    sizeof(raw), (u8 *)&raw);
		if (ret >= 0)
			ret = ret == sizeof(raw) ? 0 : -EIO;
	}
	off = i2c_smbus_write_byte_data(client, K2HH_CTRL1, CTRL1_OFF);
	mutex_unlock(&acc->lock);

	if (!ret)
		*val = (s16)le16_to_cpu(raw);
	return ret ?: off;
}

static int k2hh_read_raw(struct iio_dev *indio_dev,
			 struct iio_chan_spec const *chan, int *val, int *val2,
			 long mask)
{
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = k2hh_read_axis(iio_priv(indio_dev), chan->scan_index,
				     val);
		return ret ?: IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = K2HH_SCALE_NANO;
		return IIO_VAL_INT_PLUS_NANO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info k2hh_info = {
	.read_raw = k2hh_read_raw,
};

static const struct iio_mount_matrix *
k2hh_get_mount_matrix(const struct iio_dev *indio_dev,
		      const struct iio_chan_spec *chan)
{
	struct k2hh *acc = iio_priv(indio_dev);

	return &acc->orientation;
}

static const struct iio_chan_spec_ext_info k2hh_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, k2hh_get_mount_matrix),
	{ }
};

#define K2HH_CHANNEL(_axis, _n) {					\
	.type				= IIO_ACCEL,			\
	.modified			= 1,				\
	.channel2			= IIO_MOD_##_axis,		\
	.scan_index			= _n,				\
	.info_mask_separate		= BIT(IIO_CHAN_INFO_RAW),	\
	.info_mask_shared_by_type	= BIT(IIO_CHAN_INFO_SCALE),	\
	.ext_info			= k2hh_ext_info,		\
}

static const struct iio_chan_spec k2hh_channels[] = {
	K2HH_CHANNEL(X, 0), K2HH_CHANNEL(Y, 1), K2HH_CHANNEL(Z, 2),
};

static int k2hh_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct k2hh *acc;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*acc));
	if (!indio_dev)
		return -ENOMEM;
	acc = iio_priv(indio_dev);
	acc->client = client;
	mutex_init(&acc->lock);

	ret = i2c_smbus_read_byte_data(client, K2HH_WHO_AM_I);
	if (ret < 0)
		return ret;
	if (ret != K2HH_CHIP_ID) {
		dev_err(dev, "unexpected chip ID %#x\n", ret);
		return -ENODEV;
	}
	ret = i2c_smbus_write_byte_data(client, K2HH_CTRL1, CTRL1_OFF);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, K2HH_CTRL4, CTRL4_2G);
	if (!ret)
		ret = of_iio_read_mount_matrix(dev, "mount-matrix",
					       &acc->orientation);
	if (ret)
		return ret;

	indio_dev->dev.parent = dev;
	indio_dev->name = "k2hh";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &k2hh_info;
	indio_dev->channels = k2hh_channels;
	indio_dev->num_channels = ARRAY_SIZE(k2hh_channels);
	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id k2hh_of_match[] = {
	{ .compatible = "st,k2hh" },
	{ }
};
MODULE_DEVICE_TABLE(of, k2hh_of_match);

static const struct i2c_device_id k2hh_id[] = {
	{ "k2hh" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, k2hh_id);

static struct i2c_driver k2hh_driver = {
	.probe		= k2hh_probe,
	.id_table	= k2hh_id,
	.driver		= {
		.name		= "k2hh",
		.of_match_table	= k2hh_of_match,
	},
};
module_i2c_driver(k2hh_driver);

MODULE_DESCRIPTION("STMicroelectronics K2HH accelerometer");
MODULE_LICENSE("GPL v2");
