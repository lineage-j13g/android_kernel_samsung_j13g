// SPDX-License-Identifier: GPL-2.0
/*
 * SiliconMitus SM5504 cable detector
 *
 * Tells a computer from a wall charger.  The chip also switches the USB data
 * lines, which it does by itself: this driver leaves those settings alone.
 *
 * Registers from sm5504.c of the vendor 3.10 kernel.
 */
#include <linux/extcon-provider.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/workqueue.h>

#define SM5504_CHIP_ID		0x01
#define SM5504_CONTROL		0x02
#define   CONTROL_INT_OFF	BIT(0)
#define SM5504_INT1		0x03		/* cleared by reading */
#define SM5504_INT2		0x04
#define SM5504_INTMASK1		0x05
#define   INTMASK1_VALUE	0x20
#define SM5504_INTMASK2		0x06
#define   INTMASK2_VALUE	0x24
#define SM5504_DEVICE1		0x0a
#define   DEVICE1_COMPUTER	BIT(2)
#define   DEVICE1_CDP		BIT(5)
#define   DEVICE1_DCP		BIT(6)

#define SM5504_SETTLE		(HZ / 2)

struct sm5504 {
	struct i2c_client *client;
	struct extcon_dev *edev;
	struct delayed_work work;
};

static const unsigned int sm5504_cables[] = {
	EXTCON_USB,
	EXTCON_CHG_USB_SDP,
	EXTCON_CHG_USB_CDP,
	EXTCON_CHG_USB_DCP,
	EXTCON_NONE,
};

static void sm5504_work(struct work_struct *work)
{
	struct sm5504 *muic = container_of(work, struct sm5504, work.work);
	int type = i2c_smbus_read_byte_data(muic->client, SM5504_DEVICE1);

	if (type < 0) {
		dev_err_ratelimited(&muic->client->dev, "no answer: %d\n",
				    type);
		type = 0;		/* the lowest limit applies */
	}
	extcon_set_state_sync(muic->edev, EXTCON_CHG_USB_SDP,
			      type & DEVICE1_COMPUTER);
	extcon_set_state_sync(muic->edev, EXTCON_CHG_USB_CDP,
			      type & DEVICE1_CDP);
	extcon_set_state_sync(muic->edev, EXTCON_CHG_USB_DCP,
			      type & DEVICE1_DCP);
	extcon_set_state_sync(muic->edev, EXTCON_USB,
			      type & (DEVICE1_COMPUTER | DEVICE1_CDP));
}

static irqreturn_t sm5504_interrupt(int irq, void *data)
{
	struct sm5504 *muic = data;
	int int1 = i2c_smbus_read_byte_data(muic->client, SM5504_INT1);
	int int2 = i2c_smbus_read_byte_data(muic->client, SM5504_INT2);

	/* detection goes on for a while after the first sign of a cable */
	mod_delayed_work(system_wq, &muic->work, SM5504_SETTLE);
	return int1 > 0 || int2 > 0 ? IRQ_HANDLED : IRQ_NONE;
}

static void sm5504_stop(void *data)
{
	struct sm5504 *muic = data;

	cancel_delayed_work_sync(&muic->work);
}

static int sm5504_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct sm5504 *muic;
	int ret, control;

	muic = devm_kzalloc(dev, sizeof(*muic), GFP_KERNEL);
	if (!muic)
		return -ENOMEM;
	muic->client = client;
	i2c_set_clientdata(client, muic);
	INIT_DELAYED_WORK(&muic->work, sm5504_work);

	ret = i2c_smbus_read_byte_data(client, SM5504_CHIP_ID);
	if (ret < 0)
		return ret;
	dev_info(dev, "chip ID %#x\n", ret);

	muic->edev = devm_extcon_dev_allocate(dev, sm5504_cables);
	if (IS_ERR(muic->edev))
		return PTR_ERR(muic->edev);
	ret = devm_extcon_dev_register(dev, muic->edev);
	if (ret)
		return ret;
	ret = devm_add_action(dev, sm5504_stop, muic);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client, SM5504_INTMASK1,
					INTMASK1_VALUE);
	if (!ret)
		ret = i2c_smbus_write_byte_data(client, SM5504_INTMASK2,
						INTMASK2_VALUE);
	if (ret)
		return ret;
	i2c_smbus_read_byte_data(client, SM5504_INT1);
	i2c_smbus_read_byte_data(client, SM5504_INT2);

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					sm5504_interrupt,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"sm5504", muic);
	if (ret)
		return ret;

	control = i2c_smbus_read_byte_data(client, SM5504_CONTROL);
	if (control < 0)
		return control;
	ret = i2c_smbus_write_byte_data(client, SM5504_CONTROL,
					control & ~CONTROL_INT_OFF);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);
	schedule_delayed_work(&muic->work, 0);
	return 0;
}

/* a charger must be noticed at once, asleep or not */
static int __maybe_unused sm5504_suspend(struct device *dev)
{
	struct sm5504 *muic = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&muic->work);
	if (device_may_wakeup(dev))
		enable_irq_wake(muic->client->irq);
	return 0;
}

static int __maybe_unused sm5504_resume(struct device *dev)
{
	struct sm5504 *muic = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(muic->client->irq);
	/* look again: an edge may have been missed */
	schedule_delayed_work(&muic->work, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(sm5504_pm_ops, sm5504_suspend, sm5504_resume);

static const struct of_device_id sm5504_of_match[] = {
	{ .compatible = "siliconmitus,sm5504" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5504_of_match);

static const struct i2c_device_id sm5504_id[] = {
	{ "sm5504" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5504_id);

static struct i2c_driver sm5504_driver = {
	.probe		= sm5504_probe,
	.id_table	= sm5504_id,
	.driver		= {
		.name		= "sm5504",
		.of_match_table	= sm5504_of_match,
		.pm		= &sm5504_pm_ops,
	},
};
module_i2c_driver(sm5504_driver);

MODULE_DESCRIPTION("SiliconMitus SM5504 cable detector");
MODULE_LICENSE("GPL v2");
