// SPDX-License-Identifier: GPL-2.0
/*
 * Zinitix BT432 capacitive touchscreen
 *
 * Register use and timing follow bt432_ts.c of the vendor 3.10 kernel.
 * This driver never writes the controller's flash: the firmware on the
 * phone is used as found, and a bad one is only reported.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <asm/unaligned.h>

/* commands: a register number without data */
#define BT432_CMD_SW_RESET	0x0000
#define BT432_CMD_CLEAR_INT	0x0003
#define BT432_CMD_VENDOR_CLEAR	0xc004

#define BT432_TOUCH_MODE	0x0010
#define BT432_CHIP_REVISION	0x0011
#define BT432_FW_VERSION	0x0012
#define BT432_DATA_VERSION	0x0013
#define BT432_FINGER_NUM	0x0015
#define BT432_EEPROM_INFO	0x0018
#define   EEPROM_NOT_CALIBRATED	BIT(0)
#define BT432_INITIAL_MODE	0x0019
#define BT432_POINT_STATUS	0x0080
#define   STATUS_CNT_CHANGE	BIT(0)
#define   STATUS_DOWN		BIT(1)
#define   STATUS_MOVE		BIT(2)
#define   STATUS_UP		BIT(3)
#define   STATUS_MUST_BE_ZERO	BIT(13)
#define   STATUS_BUTTON		BIT(15)
#define BT432_BUTTON_STATUS	0x00aa
#define BT432_BUTTON_NUM	0x00b0
#define BT432_X_RESOLUTION	0x00c0
#define BT432_Y_RESOLUTION	0x00c1
#define BT432_INT_ENABLE	0x00f0
#define BT432_IDLE_INT_INTERVAL	0x00f1	/* in scans, 100 per second */
#define BT432_FW_MINOR		0x0121
#define BT432_FW_CHECKSUM	0x012c
#define   FW_CHECKSUM_OK	0x55aa
#define BT432_VENDOR_ENABLE	0xc000
#define BT432_VENDOR_START	0xc001
#define BT432_VENDOR_NVM_INIT	0xc002
#define BT432_VENDOR_CHIP_CODE	0xcc00

#define BT432_MAX_FINGERS	2
#define BT432_MAX_BUTTONS	8

#define FINGER_EXISTS		BIT(0)

/* the controller interrupts once a second when idle; silence means trouble */
#define BT432_WATCHDOG		(3 * HZ)

struct bt432_finger {
	__le16 x;
	__le16 y;
	u8 width;
	u8 state;
} __packed;

struct bt432_report {
	__le16 status;
	u8 count;
	u8 timestamp;
	struct bt432_finger finger[BT432_MAX_FINGERS];
} __packed;

struct bt432 {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *vdd;
	struct touchscreen_properties prop;
	struct delayed_work watchdog;
	struct mutex lock;		/* power state against the watchdog */
	bool running;
	u32 keys[BT432_MAX_BUTTONS];
	int num_keys;
};

/* The controller needs a STOP between register number and data. */
static int bt432_read(struct bt432 *ts, u16 reg, void *buf, int len)
{
	__le16 addr = cpu_to_le16(reg);
	int ret;

	ret = i2c_master_send(ts->client, (char *)&addr, sizeof(addr));
	if (ret >= 0) {
		udelay(50);
		ret = i2c_master_recv(ts->client, buf, len);
	}
	udelay(10);
	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

static int bt432_read_reg(struct bt432 *ts, u16 reg, u16 *val)
{
	__le16 data;
	int ret = bt432_read(ts, reg, &data, sizeof(data));

	if (!ret)
		*val = le16_to_cpu(data);
	return ret;
}

static int bt432_write_reg(struct bt432 *ts, u16 reg, u16 val)
{
	__le16 data[2] = { cpu_to_le16(reg), cpu_to_le16(val) };
	int ret = i2c_master_send(ts->client, (char *)data, sizeof(data));

	udelay(10);
	return ret < 0 ? ret : 0;
}

static int bt432_command(struct bt432 *ts, u16 cmd)
{
	__le16 data = cpu_to_le16(cmd);
	int ret = i2c_master_send(ts->client, (char *)&data, sizeof(data));

	udelay(10);
	return ret < 0 ? ret : 0;
}

static int bt432_start_firmware(struct bt432 *ts)
{
	u16 code;
	int ret;

	ret = bt432_write_reg(ts, BT432_VENDOR_ENABLE, 1);
	if (!ret)
		ret = bt432_read_reg(ts, BT432_VENDOR_CHIP_CODE, &code);
	if (!ret)
		ret = bt432_command(ts, BT432_CMD_VENDOR_CLEAR);
	if (!ret)
		ret = bt432_write_reg(ts, BT432_VENDOR_NVM_INIT, 1);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	ret = bt432_write_reg(ts, BT432_VENDOR_START, 1);
	if (ret)
		return ret;
	msleep(40);		/* the firmware checks itself first */

	dev_dbg(&ts->client->dev, "chip code %#x\n", code);
	return 0;
}

static int bt432_power_on(struct bt432 *ts)
{
	int ret, i;

	ret = regulator_enable(ts->vdd);
	if (ret)
		return ret;
	msleep(20);

	for (i = 0; i < 3; i++) {
		ret = bt432_start_firmware(ts);
		if (!ret)
			return 0;
		msleep(20);
	}

	regulator_disable(ts->vdd);
	return ret;
}

static void bt432_power_off(struct bt432 *ts)
{
	regulator_disable(ts->vdd);
	msleep(50);		/* it must see the supply gone before a restart */
}

static int bt432_configure(struct bt432 *ts)
{
	const struct { u16 reg, val; } setup[] = {
		{ BT432_X_RESOLUTION,	ts->prop.max_x },
		{ BT432_Y_RESOLUTION,	ts->prop.max_y },
		{ BT432_BUTTON_NUM,	ts->num_keys },
		{ BT432_FINGER_NUM,	BT432_MAX_FINGERS },
		{ BT432_INITIAL_MODE,	0 },
		{ BT432_TOUCH_MODE,	0 },
		{ BT432_INT_ENABLE,	STATUS_CNT_CHANGE | STATUS_DOWN |
					STATUS_MOVE | STATUS_UP |
					(ts->num_keys ? STATUS_BUTTON : 0) },
		{ BT432_IDLE_INT_INTERVAL, 100 },
	};
	int ret, i;

	ret = bt432_command(ts, BT432_CMD_SW_RESET);
	if (!ret)
		ret = bt432_write_reg(ts, BT432_INT_ENABLE, 0);
	if (!ret)
		ret = bt432_command(ts, BT432_CMD_SW_RESET);

	for (i = 0; i < ARRAY_SIZE(setup) && !ret; i++)
		ret = bt432_write_reg(ts, setup[i].reg, setup[i].val);

	/* drop whatever was pending before the setup */
	for (i = 0; i < 10 && !ret; i++)
		ret = bt432_command(ts, BT432_CMD_CLEAR_INT);
	return ret;
}

static void bt432_release_all(struct bt432 *ts)
{
	int i;

	for (i = 0; i < BT432_MAX_FINGERS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	for (i = 0; i < ts->num_keys; i++)
		input_report_key(ts->input, ts->keys[i], 0);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void bt432_report_buttons(struct bt432 *ts)
{
	u16 state;
	int i;

	if (bt432_read_reg(ts, BT432_BUTTON_STATUS, &state))
		return;

	for (i = 0; i < ts->num_keys; i++) {
		if (state & BIT(i))
			input_report_key(ts->input, ts->keys[i], 1);
		if (state & BIT(i + 8))
			input_report_key(ts->input, ts->keys[i], 0);
	}
}

static irqreturn_t bt432_interrupt(int irq, void *data)
{
	struct bt432 *ts = data;
	struct bt432_report report;
	u16 status = 0;
	int i, tries;

	/* a report read while the controller updates it fails these checks */
	for (tries = 0; tries < 50; tries++) {
		if (bt432_read(ts, BT432_POINT_STATUS, &report, sizeof(report)))
			continue;
		status = le16_to_cpu(report.status);
		if (status != 0xffff && status != STATUS_CNT_CHANGE &&
		    !(status & STATUS_MUST_BE_ZERO))
			break;
	}
	if (tries == 50) {
		/* let the watchdog restart it now rather than in 3 seconds */
		mod_delayed_work(system_wq, &ts->watchdog, 0);
		bt432_command(ts, BT432_CMD_CLEAR_INT);
		return IRQ_HANDLED;
	}

	/* read the buttons before the interrupt is cleared */
	if (status & STATUS_BUTTON)
		bt432_report_buttons(ts);

	bt432_command(ts, BT432_CMD_CLEAR_INT);
	mod_delayed_work(system_wq, &ts->watchdog, BT432_WATCHDOG);

	if (!status)		/* the idle interrupt */
		return IRQ_HANDLED;

	for (i = 0; i < BT432_MAX_FINGERS; i++) {
		struct bt432_finger *f = &report.finger[i];
		unsigned int x = le16_to_cpu(f->x), y = le16_to_cpu(f->y);
		bool down = f->state & FINGER_EXISTS;

		if (down && (x > ts->prop.max_x || y > ts->prop.max_y))
			continue;

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, down);
		if (!down)
			continue;
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
				 max_t(u8, f->width, 1));
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static void bt432_watchdog(struct work_struct *work)
{
	struct bt432 *ts = container_of(work, struct bt432, watchdog.work);
	int ret;

	mutex_lock(&ts->lock);
	if (ts->running) {
		dev_warn(&ts->client->dev, "no sign of life, restarting\n");
		disable_irq(ts->client->irq);
		bt432_power_off(ts);
		bt432_release_all(ts);
		ret = bt432_power_on(ts);
		if (!ret) {
			enable_irq(ts->client->irq);
			ret = bt432_configure(ts);
			schedule_delayed_work(&ts->watchdog, BT432_WATCHDOG);
		} else {
			ts->running = false;	/* supply and IRQ are off */
		}
		if (ret)
			dev_err(&ts->client->dev, "restart failed: %d\n", ret);
	}
	mutex_unlock(&ts->lock);
}

static int bt432_start(struct bt432 *ts)
{
	int ret;

	mutex_lock(&ts->lock);
	ret = bt432_power_on(ts);
	if (!ret) {
		ts->running = true;
		enable_irq(ts->client->irq);
		ret = bt432_configure(ts);
		if (ret) {
			ts->running = false;
			disable_irq(ts->client->irq);
			bt432_power_off(ts);
		} else {
			schedule_delayed_work(&ts->watchdog, BT432_WATCHDOG);
		}
	}
	mutex_unlock(&ts->lock);

	/* an interrupt may have armed it before the setup failed */
	if (ret)
		cancel_delayed_work_sync(&ts->watchdog);
	return ret;
}

static void bt432_stop(struct bt432 *ts)
{
	mutex_lock(&ts->lock);
	if (ts->running) {
		ts->running = false;
		disable_irq(ts->client->irq);
		bt432_power_off(ts);
		bt432_release_all(ts);
	}
	mutex_unlock(&ts->lock);
	cancel_delayed_work_sync(&ts->watchdog);
}

static int bt432_open(struct input_dev *input)
{
	return bt432_start(input_get_drvdata(input));
}

static void bt432_close(struct input_dev *input)
{
	bt432_stop(input_get_drvdata(input));
}

static int bt432_identify(struct bt432 *ts)
{
	struct device *dev = &ts->client->dev;
	u16 rev, major, minor, regs, sum, eeprom;
	int ret;

	ret = bt432_power_on(ts);
	if (ret) {
		dev_err(dev, "controller does not answer: %d\n", ret);
		return ret;
	}

	ret = bt432_read_reg(ts, BT432_FW_CHECKSUM, &sum);
	if (!ret)
		ret = bt432_read_reg(ts, BT432_CHIP_REVISION, &rev);
	if (!ret)
		ret = bt432_read_reg(ts, BT432_FW_VERSION, &major);
	if (!ret)
		ret = bt432_read_reg(ts, BT432_FW_MINOR, &minor);
	if (!ret)
		ret = bt432_read_reg(ts, BT432_DATA_VERSION, &regs);
	if (!ret)
		ret = bt432_read_reg(ts, BT432_EEPROM_INFO, &eeprom);
	bt432_power_off(ts);
	if (ret)
		return ret;

	dev_info(dev, "revision %#x, firmware %02x.%02x.%02x\n",
		 rev, major, minor, regs);
	if (sum != FW_CHECKSUM_OK)
		dev_warn(dev, "firmware checksum is bad (%#x)\n", sum);
	if (eeprom & EEPROM_NOT_CALIBRATED)
		dev_warn(dev, "controller was never calibrated\n");
	return 0;
}

static int bt432_probe(struct i2c_client *client,
		       const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct input_dev *input;
	struct bt432 *ts;
	int ret, i;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	mutex_init(&ts->lock);
	INIT_DELAYED_WORK(&ts->watchdog, bt432_watchdog);
	i2c_set_clientdata(client, ts);

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return PTR_ERR(ts->vdd);

	ts->num_keys = of_property_count_u32_elems(dev->of_node,
						   "linux,keycodes");
	if (ts->num_keys < 0)
		ts->num_keys = 0;
	ts->num_keys = min(ts->num_keys, BT432_MAX_BUTTONS);
	of_property_read_u32_array(dev->of_node, "linux,keycodes", ts->keys,
				   ts->num_keys);

	ret = bt432_identify(ts);
	if (ret)
		return ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;

	/* Android's .idc and .kl files go by this name */
	input->name = "sec_touchscreen";
	input->id.bustype = BUS_I2C;
	input->open = bt432_open;
	input->close = bt432_close;
	input_set_drvdata(input, ts);

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 479, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 799, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);
	for (i = 0; i < ts->num_keys; i++)
		input_set_capability(input, EV_KEY, ts->keys[i]);

	ret = input_mt_init_slots(input, BT432_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	/* the line falls with the supply, which must not end deep sleep */
	irq_set_status_flags(client->irq, IRQ_NOAUTOEN | IRQ_DISABLE_UNLAZY);
	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					bt432_interrupt,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					client->name, ts);
	if (ret) {
		dev_err(dev, "no interrupt: %d\n", ret);
		return ret;
	}

	return input_register_device(input);
}

static int __maybe_unused bt432_suspend(struct device *dev)
{
	struct bt432 *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->input->mutex);
	if (ts->input->users)
		bt432_stop(ts);
	mutex_unlock(&ts->input->mutex);
	return 0;
}

static int __maybe_unused bt432_resume(struct device *dev)
{
	struct bt432 *ts = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&ts->input->mutex);
	if (ts->input->users)
		ret = bt432_start(ts);
	mutex_unlock(&ts->input->mutex);
	return ret;
}

static SIMPLE_DEV_PM_OPS(bt432_pm_ops, bt432_suspend, bt432_resume);

static const struct of_device_id bt432_of_match[] = {
	{ .compatible = "zinitix,bt432" },
	{ }
};
MODULE_DEVICE_TABLE(of, bt432_of_match);

static const struct i2c_device_id bt432_id[] = {
	{ "bt432" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bt432_id);

static struct i2c_driver bt432_driver = {
	.probe		= bt432_probe,
	.id_table	= bt432_id,
	.driver		= {
		.name		= "zinitix-bt432",
		.of_match_table	= bt432_of_match,
		.pm		= &bt432_pm_ops,
	},
};
module_i2c_driver(bt432_driver);

MODULE_DESCRIPTION("Zinitix BT432 touchscreen");
MODULE_LICENSE("GPL v2");
