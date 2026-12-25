// SPDX-License-Identifier: GPL-2.0
/*
 * SiliconMitus SM5701 battery charger
 *
 * Reports what the charger does and can stop it.  Voltage and current stay
 * as the boot loader set them: this driver never raises either.  The flash
 * LED half of the chip is not touched.
 *
 * Registers from sm5701_charger.c of the vendor 3.10 kernel.
 */
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define SM5701_INT1		0x00		/* 3 registers, clear on read */
#define SM5701_INTMASK1		0x03
#define   INTMASK1_VALUE	0x63		/* cable, over- and undervoltage */
#define SM5701_INTMASK2		0x04
#define   INTMASK2_VALUE	0xfc		/* top-off, done */
#define SM5701_STATUS1		0x06
#define   STATUS1_VBUSOK	BIT(2)
#define   STATUS1_VBUSOVP	BIT(4)
#define SM5701_STATUS2		0x07
#define   STATUS2_TOPOFF	BIT(0)
#define   STATUS2_DONE		BIT(1)
#define   STATUS2_CHGON		BIT(3)
#define SM5701_CHGCNTL2		0x0c
#define   CHGCNTL2_FASTCHG	0x3f		/* 100 mA + 25 mA steps */
#define SM5701_CHGCNTL3		0x0d
#define   CHGCNTL3_BATREG	0x1f
#define SM5701_DEVICE_ID	0x15

struct sm5701_charger {
	struct device *dev;
	struct regmap *map;
	struct gpio_desc *disable;		/* nCHGEN: high stops */
	struct power_supply *psy;
};

/* 3.725 V + 25 mV steps, from 4.3 V on 12.5 mV steps */
static int sm5701_float_uv(unsigned int reg)
{
	reg &= CHGCNTL3_BATREG;
	return reg <= 23 ? 3725000 + reg * 25000 : 4300000 + (reg - 23) * 12500;
}

static int sm5701_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct sm5701_charger *chg = power_supply_get_drvdata(psy);
	unsigned int status1, status2, reg;
	int ret;

	ret = regmap_read(chg->map, SM5701_STATUS1, &status1);
	if (!ret)
		ret = regmap_read(chg->map, SM5701_STATUS2, &status2);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!(status1 & STATUS1_VBUSOK);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (!(status1 & STATUS1_VBUSOK))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (gpiod_get_value_cansleep(chg->disable))
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (status2 & (STATUS2_DONE | STATUS2_TOPOFF))
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (status2 & STATUS2_CHGON)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = status1 & STATUS1_VBUSOVP ?
			      POWER_SUPPLY_HEALTH_OVERVOLTAGE :
			      POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_CHARGING_ENABLED:
		val->intval = !gpiod_get_value_cansleep(chg->disable);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = regmap_read(chg->map, SM5701_CHGCNTL2, &reg);
		val->intval = (100 + (reg & CHGCNTL2_FASTCHG) * 25) * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->map, SM5701_CHGCNTL3, &reg);
		val->intval = sm5701_float_uv(reg);
		break;
	default:
		return -EINVAL;
	}
	return ret;
}

static int sm5701_set_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       const union power_supply_propval *val)
{
	struct sm5701_charger *chg = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_CHARGING_ENABLED)
		return -EINVAL;

	/* works without I2C, so a stuck bus cannot keep it charging */
	gpiod_set_value_cansleep(chg->disable, !val->intval);
	return 0;
}

static enum power_supply_property sm5701_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGING_ENABLED,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
};

/* The kind of cable is not known yet; the boot loader's limit is for USB. */
static const struct power_supply_desc sm5701_desc = {
	.name		= "usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= sm5701_properties,
	.num_properties	= ARRAY_SIZE(sm5701_properties),
	.get_property	= sm5701_get_property,
	.set_property	= sm5701_set_property,
};

static irqreturn_t sm5701_interrupt(int irq, void *data)
{
	struct sm5701_charger *chg = data;
	u8 pending[3];

	if (regmap_bulk_read(chg->map, SM5701_INT1, pending, sizeof(pending)))
		return IRQ_NONE;

	power_supply_changed(chg->psy);
	return IRQ_HANDLED;
}

static const struct regmap_config sm5701_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= SM5701_DEVICE_ID,
};

static int sm5701_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct power_supply_config config = { };
	struct device *dev = &client->dev;
	struct sm5701_charger *chg;
	unsigned int rev, cur, volt;
	u8 pending[3];
	int ret, stopped;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->dev = dev;
	i2c_set_clientdata(client, chg);

	chg->map = devm_regmap_init_i2c(client, &sm5701_regmap_config);
	if (IS_ERR(chg->map))
		return PTR_ERR(chg->map);

	ret = regmap_read(chg->map, SM5701_DEVICE_ID, &rev);
	if (!ret)
		ret = regmap_read(chg->map, SM5701_CHGCNTL2, &cur);
	if (!ret)
		ret = regmap_read(chg->map, SM5701_CHGCNTL3, &volt);
	if (ret) {
		dev_err(dev, "no answer: %d\n", ret);
		return ret;
	}
	dev_info(dev, "revision %u, boot loader set %u mA at %u mV\n", rev,
		 100 + (cur & CHGCNTL2_FASTCHG) * 25,
		 sm5701_float_uv(volt) / 1000);

	/* keep the present state while taking over the pin */
	chg->disable = devm_gpiod_get(dev, "disable", GPIOD_ASIS);
	if (IS_ERR(chg->disable))
		return PTR_ERR(chg->disable);
	stopped = gpiod_get_value_cansleep(chg->disable);
	ret = gpiod_direction_output(chg->disable, stopped > 0);
	if (ret)
		return ret;

	config.drv_data = chg;
	config.of_node = dev->of_node;
	chg->psy = devm_power_supply_register(dev, &sm5701_desc, &config);
	if (IS_ERR(chg->psy))
		return PTR_ERR(chg->psy);

	ret = regmap_write(chg->map, SM5701_INTMASK1, INTMASK1_VALUE);
	if (!ret)
		ret = regmap_write(chg->map, SM5701_INTMASK2, INTMASK2_VALUE);
	if (!ret)
		ret = regmap_bulk_read(chg->map, SM5701_INT1, pending,
				       sizeof(pending));
	if (ret || client->irq <= 0)
		return ret;

	return devm_request_threaded_irq(dev, client->irq, NULL,
					 sm5701_interrupt,
					 IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					 "sm5701", chg);
}

static const struct of_device_id sm5701_of_match[] = {
	{ .compatible = "siliconmitus,sm5701" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5701_of_match);

static const struct i2c_device_id sm5701_id[] = {
	{ "sm5701" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5701_id);

static struct i2c_driver sm5701_driver = {
	.probe		= sm5701_probe,
	.id_table	= sm5701_id,
	.driver		= {
		.name		= "sm5701-charger",
		.of_match_table	= sm5701_of_match,
	},
};
module_i2c_driver(sm5701_driver);

MODULE_DESCRIPTION("SiliconMitus SM5701 charger");
MODULE_LICENSE("GPL v2");
