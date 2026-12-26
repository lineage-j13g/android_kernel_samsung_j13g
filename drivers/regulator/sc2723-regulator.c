// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SC2723 regulators
 *
 * Only rails with a consumer are listed.  The core switches off every unused
 * regulator it knows about 30 seconds after boot; a rail that is not
 * registered keeps the state the boot loader gave it.  The CPU's converter
 * has no way to be switched off here.  The other DCDC converters and the LDOs
 * for memory, eMMC and oscillator must not be added without
 * "regulator-always-on".
 *
 * Registers from sc2723-regulators.dtsi of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define SC2723_LDO_PD_CTRL	0x814
#define SC2723_LDO_V_CTRL0	0x818
#define SC2723_LDO_V_CTRL1	0x81c
#define SC2723_LDO_V_CTRL4	0x828
#define SC2723_LDO_V_CTRL5	0x82c
#define SC2723_LDO_V_CTRL6	0x830
#define SC2723_LDO_V_CTRL7	0x834
#define SC2723_LDO_V_CTRL9	0x83c
#define SC2723_DCDC_ARM_VOL	0xa04
#define   SC2723_DCDC_VOL_MASK	0x3ff

static const struct regulator_ops sc2723_ldo_ops = {
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
};

/* the enable bit means "power down" */
#define SC2723_LDO_STEPS(_name, _pd_reg, _pd_mask, _vreg, _vmask,	\
			 _min, _step, _n)				\
{									\
	.name			= _name,				\
	.of_match		= of_match_ptr(_name),			\
	.regulators_node	= of_match_ptr("regulators"),		\
	.type			= REGULATOR_VOLTAGE,			\
	.owner			= THIS_MODULE,				\
	.ops			= &sc2723_ldo_ops,			\
	.min_uV			= _min,					\
	.uV_step		= _step,				\
	.n_voltages		= _n,					\
	.vsel_reg		= _vreg,				\
	.vsel_mask		= _vmask,				\
	.enable_reg		= _pd_reg,				\
	.enable_mask		= _pd_mask,				\
	.enable_is_inverted	= true,					\
	.enable_time		= 1000,					\
}

/* 1.20 V to 3.75 V in 10 mV steps */
#define SC2723_LDO(_name, _pd_reg, _pd_mask, _vreg, _vmask)		\
	SC2723_LDO_STEPS(_name, _pd_reg, _pd_mask, _vreg, _vmask,	\
			 1200000, 10000, 256)

static const struct regulator_desc sc2723_ldos[] = {
	SC2723_LDO("vddsim2", SC2723_LDO_PD_CTRL, BIT(3),
		   SC2723_LDO_V_CTRL5, 0xff00),
	SC2723_LDO("vddusb", SC2723_LDO_PD_CTRL, BIT(8),
		   SC2723_LDO_V_CTRL9, 0x00ff),
	SC2723_LDO("vddsdcore", SC2723_LDO_PD_CTRL, BIT(10),
		   SC2723_LDO_V_CTRL6, 0xff00),
	SC2723_LDO("vddsdio", SC2723_LDO_PD_CTRL, BIT(0),
		   SC2723_LDO_V_CTRL4, 0x00ff),
	SC2723_LDO("vddwifipa", SC2723_LDO_PD_CTRL, BIT(11),
		   SC2723_LDO_V_CTRL0, 0x00ff),
	SC2723_LDO_STEPS("vddcamd", SC2723_LDO_PD_CTRL, BIT(5),
			 SC2723_LDO_V_CTRL1, 0x007f, 1150000, 6250, 128),
	SC2723_LDO_STEPS("vddcamio", SC2723_LDO_PD_CTRL, BIT(6),
			 SC2723_LDO_V_CTRL1, 0x7f00, 1150000, 6250, 128),
	SC2723_LDO("vddcama", SC2723_LDO_PD_CTRL, BIT(4),
		   SC2723_LDO_V_CTRL6, 0x00ff),
	SC2723_LDO("vddcammot", SC2723_LDO_PD_CTRL, BIT(7),
		   SC2723_LDO_V_CTRL7, 0x00ff),
};

/*
 * A converter overshoots when it has to jump, so it moves by 25 mV at a time,
 * as the vendor kernel does.  Reading back at the end keeps a lost write from
 * being followed by a higher CPU clock.
 */
#define SC2723_DCDC_STEP	8		/* 25 mV */
#define SC2723_DCDC_STEP_US	20

static int sc2723_dcdc_set_voltage_sel(struct regulator_dev *rdev,
				       unsigned int sel)
{
	int ret, cur;

	cur = regulator_get_voltage_sel_regmap(rdev);
	if (cur < 0)
		return cur;

	while (cur != sel) {
		if (cur < sel)
			cur = min_t(int, cur + SC2723_DCDC_STEP, sel);
		else
			cur = max_t(int, cur - SC2723_DCDC_STEP, sel);
		ret = regulator_set_voltage_sel_regmap(rdev, cur);
		if (ret)
			return ret;
		udelay(SC2723_DCDC_STEP_US);
	}

	cur = regulator_get_voltage_sel_regmap(rdev);
	if (cur < 0)
		return cur;
	return cur == sel ? 0 : -EIO;
}

/* no enable or disable: this one feeds the CPU */
static const struct regulator_ops sc2723_dcdc_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= sc2723_dcdc_set_voltage_sel,
};

/* 0.60 V upwards in 3.125 mV steps */
static const struct regulator_desc sc2723_vddarm = {
	.name			= "vddarm",
	.of_match		= of_match_ptr("vddarm"),
	.regulators_node	= of_match_ptr("regulators"),
	.type			= REGULATOR_VOLTAGE,
	.owner			= THIS_MODULE,
	.ops			= &sc2723_dcdc_ops,
	.min_uV			= 600000,
	.uV_step		= 3125,
	.n_voltages		= SC2723_DCDC_VOL_MASK + 1,
	.vsel_reg		= SC2723_DCDC_ARM_VOL,
	.vsel_mask		= SC2723_DCDC_VOL_MASK,
};

static int sc2723_regulator_probe(struct platform_device *pdev)
{
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	int i;

	config.dev = pdev->dev.parent;
	config.regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!config.regmap)
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(sc2723_ldos); i++) {
		rdev = devm_regulator_register(&pdev->dev, &sc2723_ldos[i],
					       &config);
		if (IS_ERR(rdev)) {
			dev_err(&pdev->dev, "%s: %ld\n", sc2723_ldos[i].name,
				PTR_ERR(rdev));
			return PTR_ERR(rdev);
		}
	}

	rdev = devm_regulator_register(&pdev->dev, &sc2723_vddarm, &config);
	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id sc2723_regulator_of_match[] = {
	{ .compatible = "sprd,sc2723-regulator" },
	{ }
};

static struct platform_driver sc2723_regulator_driver = {
	.probe	= sc2723_regulator_probe,
	.driver	= {
		.name			= "sc2723-regulator",
		.of_match_table		= sc2723_regulator_of_match,
		.suppress_bind_attrs	= true,
	},
};

static int __init sc2723_regulator_init(void)
{
	return platform_driver_register(&sc2723_regulator_driver);
}
subsys_initcall(sc2723_regulator_init);
