// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SC2723 LDO regulators
 *
 * Only LDOs with a consumer are listed.  The core switches off every unused
 * regulator it knows about 30 seconds after boot; a rail that is not
 * registered keeps the state the boot loader gave it.  The DCDC converters
 * and the LDOs for the CPU, memory, eMMC and oscillator must not be added
 * without "regulator-always-on".
 *
 * Registers from sc2723-regulators.dtsi of the vendor 3.10 kernel.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define SC2723_LDO_PD_CTRL	0x814
#define SC2723_LDO_V_CTRL0	0x818
#define SC2723_LDO_V_CTRL4	0x828
#define SC2723_LDO_V_CTRL5	0x82c
#define SC2723_LDO_V_CTRL6	0x830
#define SC2723_LDO_V_CTRL9	0x83c

static const struct regulator_ops sc2723_ldo_ops = {
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
};

/* 1.20 V to 3.75 V in 10 mV steps; the enable bit means "power down" */
#define SC2723_LDO(_name, _pd_reg, _pd_mask, _vreg, _vmask)		\
{									\
	.name			= _name,				\
	.of_match		= of_match_ptr(_name),			\
	.regulators_node	= of_match_ptr("regulators"),		\
	.type			= REGULATOR_VOLTAGE,			\
	.owner			= THIS_MODULE,				\
	.ops			= &sc2723_ldo_ops,			\
	.min_uV			= 1200000,				\
	.uV_step		= 10000,				\
	.n_voltages		= 256,					\
	.vsel_reg		= _vreg,				\
	.vsel_mask		= _vmask,				\
	.enable_reg		= _pd_reg,				\
	.enable_mask		= _pd_mask,				\
	.enable_is_inverted	= true,					\
	.enable_time		= 1000,					\
}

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
	return 0;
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
