// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G pad voltage selection
 *
 * Some pad groups must be told whether their supply runs at 1.8 V or at 3 V.
 * The supplies are fixed on every board so far, so this is done once at
 * boot, following pin_switch.c of the vendor 3.10 kernel.
 */
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#define PAD_3V_THRESHOLD	2000000		/* microvolts */

static const struct {
	const char *supply;
	u32 bit;				/* set: 1.8 V, clear: 3 V */
} scx30g_pad_groups[] = {
	{ "sim2", BIT(4) },
	{ "sd0", BIT(5) },
};

static int scx30g_pads_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator *supply;
	struct resource *res;
	void __iomem *ctrl;
	u32 set = 0, clear = 0;
	int i, uv;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	ctrl = devm_ioremap_resource(dev, res);
	if (IS_ERR(ctrl))
		return PTR_ERR(ctrl);

	for (i = 0; i < ARRAY_SIZE(scx30g_pad_groups); i++) {
		supply = devm_regulator_get_optional(dev,
						scx30g_pad_groups[i].supply);
		if (IS_ERR(supply)) {
			if (PTR_ERR(supply) == -ENODEV)
				continue;
			return PTR_ERR(supply);
		}
		uv = regulator_get_voltage(supply);
		if (uv < 0)
			return uv;
		if (uv > PAD_3V_THRESHOLD)
			clear |= scx30g_pad_groups[i].bit;
		else
			set |= scx30g_pad_groups[i].bit;
	}

	writel((readl(ctrl) & ~clear) | set, ctrl);
	return 0;
}

static const struct of_device_id scx30g_pads_of_match[] = {
	{ .compatible = "sprd,scx30g-pad-voltage" },
	{ }
};

static struct platform_driver scx30g_pads_driver = {
	.probe	= scx30g_pads_probe,
	.driver	= {
		.name			= "scx30g-pad-voltage",
		.of_match_table		= scx30g_pads_of_match,
		.suppress_bind_attrs	= true,
	},
};

/* after the PMIC, before the drivers that switch the supplies on */
static int __init scx30g_pads_init(void)
{
	return platform_driver_register(&scx30g_pads_driver);
}
subsys_initcall_sync(scx30g_pads_init);
