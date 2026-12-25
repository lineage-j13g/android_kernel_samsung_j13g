// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G CPU temperature sensor
 *
 * Only reports the temperature: there are no trip points, so a reading that
 * has not been checked on a phone cannot switch one off.
 *
 * Registers and formula from sprd_2713s_thm.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include <soc/sprd/glb.h>

/* AON_APB */
#define AON_APB_EB1		0x0004
#define AON_APB_RST1		0x000c
#define   THM_BIT		BIT(1)
#define AON_APB_RTC_EB		0x0010
#define   THM_RTC_EB		(BIT(10) | BIT(11) | BIT(13))

#define THM_CTRL		0x0000
#define SEN_CTRL(n)		(0x0020 + (n) * 0x100)
#define   SEN_CTRL_READY	BIT(3)
#define   SEN_CTRL_DET		0x0060		/* the same for both sensors */
#define   SEN_CTRL_ENABLE	0x0101
#define SEN_DET_PERIOD		0x0024
#define   SEN_DET_PERIOD_VAL	0x2000
#define SEN_INT_CTRL		0x0028
#define SEN_INT_CLR		0x0034
#define SEN_TEMP		0x0060
#define   SEN_TEMP_MASK		0x7fff

/* 623 is -40 C, 1030 is 120 C, straight in between */
#define RAW_LOW			623
#define RAW_HIGH		1030
#define TEMP_LOW		(-40000)
#define TEMP_HIGH		120000

struct scx30g_thermal {
	void __iomem *base;
	struct thermal_zone_device *zone;
};

static void scx30g_thermal_set(struct scx30g_thermal *thm, u32 reg, u32 bits)
{
	writel(readl(thm->base + reg) | bits, thm->base + reg);
}

static int scx30g_thermal_get_temp(struct thermal_zone_device *zone, int *temp)
{
	struct scx30g_thermal *thm = zone->devdata;
	int raw = readl(thm->base + SEN_TEMP) & SEN_TEMP_MASK;

	/* zero until the first measurement is done */
	if (raw < RAW_LOW || raw > RAW_HIGH)
		return -EAGAIN;

	*temp = TEMP_LOW + (raw - RAW_LOW) * ((TEMP_HIGH - TEMP_LOW) / 10) /
			   (RAW_HIGH - RAW_LOW) * 10;
	return 0;
}

static struct thermal_zone_device_ops scx30g_thermal_ops = {
	.get_temp = scx30g_thermal_get_temp,
};

static int scx30g_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct scx30g_thermal *thm;
	struct regmap *aon;
	int ret;

	thm = devm_kzalloc(dev, sizeof(*thm), GFP_KERNEL);
	if (!thm)
		return -ENOMEM;
	thm->base = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(thm->base))
		return PTR_ERR(thm->base);
	aon = syscon_regmap_lookup_by_phandle(dev->of_node,
					      "sprd,syscon-aon-apb");
	if (IS_ERR(aon))
		return PTR_ERR(aon);

	ret = sprd_glb_set(aon, AON_APB_EB1, THM_BIT);
	if (!ret)
		ret = sprd_glb_set(aon, AON_APB_RTC_EB, THM_RTC_EB);
	if (!ret)
		ret = sprd_glb_set(aon, AON_APB_RST1, THM_BIT);
	udelay(10);
	if (!ret)
		ret = sprd_glb_clr(aon, AON_APB_RST1, THM_BIT);
	if (ret)
		return ret;

	scx30g_thermal_set(thm, THM_CTRL, BIT(0));
	writel(0, thm->base + SEN_INT_CTRL);
	writel(~0, thm->base + SEN_INT_CLR);
	scx30g_thermal_set(thm, SEN_DET_PERIOD, SEN_DET_PERIOD_VAL);
	scx30g_thermal_set(thm, SEN_CTRL(1), SEN_CTRL_DET);
	scx30g_thermal_set(thm, SEN_CTRL(0), SEN_CTRL_DET | SEN_CTRL_ENABLE);
	scx30g_thermal_set(thm, SEN_CTRL(0), SEN_CTRL_READY);

	thm->zone = thermal_zone_device_register("cpu", 0, 0, thm,
						 &scx30g_thermal_ops, NULL,
						 0, 0);
	platform_set_drvdata(pdev, thm);
	return PTR_ERR_OR_ZERO(thm->zone);
}

static int scx30g_thermal_remove(struct platform_device *pdev)
{
	struct scx30g_thermal *thm = platform_get_drvdata(pdev);

	thermal_zone_device_unregister(thm->zone);
	return 0;
}

static const struct of_device_id scx30g_thermal_of_match[] = {
	{ .compatible = "sprd,scx30g-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, scx30g_thermal_of_match);

static struct platform_driver scx30g_thermal_driver = {
	.probe	= scx30g_thermal_probe,
	.remove	= scx30g_thermal_remove,
	.driver	= {
		.name		= "sprd-scx30g-thermal",
		.of_match_table	= scx30g_thermal_of_match,
	},
};

/* after the battery: Android and TWRP look for the CPU in the second zone */
static int __init scx30g_thermal_init(void)
{
	return platform_driver_register(&scx30g_thermal_driver);
}
late_initcall(scx30g_thermal_init);

static void __exit scx30g_thermal_exit(void)
{
	platform_driver_unregister(&scx30g_thermal_driver);
}
module_exit(scx30g_thermal_exit);

MODULE_DESCRIPTION("Spreadtrum SCX30G temperature sensor");
MODULE_LICENSE("GPL v2");
