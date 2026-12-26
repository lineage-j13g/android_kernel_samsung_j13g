// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G CPU temperature sensor
 *
 * Slows the CPU down when it is hot and shuts the system down before it is
 * damaged.  Registers, formula and temperatures from sprd_2713s_thm.c and
 * sprd-scx35.dtsi of the vendor 3.10 kernel.
 *
 * The zone is not described in the device tree because the thermal core would
 * then create it first; see scx30g_thermal_init().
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

/* how often to look, in ms */
#define POLL_NORMAL		2000
#define POLL_HOT		500

/* readings outside the sensor's range before the CPU is slowed down anyway */
#define MAX_BAD_READINGS	10

static const struct {
	int temp, hyst;
	enum thermal_trip_type type;
	unsigned long slowest;	/* CPU cooling state, 0 is full speed */
} scx30g_trips[] = {
	{  80000,  8000, THERMAL_TRIP_PASSIVE, 1 },
	{  88000, 16000, THERMAL_TRIP_PASSIVE, 2 },
	{ 110000,     0, THERMAL_TRIP_CRITICAL, 0 },
};

struct scx30g_thermal {
	void __iomem *base;
	struct thermal_zone_device *zone;
	int bad;
};

static void scx30g_thermal_set(struct scx30g_thermal *thm, u32 reg, u32 bits)
{
	writel(readl(thm->base + reg) | bits, thm->base + reg);
}

/* returns false if the sensor has nothing sensible to say */
static bool scx30g_thermal_read(struct scx30g_thermal *thm, int *temp)
{
	int raw = readl(thm->base + SEN_TEMP) & SEN_TEMP_MASK;

	if (raw < RAW_LOW || raw > RAW_HIGH)
		return false;
	*temp = TEMP_LOW + (raw - RAW_LOW) * ((TEMP_HIGH - TEMP_LOW) / 10) /
			   (RAW_HIGH - RAW_LOW) * 10;
	return true;
}

static int scx30g_thermal_get_temp(struct thermal_zone_device *zone, int *temp)
{
	struct scx30g_thermal *thm = zone->devdata;
	int critical = scx30g_trips[ARRAY_SIZE(scx30g_trips) - 1].temp;
	int i, again;

	if (!scx30g_thermal_read(thm, temp)) {
		/* zero until the first measurement is done */
		if (thm->bad < MAX_BAD_READINGS) {
			thm->bad++;
			return -EAGAIN;
		}
		/* blind: behave as if it were hot, but do not shut down */
		dev_err_ratelimited(&zone->device, "sensor failed\n");
		*temp = critical - 1000;
		return 0;
	}
	thm->bad = 0;

	/* one odd reading must not switch the phone off */
	for (i = 0; i < 4 && *temp >= critical; i++) {
		msleep(20);
		if (scx30g_thermal_read(thm, &again))
			*temp = min(*temp, again);
	}
	return 0;
}

static int scx30g_thermal_get_trip_type(struct thermal_zone_device *zone,
					int trip, enum thermal_trip_type *type)
{
	*type = scx30g_trips[trip].type;
	return 0;
}

static int scx30g_thermal_get_trip_temp(struct thermal_zone_device *zone,
					int trip, int *temp)
{
	*temp = scx30g_trips[trip].temp;
	return 0;
}

static int scx30g_thermal_get_trip_hyst(struct thermal_zone_device *zone,
					int trip, int *hyst)
{
	*hyst = scx30g_trips[trip].hyst;
	return 0;
}

static int scx30g_thermal_get_crit_temp(struct thermal_zone_device *zone,
					int *temp)
{
	*temp = scx30g_trips[ARRAY_SIZE(scx30g_trips) - 1].temp;
	return 0;
}

/*
 * Judge by the limits, not by how the last two readings compare: at a steady
 * temperature the CPU would otherwise stay slow for ever.
 */
static int scx30g_thermal_get_trend(struct thermal_zone_device *zone,
				    int trip, enum thermal_trend *trend)
{
	int temp = zone->temperature;

	if (temp >= scx30g_trips[trip].temp)
		*trend = THERMAL_TREND_RAISING;
	else if (temp <= scx30g_trips[trip].temp - scx30g_trips[trip].hyst)
		*trend = THERMAL_TREND_DROPPING;
	else
		*trend = THERMAL_TREND_STABLE;
	return 0;
}

static bool scx30g_thermal_cools_cpu(struct thermal_cooling_device *cdev)
{
	return strstarts(cdev->type, "thermal-cpufreq");
}

static int scx30g_thermal_bind(struct thermal_zone_device *zone,
			       struct thermal_cooling_device *cdev)
{
	unsigned long max, state;
	int i, ret;

	if (!scx30g_thermal_cools_cpu(cdev))
		return 0;
	ret = cdev->ops->get_max_state(cdev, &max);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(scx30g_trips); i++) {
		if (scx30g_trips[i].type != THERMAL_TRIP_PASSIVE)
			continue;
		state = min(scx30g_trips[i].slowest, max);
		ret = thermal_zone_bind_cooling_device(zone, i, cdev, state,
						       state,
						       THERMAL_WEIGHT_DEFAULT);
		if (ret)
			return ret;
	}
	return 0;
}

static int scx30g_thermal_unbind(struct thermal_zone_device *zone,
				 struct thermal_cooling_device *cdev)
{
	int i;

	if (!scx30g_thermal_cools_cpu(cdev))
		return 0;
	for (i = 0; i < ARRAY_SIZE(scx30g_trips); i++)
		if (scx30g_trips[i].type == THERMAL_TRIP_PASSIVE)
			thermal_zone_unbind_cooling_device(zone, i, cdev);
	return 0;
}

static struct thermal_zone_device_ops scx30g_thermal_ops = {
	.bind		= scx30g_thermal_bind,
	.unbind		= scx30g_thermal_unbind,
	.get_temp	= scx30g_thermal_get_temp,
	.get_trip_type	= scx30g_thermal_get_trip_type,
	.get_trip_temp	= scx30g_thermal_get_trip_temp,
	.get_trip_hyst	= scx30g_thermal_get_trip_hyst,
	.get_crit_temp	= scx30g_thermal_get_crit_temp,
	.get_trend	= scx30g_thermal_get_trend,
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

	thm->zone = thermal_zone_device_register("cpu",
						 ARRAY_SIZE(scx30g_trips), 0,
						 thm, &scx30g_thermal_ops,
						 NULL, POLL_HOT, POLL_NORMAL);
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
