// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G: power domain of the multimedia block
 *
 * Video codec, JPEG codec, camera interface and image processor share one
 * domain, its bus clocks and the MM_AHB register block.  Accessing any of them
 * while the domain is off stops the whole system.
 *
 * From sci_mm_enable() in arch_misc.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/spinlock.h>

#include <soc/sprd/glb.h>
#include <soc/sprd/scx30g-mm.h>

/* PMU_APB */
#define PD_MM_TOP_CFG		0x001c
#define   PD_FORCE_SHUTDOWN	BIT(25)
#define PWR_STATUS0		0x00bc
#define   PD_MM_TOP_STATE	GENMASK(31, 28)		/* 0 is on */
/* AON_APB */
#define APB_EB0			0x0000
#define   MM_EB			BIT(25)
/* MM_CLK */
#define MM_AHB_CFG		0x0020
#define   MM_AHB_153M6		3

struct scx30g_mm {
	struct generic_pm_domain pd;
	struct device *dev;
	struct regmap *pmu, *aon;
	void __iomem *ahb, *clk;
};

static DEFINE_SPINLOCK(scx30g_mm_lock);

/* the caller has the domain switched on */
void scx30g_mm_update(void __iomem *reg, u32 clear, u32 set)
{
	unsigned long flags;

	spin_lock_irqsave(&scx30g_mm_lock, flags);
	writel((readl(reg) & ~clear) | set, reg);
	spin_unlock_irqrestore(&scx30g_mm_lock, flags);
}
EXPORT_SYMBOL_GPL(scx30g_mm_update);

static void scx30g_mm_off(struct scx30g_mm *mm)
{
	sprd_glb_clr(mm->aon, APB_EB0, MM_EB);
	udelay(10);
	sprd_glb_set(mm->pmu, PD_MM_TOP_CFG, PD_FORCE_SHUTDOWN);
}

static int scx30g_mm_power_on(struct generic_pm_domain *pd)
{
	struct scx30g_mm *mm = container_of(pd, struct scx30g_mm, pd);
	int ret, same = 0, tries;
	u32 val = 0;

	ret = sprd_glb_clr(mm->pmu, PD_MM_TOP_CFG, PD_FORCE_SHUTDOWN);
	udelay(100);
	if (!ret)
		ret = sprd_glb_set(mm->aon, APB_EB0, MM_EB);
	for (tries = 0; !ret && tries < 2000 && same < 3; tries++) {
		ret = regmap_read(mm->pmu, PWR_STATUS0, &val);
		if (val & PD_MM_TOP_STATE) {
			same = 0;
			usleep_range(50, 100);
		} else {
			same++;
		}
	}
	if (!ret && same < 3) {
		dev_err(mm->dev, "no power, state %#x\n", val);
		ret = -ETIMEDOUT;
	}
	if (ret) {
		scx30g_mm_off(mm);
		return ret;
	}

	/* with its clock on, the IOMMU passes everything through until
	 * its driver sets it up */
	scx30g_mm_update(mm->ahb + MM_AHB_EB, 0, MM_CKG_EB | MM_MMU_EB);
	scx30g_mm_update(mm->ahb + MM_GEN_CKG_CFG, 0, MM_BUS_CKG_EN);
	writel(MM_AHB_153M6, mm->clk + MM_AHB_CFG);
	val = readl(mm->ahb + MM_GEN_CKG_CFG);
	if ((val & MM_BUS_CKG_EN) != MM_BUS_CKG_EN) {
		dev_err(mm->dev, "bus clocks stay off, %#x\n", val);
		scx30g_mm_off(mm);
		return -EIO;
	}
	return 0;
}

static int scx30g_mm_power_off(struct generic_pm_domain *pd)
{
	struct scx30g_mm *mm = container_of(pd, struct scx30g_mm, pd);

	scx30g_mm_update(mm->ahb + MM_GEN_CKG_CFG, MM_BUS_CKG_EN, 0);
	scx30g_mm_update(mm->ahb + MM_AHB_EB, MM_CKG_EB | MM_MMU_EB, 0);
	scx30g_mm_off(mm);
	return 0;
}

static int scx30g_mm_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct scx30g_mm *mm;
	struct resource res;
	int ret;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;
	mm->dev = dev;

	mm->clk = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(mm->clk))
		return PTR_ERR(mm->clk);
	mm->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "sprd,syscon-pmu-apb");
	mm->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "sprd,syscon-aon-apb");
	if (IS_ERR(mm->pmu) || IS_ERR(mm->aon))
		return -EINVAL;

	/* shared with the drivers of the devices in the domain */
	np = of_parse_phandle(dev->of_node, "sprd,syscon-mm-ahb", 0);
	ret = np ? of_address_to_resource(np, 0, &res) : -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;
	mm->ahb = devm_ioremap(dev, res.start, resource_size(&res));
	if (!mm->ahb)
		return -ENOMEM;

	mm->pd.name = "mm";
	mm->pd.power_on = scx30g_mm_power_on;
	mm->pd.power_off = scx30g_mm_power_off;
	ret = pm_genpd_init(&mm->pd, NULL, true);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &mm->pd);
	if (ret)
		pm_genpd_remove(&mm->pd);
	return ret;
}

static const struct of_device_id scx30g_mm_power_of_match[] = {
	{ .compatible = "sprd,scx30g-mm-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, scx30g_mm_power_of_match);

static struct platform_driver scx30g_mm_power_driver = {
	.probe	= scx30g_mm_power_probe,
	.driver	= {
		.name			= "scx30g-mm-power",
		.of_match_table		= scx30g_mm_power_of_match,
		.suppress_bind_attrs	= true,
	},
};

/* before its users; it switches nothing by itself, so it is built in */
static int __init scx30g_mm_power_init(void)
{
	return platform_driver_register(&scx30g_mm_power_driver);
}
subsys_initcall(scx30g_mm_power_init);
