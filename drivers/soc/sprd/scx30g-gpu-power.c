// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G GPU: power domain and clock
 *
 * The clock selector sits inside the GPU's power domain, and any access to the
 * GPU while the domain or its bus clock is off stops the whole system.  So one
 * driver owns both, and a GPU driver that waits for the clock cannot run
 * without the power.
 *
 * Only sources from TDPLL are used.  The others come from the CPU's MPLL, whose
 * speed changes, or from the modem's CPLL and WPLL, which stand still without
 * it.  WPLL is the one behind the vendor's fastest setting, 460.8 MHz.
 *
 * From mali_platform.c (r4p1, sc8830) of the vendor 3.10 kernel.
 */
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>

#include <dt-bindings/clock/sprd,scx30g-gpu.h>
#include <soc/sprd/glb.h>

/* PMU_APB */
#define PD_GPU_TOP_CFG		0x0020
#define   PD_FORCE_SHUTDOWN	BIT(25)
#define   PD_DELAY_MASK		GENMASK(23, 0)
#define   PD_DELAYS		0x010101
#define PWR_STATUS0		0x00bc
#define   PD_GPU_TOP_STATE	GENMASK(27, 24)		/* 0 is on */
#define CGM_GPU_MM_EN		0x011c
/* AON_APB */
#define APB_EB0			0x0000
#define   GPU_EB		BIT(27)
/* GPU_APB */
#define GPU_CLK_CTRL		0x04
#define   GPU_CLK_SEL_MASK	GENMASK(2, 0)
#define   GPU_CLK_DIV_MASK	GENMASK(5, 4)

static const struct {
	unsigned long rate;
	u32 sel, gate;
} gpu_sources[] = {
	{ 153600000, 0, BIT(6) },
	{ 256000000, 2, BIT(3) },
	{ 384000000, 5, BIT(5) },
};

struct scx30g_gpu {
	struct generic_pm_domain pd;
	struct clk_hw core;
	struct device *dev;
	void __iomem *base;
	struct regmap *pmu, *aon;
	struct mutex lock;	/* on, source */
	bool on;
	int source;
	struct clk_hw_onecell_data *clks;
};

/* the domain must be on */
static int scx30g_gpu_select(struct scx30g_gpu *gpu)
{
	u32 val;
	int ret;

	ret = sprd_glb_set(gpu->pmu, CGM_GPU_MM_EN,
			   gpu_sources[gpu->source].gate);
	if (ret)
		return ret;
	val = readl(gpu->base + GPU_CLK_CTRL);
	val &= ~(GPU_CLK_SEL_MASK | GPU_CLK_DIV_MASK);
	writel(val | gpu_sources[gpu->source].sel, gpu->base + GPU_CLK_CTRL);
	udelay(100);
	return 0;
}

static void scx30g_gpu_off(struct scx30g_gpu *gpu)
{
	gpu->on = false;
	sprd_glb_clr(gpu->aon, APB_EB0, GPU_EB);
	udelay(10);
	sprd_glb_set(gpu->pmu, PD_GPU_TOP_CFG, PD_FORCE_SHUTDOWN);
}

static int scx30g_gpu_power_on(struct generic_pm_domain *pd)
{
	struct scx30g_gpu *gpu = container_of(pd, struct scx30g_gpu, pd);
	int ret, same = 0, tries;
	u32 val;

	mutex_lock(&gpu->lock);
	ret = regmap_update_bits(gpu->pmu, PD_GPU_TOP_CFG, PD_DELAY_MASK,
				 PD_DELAYS);
	if (!ret)
		ret = sprd_glb_clr(gpu->pmu, PD_GPU_TOP_CFG, PD_FORCE_SHUTDOWN);
	udelay(100);
	if (!ret)
		ret = sprd_glb_set(gpu->aon, APB_EB0, GPU_EB);
	if (ret)
		goto out;

	/* the state has to read "on" three times running, like the vendor */
	for (tries = 0; tries < 2000 && same < 3; tries++) {
		ret = regmap_read(gpu->pmu, PWR_STATUS0, &val);
		if (ret)
			break;
		if (val & PD_GPU_TOP_STATE) {
			same = 0;
			usleep_range(50, 100);
		} else {
			same++;
		}
	}
	if (!ret && same < 3) {
		dev_err(gpu->dev, "no power, state %#x\n", val);
		ret = -ETIMEDOUT;
	}
	if (!ret)
		ret = scx30g_gpu_select(gpu);
	gpu->on = !ret;
out:
	if (ret)
		scx30g_gpu_off(gpu);
	mutex_unlock(&gpu->lock);
	return ret;
}

static int scx30g_gpu_power_off(struct generic_pm_domain *pd)
{
	struct scx30g_gpu *gpu = container_of(pd, struct scx30g_gpu, pd);

	mutex_lock(&gpu->lock);
	scx30g_gpu_off(gpu);
	mutex_unlock(&gpu->lock);
	return 0;
}

static unsigned long scx30g_gpu_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	return gpu_sources[container_of(hw, struct scx30g_gpu,
					core)->source].rate;
}

/* the fastest one that is not faster than asked for */
static int scx30g_gpu_find(unsigned long rate)
{
	int i;

	for (i = ARRAY_SIZE(gpu_sources) - 1; i > 0; i--)
		if (gpu_sources[i].rate <= rate)
			break;
	return i;
}

static long scx30g_gpu_round_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long *parent_rate)
{
	return gpu_sources[scx30g_gpu_find(rate)].rate;
}

static int scx30g_gpu_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct scx30g_gpu *gpu = container_of(hw, struct scx30g_gpu, core);
	int ret = 0;

	mutex_lock(&gpu->lock);
	gpu->source = scx30g_gpu_find(rate);
	if (gpu->on)
		ret = scx30g_gpu_select(gpu);
	mutex_unlock(&gpu->lock);
	return ret;
}

static const struct clk_ops scx30g_gpu_clk_ops = {
	.recalc_rate	= scx30g_gpu_recalc_rate,
	.round_rate	= scx30g_gpu_round_rate,
	.set_rate	= scx30g_gpu_set_rate,
};

static int scx30g_gpu_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name	= "gpu",
		.ops	= &scx30g_gpu_clk_ops,
	};
	struct scx30g_gpu *gpu;
	int ret;

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	gpu->dev = dev;
	gpu->source = scx30g_gpu_find(256000000);
	mutex_init(&gpu->lock);

	gpu->base = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(gpu->base))
		return PTR_ERR(gpu->base);
	gpu->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-pmu-apb");
	gpu->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-aon-apb");
	if (IS_ERR(gpu->pmu) || IS_ERR(gpu->aon))
		return -EINVAL;

	gpu->clks = devm_kzalloc(dev, struct_size(gpu->clks, hws,
						  GPU_CLK_NUM), GFP_KERNEL);
	if (!gpu->clks)
		return -ENOMEM;
	gpu->clks->num = GPU_CLK_NUM;

	gpu->core.init = &init;
	ret = devm_clk_hw_register(dev, &gpu->core);
	if (ret)
		return ret;
	gpu->clks->hws[GPU_CLK_CORE] = &gpu->core;

	/* AON_APB's clock; its gate goes with the power domain */
	gpu->clks->hws[GPU_CLK_BUS] = clk_hw_register_fixed_rate(dev, "gpu-bus",
							NULL, 0, 128000000);
	if (IS_ERR(gpu->clks->hws[GPU_CLK_BUS]))
		return PTR_ERR(gpu->clks->hws[GPU_CLK_BUS]);

	gpu->pd.name = "gpu";
	gpu->pd.power_on = scx30g_gpu_power_on;
	gpu->pd.power_off = scx30g_gpu_power_off;
	/* the boot loader may have left it on; switching it on again is fine */
	ret = pm_genpd_init(&gpu->pd, NULL, true);
	if (ret)
		goto err_clk;
	ret = of_genpd_add_provider_simple(dev->of_node, &gpu->pd);
	if (ret)
		goto err_pd;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					  gpu->clks);
	if (ret)
		goto err_provider;
	return 0;

err_provider:
	of_genpd_del_provider(dev->of_node);
err_pd:
	pm_genpd_remove(&gpu->pd);
err_clk:
	clk_hw_unregister_fixed_rate(gpu->clks->hws[GPU_CLK_BUS]);
	return ret;
}

static const struct of_device_id scx30g_gpu_power_of_match[] = {
	{ .compatible = "sprd,scx30g-gpu-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, scx30g_gpu_power_of_match);

static struct platform_driver scx30g_gpu_power_driver = {
	.probe	= scx30g_gpu_power_probe,
	.driver	= {
		.name			= "scx30g-gpu-power",
		.of_match_table		= scx30g_gpu_power_of_match,
		.suppress_bind_attrs	= true,
	},
};

/* stays once it is loaded: its users cannot do without it */
static int __init scx30g_gpu_power_init(void)
{
	return platform_driver_register(&scx30g_gpu_power_driver);
}
module_init(scx30g_gpu_power_init);

MODULE_DESCRIPTION("Spreadtrum SCX30G GPU power and clock");
MODULE_LICENSE("GPL v2");
