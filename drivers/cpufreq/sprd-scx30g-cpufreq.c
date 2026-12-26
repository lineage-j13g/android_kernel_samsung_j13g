// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G CPU clock
 *
 * Both cores share one clock, which comes from TDPLL (fixed, 768 MHz) or from
 * MPLL.  MPLL loses lock while it is reprogrammed, so the cores run from TDPLL
 * meanwhile.  That is safe at any voltage of the table, because 768 MHz is its
 * lowest step.
 *
 * This file provides the clock; "cpufreq-dt" waits for it and does the rest,
 * including raising the voltage before the clock and lowering it after.  The
 * steps and their voltages are in the device tree.
 *
 * Registers and formulas from clk-sc.c and cpufreq-scx35.c of the vendor 3.10
 * kernel.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpu.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include <soc/sprd/glb.h>

/* AP_AHB */
#define CA7_CKG_CFG		0x3000
#define   CKG_SEL_MASK		GENMASK(2, 0)
#define   CKG_SEL_TDPLL		3
#define   CKG_SEL_MPLL		6
#define   CKG_DIV_MASK		GENMASK(6, 4)
/* AON_APB */
#define MPLL_CFG1		0x3070
#define   MPLL_KINT_SHIFT	12
#define   MPLL_NINT_MASK	GENMASK(5, 0)
#define   MPLL_RATE_MASK	(GENMASK(31, MPLL_KINT_SHIFT) | MPLL_NINT_MASK)
/* PMU_APB */
#define MPLL_REL_CFG		0x0094
#define   MPLL_AP_SEL		BIT(0)

#define KHZ_PER_REF		26000
#define TDPLL_KHZ		768000
#define MPLL_MIN_KHZ		1000000
#define MPLL_MAX_KHZ		1200000

struct scx30g_cpu {
	struct clk_hw hw;
	struct device *dev;
	struct regmap *ahb, *aon, *pmu;
};

static struct scx30g_cpu *to_scx30g_cpu(struct clk_hw *hw)
{
	return container_of(hw, struct scx30g_cpu, hw);
}

/* 26 MHz * (NINT + KINT / 2^20), to the nearest 10 kHz like the vendor */
static unsigned int mpll_khz(u32 cfg)
{
	u64 frac = (u64)(cfg >> MPLL_KINT_SHIFT) * (KHZ_PER_REF / 10);

	return (cfg & MPLL_NINT_MASK) * KHZ_PER_REF +
	       (u32)((frac + BIT(19)) >> 20) * 10;
}

static u32 mpll_cfg(unsigned int khz)
{
	u32 n = khz / KHZ_PER_REF;
	u64 k = (u64)(khz % KHZ_PER_REF) << 20;

	k += KHZ_PER_REF / 2;
	do_div(k, KHZ_PER_REF);
	return ((u32)k << MPLL_KINT_SHIFT) | n;
}

static int scx30g_cpu_select(struct scx30g_cpu *cpu, u32 sel)
{
	u32 val;
	int ret;

	ret = regmap_update_bits(cpu->ahb, CA7_CKG_CFG, CKG_SEL_MASK, sel);
	if (!ret)
		ret = regmap_read(cpu->ahb, CA7_CKG_CFG, &val);
	if (ret)
		return ret;
	return (val & CKG_SEL_MASK) == sel ? 0 : -EIO;
}

static unsigned long scx30g_cpu_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct scx30g_cpu *cpu = to_scx30g_cpu(hw);
	unsigned int khz;
	u32 ckg, cfg;

	if (regmap_read(cpu->ahb, CA7_CKG_CFG, &ckg) ||
	    regmap_read(cpu->aon, MPLL_CFG1, &cfg))
		return 0;

	switch (ckg & CKG_SEL_MASK) {
	case CKG_SEL_TDPLL:
		khz = TDPLL_KHZ;
		break;
	case CKG_SEL_MPLL:
		khz = mpll_khz(cfg);
		break;
	default:
		return 0;
	}
	return khz / (((ckg & CKG_DIV_MASK) >> 4) + 1) * 1000UL;
}

static long scx30g_cpu_round_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long *parent_rate)
{
	unsigned int khz = rate / 1000;

	if (khz < MPLL_MIN_KHZ)
		return TDPLL_KHZ * 1000UL;
	return min_t(unsigned int, khz, MPLL_MAX_KHZ) * 1000UL;
}

static int scx30g_cpu_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct scx30g_cpu *cpu = to_scx30g_cpu(hw);
	unsigned int khz = rate / 1000, old_khz;
	u32 cfg, val;
	int ret;

	ret = scx30g_cpu_select(cpu, CKG_SEL_TDPLL);
	if (ret || khz == TDPLL_KHZ)
		return ret;
	if (khz < MPLL_MIN_KHZ || khz > MPLL_MAX_KHZ)
		return -EINVAL;

	/* the PLL's own power request; the boot loader leaves it set */
	ret = regmap_read(cpu->pmu, MPLL_REL_CFG, &val);
	if (ret)
		return ret;
	if (!(val & MPLL_AP_SEL)) {
		ret = sprd_glb_set(cpu->pmu, MPLL_REL_CFG, MPLL_AP_SEL);
		if (ret)
			return ret;
		usleep_range(500, 1000);
	}

	ret = regmap_read(cpu->aon, MPLL_CFG1, &val);
	if (ret)
		return ret;
	old_khz = mpll_khz(val);
	cfg = (val & ~MPLL_RATE_MASK) | mpll_cfg(khz);
	if (cfg != val) {
		ret = regmap_write(cpu->aon, MPLL_CFG1, cfg);
		if (!ret)
			ret = regmap_read(cpu->aon, MPLL_CFG1, &val);
		if (ret)
			return ret;
		if (val != cfg)
			return -EIO;	/* stay on TDPLL */
		/*
		 * There is no lock bit.  The vendor waits 50 us for each
		 * 100 MHz; add 100 us to that.
		 */
		val = 100 + abs((int)khz - (int)old_khz) / 2000;
		usleep_range(val, val + 100);
	}

	return scx30g_cpu_select(cpu, CKG_SEL_MPLL);
}

static const struct clk_ops scx30g_cpu_clk_ops = {
	.recalc_rate	= scx30g_cpu_recalc_rate,
	.round_rate	= scx30g_cpu_round_rate,
	.set_rate	= scx30g_cpu_set_rate,
};

/*
 * Leave the clock alone unless everything looks as the boot loader is known
 * to set it up: a phone that stays at one speed is better than one that hangs.
 */
static int scx30g_cpu_check(struct scx30g_cpu *cpu, struct device *cpu_dev)
{
	struct regulator *vdd;
	unsigned int khz;
	u32 ckg, rel;
	int ret, uv;

	vdd = regulator_get_optional(cpu_dev, "cpu");
	if (IS_ERR(vdd))
		return PTR_ERR(vdd);
	uv = regulator_get_voltage(vdd);
	regulator_put(vdd);

	ret = regmap_read(cpu->ahb, CA7_CKG_CFG, &ckg);
	if (!ret)
		ret = regmap_read(cpu->pmu, MPLL_REL_CFG, &rel);
	if (ret)
		return ret;
	khz = scx30g_cpu_recalc_rate(&cpu->hw, 0) / 1000;

	dev_info(cpu->dev, "boot loader left %u MHz at %d mV (%#x, %#x)\n",
		 khz / 1000, uv / 1000, ckg, rel);
	if (ckg & CKG_DIV_MASK || khz < TDPLL_KHZ || khz > MPLL_MAX_KHZ ||
	    uv < 900000 || uv > 1100000) {
		dev_err(cpu->dev, "unexpected, CPU speed stays fixed\n");
		return -ENODEV;
	}
	return 0;
}

static int scx30g_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *cpu_dev = get_cpu_device(0);
	struct clk_init_data init = {
		.name	= "cpu",
		.ops	= &scx30g_cpu_clk_ops,
		.flags	= CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE,
	};
	struct scx30g_cpu *cpu;
	int ret;

	if (!cpu_dev)
		return -ENODEV;
	cpu = devm_kzalloc(dev, sizeof(*cpu), GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	cpu->dev = dev;

	cpu->ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-ap-ahb");
	cpu->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-aon-apb");
	cpu->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-pmu-apb");
	if (IS_ERR(cpu->ahb) || IS_ERR(cpu->aon) || IS_ERR(cpu->pmu))
		return -EINVAL;

	ret = scx30g_cpu_check(cpu, cpu_dev);
	if (ret)
		return ret;

	cpu->hw.init = &init;
	ret = devm_clk_hw_register(dev, &cpu->hw);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &cpu->hw);
}

static const struct of_device_id scx30g_cpufreq_of_match[] = {
	{ .compatible = "sprd,scx30g-cpu-clk" },
	{ }
};

static struct platform_driver scx30g_cpufreq_driver = {
	.probe	= scx30g_cpufreq_probe,
	.driver	= {
		.name			= "sprd-scx30g-cpufreq",
		.of_match_table		= scx30g_cpufreq_of_match,
		.suppress_bind_attrs	= true,
	},
};

static int __init scx30g_cpufreq_init(void)
{
	return platform_driver_register(&scx30g_cpufreq_driver);
}
device_initcall(scx30g_cpufreq_init);
