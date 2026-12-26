// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G idle states
 *
 * State 0 stops the core's clock (WFI).  State 1 is "light sleep": once every
 * core waits, the bus clock stops too and the memory controller may put the
 * RAM into self-refresh.  The timers run from the 32 kHz clock and go on.
 *
 * The vendor kernel arms light sleep as soon as one core goes idle.  Here the
 * last core to go idle arms it and the first to wake up undoes it.
 *
 * State 2 is the same with the timers stopped, for suspend-to-idle.
 *
 * State 1 starts disabled: write 0 to cpuN/cpuidle/state1/disable, or boot
 * with cpuidle_sprd_scx30g.light_sleep=1.
 *
 * From cpuidle-scx35.c of the vendor 3.10 kernel.  Its third state only ever
 * did a WFI on this chip, so it is not here.
 */
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <asm/cpuidle.h>
#include <asm/proc-fns.h>

#include <soc/sprd/glb.h>

/* AP_AHB */
#define MCU_PAUSE		0x3004
#define   MCU_LIGHT_SLEEP_EN	BIT(3)
/* AON_APB */
#define APB_EB0			0x0000
#define   CA7_DAP_EB		BIT(30)
/* memory controller */
#define DDR_AUTO_SELF_REFRESH	BIT(0)
#define DDR_AUTO_POWER_DOWN	BIT(1)
#define DDR_MODE_MASK		(DDR_AUTO_SELF_REFRESH | DDR_AUTO_POWER_DOWN)

static struct {
	/*
	 * Lock debugging relies on RCU, which ignores idle cores.  Interrupts
	 * are off here, so the bare lock will do.
	 */
	arch_spinlock_t lock;
	/* mapped directly: regmap traces, which is not allowed in idle */
	void __iomem *ahb, *aon, *ddr_mode;
	unsigned int asleep;
	bool armed;
	u32 saved_mode;
	bool saved_dap;
} idle = {
	.lock = __ARCH_SPIN_LOCK_UNLOCKED,
};

static bool light_sleep;
module_param(light_sleep, bool, 0444);
MODULE_PARM_DESC(light_sleep, "use light sleep from the start");

static void scx30g_light_sleep_arm(void)
{
	/* the debug port keeps the bus awake */
	idle.saved_dap = readl(idle.aon + APB_EB0) & CA7_DAP_EB;
	if (idle.saved_dap)
		writel(CA7_DAP_EB, idle.aon + APB_EB0 + SPRD_GLB_CLR_OFFSET);

	idle.saved_mode = readl(idle.ddr_mode) & DDR_MODE_MASK;
	writel((readl(idle.ddr_mode) & ~DDR_MODE_MASK) | DDR_AUTO_SELF_REFRESH,
	       idle.ddr_mode);

	writel(readl(idle.ahb + MCU_PAUSE) | MCU_LIGHT_SLEEP_EN,
	       idle.ahb + MCU_PAUSE);
	idle.armed = true;
}

static void scx30g_light_sleep_disarm(void)
{
	writel(readl(idle.ahb + MCU_PAUSE) & ~MCU_LIGHT_SLEEP_EN,
	       idle.ahb + MCU_PAUSE);
	writel((readl(idle.ddr_mode) & ~DDR_MODE_MASK) | idle.saved_mode,
	       idle.ddr_mode);
	if (idle.saved_dap)
		writel(CA7_DAP_EB, idle.aon + APB_EB0 + SPRD_GLB_SET_OFFSET);
	idle.armed = false;
}

static int scx30g_enter_light_sleep(struct cpuidle_device *dev,
				    struct cpuidle_driver *drv, int index)
{
	arch_spin_lock(&idle.lock);
	if (++idle.asleep == num_online_cpus())
		scx30g_light_sleep_arm();
	arch_spin_unlock(&idle.lock);

	cpu_do_idle();

	arch_spin_lock(&idle.lock);
	idle.asleep--;
	if (idle.armed)
		scx30g_light_sleep_disarm();
	arch_spin_unlock(&idle.lock);
	return index;
}

static void scx30g_enter_s2idle(struct cpuidle_device *dev,
				struct cpuidle_driver *drv, int index)
{
	scx30g_enter_light_sleep(dev, drv, index);
}

static struct cpuidle_driver scx30g_idle_driver = {
	.name		= "sprd_scx30g_idle",
	.owner		= THIS_MODULE,
	.states		= {
		ARM_CPUIDLE_WFI_STATE,
		{
			.enter			= scx30g_enter_light_sleep,
			.exit_latency		= 100,
			.target_residency	= 1000,
			.name			= "LIGHT",
			.desc			= "light sleep",
		},
		{
			/*
			 * Only for suspend, which ignores these figures: the
			 * governor's latency limit is never this high.
			 */
			.enter			= scx30g_enter_light_sleep,
			.enter_s2idle		= scx30g_enter_s2idle,
			.exit_latency		= INT_MAX,
			.target_residency	= INT_MAX,
			.name			= "SUSPEND",
			.desc			= "light sleep, timers stopped",
		},
	},
	.state_count	= 3,
};

static void __iomem *scx30g_cpuidle_map(struct device *dev, const char *name)
{
	struct device_node *np = of_parse_phandle(dev->of_node, name, 0);
	struct resource res;
	int ret;

	if (!np)
		return NULL;
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	/* the syscon owns the region, so only map it */
	return ret ? NULL : devm_ioremap(dev, res.start, resource_size(&res));
}

static int scx30g_cpuidle_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int cpu, ret;

	idle.ahb = scx30g_cpuidle_map(dev, "sprd,syscon-ap-ahb");
	idle.aon = scx30g_cpuidle_map(dev, "sprd,syscon-aon-apb");
	idle.ddr_mode = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 0));
	if (IS_ERR(idle.ddr_mode))
		return PTR_ERR(idle.ddr_mode);
	if (!idle.ahb || !idle.aon)
		return -EINVAL;

	ret = cpuidle_register(&scx30g_idle_driver, NULL);
	if (ret)
		return ret;
	if (!light_sleep)
		for_each_possible_cpu(cpu)
			per_cpu(cpuidle_dev, cpu).states_usage[1].disable = 1;
	return 0;
}

static const struct of_device_id scx30g_cpuidle_of_match[] = {
	{ .compatible = "sprd,scx30g-idle" },
	{ }
};

static struct platform_driver scx30g_cpuidle_driver = {
	.probe	= scx30g_cpuidle_probe,
	.driver	= {
		.name			= "sprd-scx30g-idle",
		.of_match_table		= scx30g_cpuidle_of_match,
		.suppress_bind_attrs	= true,
	},
};

static int __init scx30g_cpuidle_init(void)
{
	return platform_driver_register(&scx30g_cpuidle_driver);
}
device_initcall(scx30g_cpuidle_init);
