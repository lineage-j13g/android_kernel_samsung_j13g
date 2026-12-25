// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G SMP and CPU hotplug
 *
 * Based on arch/arm/mach-sc/platsmp.c and hotplug.c of the vendor 3.10
 * kernel.  The Cortex-A7 cluster has neither an SCU register block nor PSCI:
 * the boot CPU hands out the entry address, powers the core's domain and
 * releases its reset.
 */
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/smp.h>

#include <asm/cacheflush.h>
#include <asm/cp15.h>
#include <asm/smp_plat.h>

#include <soc/sprd/glb.h>

/* AP_AHB */
#define AP_AHB_CA7_RST_SET		0x0008
#define AP_AHB_HOLDING_PEN		0x0014
#define AP_AHB_JMP_ADDR_CA7(core)	(0x0018 + (core) * 4)
#define AP_AHB_CA7_STANDBY_STATUS	0x3034

/* PMU_APB */
#define PMU_APB_PD_CA7_CFG(core)	(0x0004 + (core) * 4)
#define   PD_FORCE_SHUTDOWN		BIT(25)
#define   PD_AUTO_SHUTDOWN_EN		BIT(24)
#define   PD_PWR_ON_DLY(x)		((x) << 16)
#define   PD_PWR_ON_SEQ_DLY(x)		((x) << 8)
#define   PD_ISO_ON_DLY(x)		(x)
#define PMU_APB_PWR_STATUS0_DBG		0x00bc
#define   PWR_STATUS_CA7(val, core)	(((val) >> (4 * ((core) + 1))) & 0xf)
#define   PWR_STATUS_OFF		7

#define PEN_CLOSED			-1

extern void sprd_secondary_startup(void);

/* Read by headsmp.S with caches off, so always written through to memory. */
volatile int sprd_pen_release = PEN_CLOSED;

static DEFINE_SPINLOCK(boot_lock);
static struct regmap *ap_ahb, *pmu_apb;

static void sprd_write_pen_release(int val)
{
	sprd_pen_release = val;
	smp_wmb();
	sync_cache_w(&sprd_pen_release);
}

static unsigned int sprd_cpu_to_core(unsigned int cpu)
{
	return MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0);
}

static int sprd_power_up_core(unsigned int core)
{
	unsigned int cfg = PMU_APB_PD_CA7_CFG(core);
	unsigned int val;
	int ret;

	/* hold the core in reset while its power domain comes up */
	regmap_update_bits(ap_ahb, AP_AHB_CA7_RST_SET, BIT(core), BIT(core));

	regmap_write(pmu_apb, cfg, PD_PWR_ON_DLY(4) | PD_PWR_ON_SEQ_DLY(4) |
				   PD_ISO_ON_DLY(4));
	regmap_update_bits(pmu_apb, cfg,
			   PD_AUTO_SHUTDOWN_EN | PD_FORCE_SHUTDOWN,
			   PD_AUTO_SHUTDOWN_EN);
	dsb();
	udelay(1000);

	ret = regmap_read(pmu_apb, cfg, &val);
	if (ret)
		return ret;
	if (val & PD_FORCE_SHUTDOWN)
		return -EIO;

	regmap_update_bits(ap_ahb, AP_AHB_CA7_RST_SET, BIT(core), 0);
	return 0;
}

static void sprd_secondary_init(unsigned int cpu)
{
	/* tell the boot CPU that we are out of the pen */
	sprd_write_pen_release(PEN_CLOSED);

	/* and wait until it has finished with us */
	spin_lock(&boot_lock);
	spin_unlock(&boot_lock);
}

static int sprd_boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	unsigned int core = sprd_cpu_to_core(cpu);
	unsigned long timeout;
	int ret;

	if (!ap_ahb || !pmu_apb)
		return -ENODEV;

	spin_lock(&boot_lock);

	sprd_write_pen_release(core);

	regmap_write(ap_ahb, AP_AHB_JMP_ADDR_CA7(core),
		     __pa_symbol(sprd_secondary_startup));
	regmap_update_bits(ap_ahb, AP_AHB_HOLDING_PEN, BIT(core), BIT(core));

	ret = sprd_power_up_core(core);
	if (ret)
		goto out;

	dsb_sev();

	timeout = jiffies + HZ;
	while (time_before(jiffies, timeout)) {
		smp_rmb();
		if (sprd_pen_release == PEN_CLOSED)
			break;
		udelay(10);
	}
	if (sprd_pen_release != PEN_CLOSED) {
		sprd_write_pen_release(PEN_CLOSED);
		ret = -ETIMEDOUT;
	}
out:
	spin_unlock(&boot_lock);

	if (ret)
		pr_err("CPU%u: core %u did not start: %d\n", cpu, core, ret);
	return ret;
}

static void __init sprd_smp_prepare_cpus(unsigned int max_cpus)
{
	ap_ahb = syscon_regmap_lookup_by_compatible("sprd,scx30g-ap-ahb");
	pmu_apb = syscon_regmap_lookup_by_compatible("sprd,scx30g-pmu-apb");

	if (IS_ERR(ap_ahb) || IS_ERR(pmu_apb)) {
		pr_err("SMP: AP_AHB or PMU_APB registers missing\n");
		ap_ahb = NULL;
		pmu_apb = NULL;
	}
}

#ifdef CONFIG_HOTPLUG_CPU
static void sprd_cpu_die(unsigned int cpu)
{
	v7_exit_coherency_flush(louis);

	/* sprd_cpu_kill() cuts the power once it sees the core in WFI */
	while (1)
		wfi();
}

/* Returns 1 when the core is off, 0 when it could not be stopped. */
static int sprd_cpu_kill(unsigned int cpu)
{
	unsigned int core = sprd_cpu_to_core(cpu);
	unsigned int val;
	int i;

	/* Cutting the power before WFI can hang the interconnect. */
	for (i = 0; i < 20; i++) {
		regmap_read(ap_ahb, AP_AHB_CA7_STANDBY_STATUS, &val);
		if (val & BIT(core))
			break;
		udelay(100);
	}
	if (i == 20) {
		pr_err("CPU%u: core %u never reached WFI\n", cpu, core);
		return 0;
	}

	regmap_update_bits(pmu_apb, PMU_APB_PD_CA7_CFG(core),
			   PD_AUTO_SHUTDOWN_EN | PD_FORCE_SHUTDOWN,
			   PD_FORCE_SHUTDOWN);

	for (i = 0; i < 20; i++) {
		regmap_read(pmu_apb, PMU_APB_PWR_STATUS0_DBG, &val);
		if (PWR_STATUS_CA7(val, core) == PWR_STATUS_OFF) {
			udelay(60);
			return 1;
		}
		udelay(60);
	}

	pr_err("CPU%u: core %u did not power down, status %#x\n",
	       cpu, core, val);
	return 0;
}
#endif

static const struct smp_operations sprd_scx30g_smp_ops __initconst = {
	.smp_prepare_cpus	= sprd_smp_prepare_cpus,
	.smp_secondary_init	= sprd_secondary_init,
	.smp_boot_secondary	= sprd_boot_secondary,
#ifdef CONFIG_HOTPLUG_CPU
	.cpu_kill		= sprd_cpu_kill,
	.cpu_die		= sprd_cpu_die,
#endif
};
CPU_METHOD_OF_DECLARE(sprd_scx30g_smp, "sprd,scx30g-smp",
		      &sprd_scx30g_smp_ops);
