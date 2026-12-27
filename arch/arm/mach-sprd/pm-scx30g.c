// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G deep sleep ("mem" with mem_sleep set to "deep")
 *
 * How much goes off depends on the parameter "depth":
 *
 *   0  the CPUs only wait: the DMA controller keeps the rest awake
 *   1  the CPU cluster loses its power, PLLs stop, RAM refreshes itself
 *   2  and the 26 MHz crystal stops
 *   3  and the PMIC lowers the core voltage and saves power itself
 *
 * Peripherals and the memory controller always keep their power, unlike in
 * the vendor kernel: there the modem processor sets the RAM up again, and it
 * does not run here.
 *
 * Suspend-to-idle stays the default, see mem_sleep_default=.
 *
 * A trace in on-chip RAM survives a reset.  If the last sleep did not end
 * well, "last_failure" says how far it got.
 *
 * Register sequence from pm-scx35.c of the vendor 3.10 kernel.
 */
#define pr_fmt(fmt) "scx30g-pm: " fmt

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>
#include <linux/suspend.h>

#include <asm/cacheflush.h>
#include <asm/cp15.h>
#include <asm/suspend.h>

#include <soc/sprd/glb.h>

/* AP_AHB */
#define AHB_EB			0x0000
#define   AHB_EB_IDLE		GENMASK(12, 0)	/* off while asleep */
#define   AHB_EB_DMA		BIT(5)
#define AP_SYS_FORCE_SLEEP	0x000c
#define   AP_PERI_FORCE_SLP	BIT(1)
#define AP_SYS_AUTO_SLEEP	0x0010
#define   AP_AUTO_SLEEP		0x3b
#define CA7_CKG_CFG		0x3000
#define   CA7_CLK_SEL		GENMASK(2, 0)	/* 0: 26 MHz */
#define MCU_PAUSE		0x3004
#define   MCU_DEEP_SLEEP_EN	BIT(2)
#define   MCU_LIGHT_SLEEP_EN	BIT(3)
#define   MCU_SLEEP_FOLLOW_CA7	BIT(4)
/* AP_APB */
#define APB_EB			0x0000
#define   APB_EB_KEEP		(GENMASK(22, 19) | BIT(14) | BIT(13))
/* AON_APB */
#define AON_EB0			0x0000
#define   AON_EB0_IDLE		(BIT(30) | BIT(12))	/* debug, AP_TMR0 */
#define AON_EB1			0x0004
#define   AON_EB1_IDLE		(BIT(11) | BIT(10) | BIT(9)) /* AP_TMR1-2 */
/* PMU_APB */
#define PD_CA7_TOP		0x0000
#define PD_CA7_C0		0x0004
#define PD_AP_SYS		0x0018
#define PD_PUB_SYS		0x006c
#define   PD_AUTO_SHUTDOWN_EN	BIT(24)
#define AP_WAKEUP_POR		0x0064
#define SLEEP_CTRL		0x00cc
#define   AP_SLEEP_XTL_ON	BIT(8)
#define PWR_STATUS0		0x00bc
#define PWR_STATUS3		0x00c8
#define DDR_SLEEP_CTRL		0x00d0
#define SLEEP_STATUS		0x00d4
#define CA7_C0_CFG		0x00e8		/* 0: reset vector at 0 */
/* memory controller */
#define DDR_AUTO_SELF_REFRESH	BIT(0)
#define DDR_AUTO_POWER_DOWN	BIT(1)
/* PMIC: supplies that go off while the chip sleeps */
#define SC2723_PWR_SLP_CTRL0	0x890
#define   SLP0_LDOS		(BIT(8) | GENMASK(6, 0))
#define   SLP0_DCDC_ARM		BIT(9)
#define SC2723_PWR_SLP_CTRL1	0x894
#define   SLP1_LDOS		(BIT(9) | GENMASK(8, 0))
#define SC2723_PWR_SLP_CTRL2	0x898
#define   SLP2_DCDC_LOW_POWER	GENMASK(12, 9)	/* core, RAM, ARM, GEN */
#define SC2723_DCDC_SLP_CTRL0	0x8a8
#define   CORE_SLP_OUT_STEP_EN	BIT(1)
#define SC2723_DCDC_SLP_CTRL1	0x8ac		/* core voltage asleep */
#define   CORE_SLP_VOL(vol)	(((vol) & 0x1f) << 5 | ((vol) >> 5 & 0x1f))
#define   CORE_SLP_VOL_MASK	GENMASK(9, 0)
#define SC2723_DCDC_CORE_VOL	0xa00
#define SC2723_XTL_WAIT_CTRL	0x8e8
#define   SLP_XTLBUF_PD_EN	BIT(9)

/* on-chip RAM: the reset vector, then our code where the vendor has it */
#define IRAM_SIZE		0x600
#define IRAM_VECTOR_WORDS	64
#define IRAM_CODE		0x400

/* the vendor's place for it; the assembly part writes here, too */
#define IRAM_TRACE		0xfb0
#define IRAM_MAP_SIZE		0x1000
#define   TRACE_ASLEEP		0x12345678
#define   TRACE_CPU_BACK	0x55555555	/* in on-chip RAM */
#define   TRACE_KERNEL_BACK	0x66666666
#define   TRACE_DONE		0xaaaaaaaa
#define   TRACE_NOT_READ	0xdeadbeef

#define ARM_NOP			0xe320f000
#define ARM_LDR_PC_NEXT		0xe51ff004	/* ldr pc, [pc, #-4] */

extern char scx30g_iram_sleep[], scx30g_iram_resume[], scx30g_iram_end[];
extern void scx30g_cpu_resume(void);

enum { DEPTH_WAIT, DEPTH_PLL, DEPTH_CRYSTAL, DEPTH_PMIC };

static struct {
	void __iomem *ahb, *apb, *aon, *pmu, *ddr_mode, *iram;
	void (*sleep)(void);
	struct regmap *pmic;
	unsigned int depth;
	bool pmic_saved;
	unsigned int slp0, slp2, dcdc0, dcdc1;	/* as the boot loader left them */
	u32 vector[IRAM_VECTOR_WORDS];
} pm;

static unsigned int depth;
module_param(depth, uint, 0644);
MODULE_PARM_DESC(depth, "0: CPUs wait, 1: CPUs and PLLs off, 2: crystal, too, 3: low voltage, too");

static char last_failure[80] = "none";
module_param_string(last_failure, last_failure, sizeof(last_failure), 0444);
MODULE_PARM_DESC(last_failure, "how far a deep sleep got that ended in a reset");

static unsigned int powered_down, woken_early;
module_param(powered_down, uint, 0444);
MODULE_PARM_DESC(powered_down, "deep sleeps in which the CPU lost its power");
module_param(woken_early, uint, 0444);
MODULE_PARM_DESC(woken_early, "deep sleeps that ended before that");

static void glb_set(void __iomem *reg, u32 bits)
{
	writel(bits, reg + SPRD_GLB_SET_OFFSET);
}

static void glb_clr(void __iomem *reg, u32 bits)
{
	writel(bits, reg + SPRD_GLB_CLR_OFFSET);
}

static void scx30g_trace(u32 step)
{
	writel(step, pm.iram + IRAM_TRACE);
	readl(pm.iram + IRAM_TRACE);
}

static int scx30g_deep_sleep_finish(unsigned long unused)
{
	v7_exit_coherency_flush(all);
	pm.sleep();

	/* an interrupt was faster; the caches are empty but clean */
	set_auxcr(get_auxcr() | BIT(6));	/* coherency */
	isb();
	set_cr(get_cr() | CR_C);
	return 1;
}

static int scx30g_enter_deep_sleep(void)
{
	static const u16 pd[] = { PD_CA7_TOP, PD_CA7_C0, PD_AP_SYS, PD_PUB_SYS };
	u32 ahb_eb, apb_eb, aon_eb0, aon_eb1, auto_sleep, force_sleep, pause;
	bool pll_off = pm.depth >= DEPTH_PLL;
	u32 ckg, por, sleep_ctrl, c0_cfg, ddr, pd_saved[ARRAY_SIZE(pd)];
	int i, ret;

	ahb_eb = readl(pm.ahb + AHB_EB);
	force_sleep = readl(pm.ahb + AP_SYS_FORCE_SLEEP);
	auto_sleep = readl(pm.ahb + AP_SYS_AUTO_SLEEP);
	ckg = readl(pm.ahb + CA7_CKG_CFG);
	pause = readl(pm.ahb + MCU_PAUSE);
	apb_eb = readl(pm.apb + APB_EB);
	aon_eb0 = readl(pm.aon + AON_EB0);
	aon_eb1 = readl(pm.aon + AON_EB1);
	por = readl(pm.pmu + AP_WAKEUP_POR);
	sleep_ctrl = readl(pm.pmu + SLEEP_CTRL);
	c0_cfg = readl(pm.pmu + CA7_C0_CFG);
	ddr = readl(pm.ddr_mode);
	for (i = 0; i < ARRAY_SIZE(pd); i++)
		pd_saved[i] = readl(pm.pmu + pd[i]);
	for (i = 0; i < IRAM_VECTOR_WORDS; i++)
		pm.vector[i] = readl_relaxed(pm.iram + i * 4);

	pr_info("depth %u: power %08x %08x, sleep %08x %08x, ddr %08x %08x, domains %08x %08x %08x %08x, clocks %08x %08x %08x %08x, cpu %08x %08x\n",
		pm.depth, readl(pm.pmu + PWR_STATUS0),
		readl(pm.pmu + PWR_STATUS3), sleep_ctrl,
		readl(pm.pmu + SLEEP_STATUS), readl(pm.pmu + DDR_SLEEP_CTRL),
		ddr, pd_saved[0], pd_saved[1], pd_saved[2], pd_saved[3],
		ahb_eb, apb_eb, aon_eb0, aon_eb1, ckg, pause);

	/* wake up through our code in on-chip RAM */
	for (i = 0; i < IRAM_VECTOR_WORDS - 2; i++)
		writel_relaxed(ARM_NOP, pm.iram + i * 4);
	writel_relaxed(ARM_LDR_PC_NEXT, pm.iram + i++ * 4);
	writel_relaxed(IRAM_CODE + (scx30g_iram_resume - scx30g_iram_sleep),
		       pm.iram + i * 4);
	writel(BIT(0), pm.pmu + AP_WAKEUP_POR);
	writel(0, pm.pmu + CA7_C0_CFG);

	/* what loses its power: only the CPUs */
	writel(pd_saved[0] | PD_AUTO_SHUTDOWN_EN, pm.pmu + PD_CA7_TOP);
	writel(pd_saved[1] | PD_AUTO_SHUTDOWN_EN, pm.pmu + PD_CA7_C0);
	writel(pd_saved[2] & ~PD_AUTO_SHUTDOWN_EN, pm.pmu + PD_AP_SYS);
	writel(pd_saved[3] & ~PD_AUTO_SHUTDOWN_EN, pm.pmu + PD_PUB_SYS);
	writel(pm.depth >= DEPTH_CRYSTAL ? sleep_ctrl & ~AP_SLEEP_XTL_ON :
	       sleep_ctrl | AP_SLEEP_XTL_ON, pm.pmu + SLEEP_CTRL);

	glb_clr(pm.aon + AON_EB0, aon_eb0 & AON_EB0_IDLE);
	glb_clr(pm.aon + AON_EB1, aon_eb1 & AON_EB1_IDLE);
	if (pll_off) {
		/* nothing may ask for a clock */
		glb_clr(pm.ahb + AHB_EB, ahb_eb & AHB_EB_IDLE);
		glb_clr(pm.apb + APB_EB, apb_eb & ~APB_EB_KEEP);
		glb_set(pm.ahb + AP_SYS_FORCE_SLEEP, AP_PERI_FORCE_SLP);
		glb_set(pm.ahb + AP_SYS_AUTO_SLEEP, AP_AUTO_SLEEP);
		writel((ddr & ~DDR_AUTO_POWER_DOWN) | DDR_AUTO_SELF_REFRESH,
		       pm.ddr_mode);
	} else {
		/* a running bus master keeps the rest awake */
		glb_set(pm.ahb + AHB_EB, AHB_EB_DMA);
	}

	/* the PLL may not be back yet when the CPU is */
	writel(ckg & ~CA7_CLK_SEL, pm.ahb + CA7_CKG_CFG);
	writel(pause | MCU_DEEP_SLEEP_EN |
	       (pll_off ? MCU_LIGHT_SLEEP_EN | MCU_SLEEP_FOLLOW_CA7 : 0),
	       pm.ahb + MCU_PAUSE);
	/* reach the registers before the CPU stops */
	readl(pm.ahb + MCU_PAUSE);

	writel(pm.depth, pm.iram + IRAM_TRACE + 4);
	writel(TRACE_NOT_READ, pm.iram + IRAM_TRACE + 8);
	scx30g_trace(TRACE_ASLEEP);

	ret = cpu_suspend(0, scx30g_deep_sleep_finish);

	scx30g_trace(TRACE_KERNEL_BACK);
	writel(pause, pm.ahb + MCU_PAUSE);
	writel(ddr, pm.ddr_mode);
	glb_set(pm.aon + AON_EB0, aon_eb0 & AON_EB0_IDLE);
	glb_set(pm.aon + AON_EB1, aon_eb1 & AON_EB1_IDLE);
	udelay(500);
	writel(ckg, pm.ahb + CA7_CKG_CFG);
	writel(auto_sleep, pm.ahb + AP_SYS_AUTO_SLEEP);
	writel(force_sleep, pm.ahb + AP_SYS_FORCE_SLEEP);
	writel(ahb_eb, pm.ahb + AHB_EB);
	glb_set(pm.apb + APB_EB, apb_eb & ~APB_EB_KEEP);
	writel(sleep_ctrl, pm.pmu + SLEEP_CTRL);
	for (i = 0; i < ARRAY_SIZE(pd); i++)
		writel(pd_saved[i], pm.pmu + pd[i]);
	writel(c0_cfg, pm.pmu + CA7_C0_CFG);
	writel(por, pm.pmu + AP_WAKEUP_POR);
	for (i = 0; i < IRAM_VECTOR_WORDS; i++)
		writel_relaxed(pm.vector[i], pm.iram + i * 4);

	if (ret)
		woken_early++;
	else
		powered_down++;
	scx30g_trace(TRACE_DONE);
	return 0;
}

/* Has the last sleep before this boot ended in a reset? */
static void __init scx30g_read_trace(void)
{
	u32 step = readl(pm.iram + IRAM_TRACE);
	u32 ram = readl(pm.iram + IRAM_TRACE + 8);
	const char *how;

	switch (step) {
	case TRACE_ASLEEP:
		how = "the CPU never came back";
		break;
	case TRACE_CPU_BACK:
		how = ram == TRACE_NOT_READ ? "RAM did not answer" :
		      ram == readl((void __iomem *)scx30g_cpu_resume) ?
		      "the kernel did not come back" : "RAM was damaged";
		break;
	case TRACE_KERNEL_BACK:
		how = "stuck while clocks were restored";
		break;
	default:
		return;
	}
	snprintf(last_failure, sizeof(last_failure), "depth %u: %s (%08x)",
		 readl(pm.iram + IRAM_TRACE + 4), how, ram);
	pr_warn("last deep sleep failed, %s\n", last_failure);
	scx30g_trace(TRACE_DONE);
}

/* the PMIC driver starts later than we do */
static struct regmap *scx30g_pm_find_pmic(void)
{
	struct device_node *np;
	struct platform_device *pdev;

	np = of_find_compatible_node(NULL, NULL, "sprd,scx30g-sc2723");
	pdev = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	return pdev ? dev_get_regmap(&pdev->dev, NULL) : NULL;
}

static int scx30g_pm_save_pmic(void)
{
	int ret;

	if (pm.pmic_saved)
		return 0;
	ret = regmap_read(pm.pmic, SC2723_PWR_SLP_CTRL0, &pm.slp0);
	if (!ret)
		ret = regmap_read(pm.pmic, SC2723_PWR_SLP_CTRL2, &pm.slp2);
	if (!ret)
		ret = regmap_read(pm.pmic, SC2723_DCDC_SLP_CTRL0, &pm.dcdc0);
	if (!ret)
		ret = regmap_read(pm.pmic, SC2723_DCDC_SLP_CTRL1, &pm.dcdc1);
	pm.pmic_saved = !ret;
	return ret;
}

/*
 * What the PMIC does while the chip sleeps.  Whatever LDO has power now keeps
 * it: drivers do not expect to lose theirs.
 */
static int scx30g_pm_begin(suspend_state_t state)
{
	unsigned int slp0, slp2, dcdc0, dcdc1, vol;
	int ret;

	if (!pm.pmic)
		pm.pmic = scx30g_pm_find_pmic();
	if (!pm.pmic)
		return -ENODEV;
	ret = scx30g_pm_save_pmic();
	if (!ret)
		ret = regmap_read(pm.pmic, SC2723_DCDC_CORE_VOL, &vol);
	if (ret)
		return ret;

	pm.depth = min_t(unsigned int, READ_ONCE(depth), DEPTH_PMIC);
	slp0 = pm.slp0 & ~SLP0_LDOS;
	slp2 = pm.slp2;
	dcdc0 = pm.dcdc0;
	dcdc1 = pm.dcdc1;
	if (pm.depth < DEPTH_PMIC) {
		slp0 &= ~SLP0_DCDC_ARM;
		slp2 &= ~SLP2_DCDC_LOW_POWER;
		dcdc0 &= ~CORE_SLP_OUT_STEP_EN;
		dcdc1 = (dcdc1 & ~CORE_SLP_VOL_MASK) | CORE_SLP_VOL(vol);
	}

	ret = regmap_write(pm.pmic, SC2723_PWR_SLP_CTRL0, slp0);
	if (!ret)
		ret = regmap_update_bits(pm.pmic, SC2723_PWR_SLP_CTRL1,
					 SLP1_LDOS, 0);
	if (!ret)
		ret = regmap_write(pm.pmic, SC2723_PWR_SLP_CTRL2, slp2);
	if (!ret)
		ret = regmap_write(pm.pmic, SC2723_DCDC_SLP_CTRL1, dcdc1);
	if (!ret)
		ret = regmap_write(pm.pmic, SC2723_DCDC_SLP_CTRL0, dcdc0);
	if (!ret)
		ret = regmap_update_bits(pm.pmic, SC2723_XTL_WAIT_CTRL,
					 SLP_XTLBUF_PD_EN, 0);
	return ret;
}

static int scx30g_pm_enter(suspend_state_t state)
{
	return scx30g_enter_deep_sleep();
}

static const struct platform_suspend_ops scx30g_pm_ops = {
	.valid	= suspend_valid_only_mem,
	.begin	= scx30g_pm_begin,
	.enter	= scx30g_pm_enter,
};

static void __iomem * __init scx30g_pm_map(const char *compatible)
{
	struct device_node *np;
	void __iomem *base;

	np = of_find_compatible_node(NULL, NULL, compatible);
	base = np ? of_iomap(np, 0) : NULL;
	of_node_put(np);
	return base;
}

static int __init scx30g_pm_init(void)
{
	size_t len = scx30g_iram_end - scx30g_iram_sleep;
	struct device_node *np;
	void __iomem *code;
	struct resource res;

	np = of_find_compatible_node(NULL, NULL, "sprd,scx30g-iram");
	if (!np)
		return 0;
	if (of_address_to_resource(np, 0, &res) || resource_size(&res) <
	    IRAM_MAP_SIZE || IRAM_CODE + len > IRAM_SIZE)
		return -EINVAL;
	of_node_put(np);

	pm.ahb = scx30g_pm_map("sprd,scx30g-ap-ahb");
	pm.apb = scx30g_pm_map("sprd,scx30g-ap-apb");
	pm.aon = scx30g_pm_map("sprd,scx30g-aon-apb");
	pm.pmu = scx30g_pm_map("sprd,scx30g-pmu-apb");
	pm.ddr_mode = scx30g_pm_map("sprd,scx30g-idle");
	pm.iram = ioremap(res.start, IRAM_MAP_SIZE);
	/*
	 * Only to run the code, never to write.  It has to be cacheable, or the
	 * instructions after WFI would come over the bus after all.
	 */
	code = __arm_ioremap_exec(res.start, IRAM_MAP_SIZE, true);
	if (!pm.ahb || !pm.apb || !pm.aon || !pm.pmu ||
	    !pm.ddr_mode || !pm.iram || !code) {
		pr_err("something is missing, no deep sleep\n");
		return -ENODEV;
	}

	memcpy_toio(pm.iram + IRAM_CODE, scx30g_iram_sleep, len);
	writel(__pa_symbol(scx30g_cpu_resume), pm.iram + IRAM_CODE + len - 4);
	pm.sleep = (void *)(code + IRAM_CODE);
	flush_icache_range((unsigned long)pm.sleep,
			   (unsigned long)pm.sleep + len);

	scx30g_read_trace();
	suspend_set_ops(&scx30g_pm_ops);
	return 0;
}
late_initcall(scx30g_pm_init);
