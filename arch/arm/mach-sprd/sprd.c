// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G family (SC7727S) machine support
 *
 * Interrupt controllers, timers and clocks are ordinary DT-probed drivers.
 * This file only holds what has no other home: the machine name that vendor
 * userspace reads from /proc/cpuinfo, and the device names it expects.
 */
#include <linux/init.h>
#include <linux/of_platform.h>

#include <asm/mach/arch.h>

/*
 * Android's fstab and by-name links use /dev/block/platform/sprd-sdhci.3/,
 * so these controllers keep the names they have in the vendor kernel.
 */
static const struct of_dev_auxdata sprd_scx30g_auxdata[] __initconst = {
	OF_DEV_AUXDATA("sprd,scx30g-sdhci", 0x20300000, "sprd-sdhci.0", NULL),
	OF_DEV_AUXDATA("sprd,scx30g-sdhci", 0x20400000, "sprd-sdhci.1", NULL),
	OF_DEV_AUXDATA("sprd,scx30g-sdhci", 0x20500000, "sprd-sdhci.2", NULL),
	OF_DEV_AUXDATA("sprd,scx30g-sdhci", 0x20600000, "sprd-sdhci.3", NULL),
	{ /* sentinel */ }
};

static void __init sprd_scx30g_init_machine(void)
{
	of_platform_default_populate(NULL, sprd_scx30g_auxdata, NULL);
}

static const char * const sprd_scx30g_dt_compat[] __initconst = {
	"sprd,sc7727s",
	"sprd,sc8830",
	NULL
};

DT_MACHINE_START(SPRD_SCX30G, "sc8830")
	.init_machine	= sprd_scx30g_init_machine,
	.dt_compat	= sprd_scx30g_dt_compat,
MACHINE_END
