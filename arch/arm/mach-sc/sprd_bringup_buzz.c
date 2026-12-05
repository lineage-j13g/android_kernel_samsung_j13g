/*
 * UART-less bring-up checkpoints using the SC2723 vibrator LDO.
 *
 *   1 short buzz  : .init_machine reached (ADI bus, IRQs, timers alive)
 *   2 short buzzes: late_initcall reached (all built-in drivers probed,
 *                   about to mount rootfs / exec init)
 *
 * The register sequence is the one used by sprd_vibrator_2723.c.  Busy-wait
 * delays are used on purpose so it works before the scheduler is happy.
 * Disable CONFIG_SPRD_BRINGUP_BUZZ once the display console works.
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <mach/hardware.h>
#include <mach/adi.h>
#include <mach/sci_glb_regs.h>

#define ANA_VIBRATOR_CTRL0	(ANA_REGS_GLB_BASE + 0xf8)
#define SLP_LDOVIBR_PD_EN	(0x1 << 9)
#define LDO_VIBR_PD		(0x1 << 8)
#define LDO_VIBR_V		(0xD2)

static void sprd_buzz(int times)
{
	sci_adi_write(ANA_REG_GLB_RTC_CLK_EN, BIT_RTC_VIBR_EN, BIT_RTC_VIBR_EN);
	sci_adi_clr(ANA_VIBRATOR_CTRL0, 0xFF);
	sci_adi_write(ANA_VIBRATOR_CTRL0, LDO_VIBR_V, LDO_VIBR_V);
	while (times--) {
		sci_adi_clr(ANA_VIBRATOR_CTRL0, LDO_VIBR_PD | SLP_LDOVIBR_PD_EN);
		mdelay(150);
		sci_adi_set(ANA_VIBRATOR_CTRL0, LDO_VIBR_PD | SLP_LDOVIBR_PD_EN);
		mdelay(250);
	}
}

void __init sprd_bringup_buzz_machine(void)
{
	pr_info("bringup: checkpoint 1 (init_machine)\n");
	sprd_buzz(1);
}

static int __init sprd_bringup_buzz_late(void)
{
	pr_info("bringup: checkpoint 2 (late_initcall)\n");
	sprd_buzz(2);
	return 0;
}
late_initcall_sync(sprd_bringup_buzz_late);
