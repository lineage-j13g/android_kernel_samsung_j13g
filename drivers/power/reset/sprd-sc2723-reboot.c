// SPDX-License-Identifier: GPL-2.0
/*
 * Restart and power-off through the Spreadtrum SC2723 PMIC
 *
 * Restart lets the PMIC's own watchdog expire, which resets every rail the
 * way the boot loader expects.  Power-off shuts down all regulators.
 * Sequences from watchdog.c and pm-scx35.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/string.h>

#define SC2723_WDG_LOAD_LOW	0x040
#define SC2723_WDG_LOAD_HIGH	0x044
#define SC2723_WDG_CTRL		0x048
#define   WDG_CNT_EN		BIT(1)
#define   WDG_NEW_VER_EN	BIT(2)
#define   WDG_RST_EN		BIT(3)
#define SC2723_WDG_INT_RAW	0x050
#define   WDG_LOAD_BUSY		BIT(4)
#define SC2723_WDG_CNT_LOW	0x058
#define SC2723_WDG_LOCK		0x060
#define   WDG_UNLOCK_KEY	0xe551
#define WDG_RATE		32768

#define SC2723_MODULE_EN	0x800
#define SC2723_RTC_CLK_EN	0x808
#define   WDG_CLOCK		BIT(2)
#define SC2723_RST_MONITOR	0x924
#define   RESET_REASON_NORMAL	0x40
#define   RESET_REASON_SPECIAL	0x70

#define SC2723_LDO_DCDC_PD	0x810
#define SC2723_LDO_PD_CTRL	0x814
#define SC2723_PWR_WR_PROT	0x950
#define   PWR_WR_PROT_KEY	0x6e7f
#define   PWR_WR_PROT_OPEN	BIT(15)
#define SC2723_SMPL_CTRL0	0x954

struct sc2723_reboot {
	struct device *dev;
	struct regmap *map;
	struct notifier_block restart_nb;
};

static struct sc2723_reboot *sc2723_poweroff;

/* The boot loader finds the reason for a restart here; values as in 3.10. */
static unsigned int sc2723_reset_reason(const char *cmd)
{
	static const struct {
		const char *cmd;
		unsigned int reason;
	} reasons[] = {
		{ "recovery",	0x20 },
		{ "bootloader",	0x30 },
	};
	int i;

	if (!cmd)
		return RESET_REASON_SPECIAL;
	for (i = 0; i < ARRAY_SIZE(reasons); i++)
		if (!strcmp(cmd, reasons[i].cmd))
			return reasons[i].reason;
	return RESET_REASON_NORMAL;
}

static void sc2723_start_watchdog(struct sc2723_reboot *rb)
{
	unsigned int load = WDG_RATE / 20;	/* 50 ms */
	unsigned int val;
	int i;

	regmap_update_bits(rb->map, SC2723_MODULE_EN, WDG_CLOCK, WDG_CLOCK);
	regmap_update_bits(rb->map, SC2723_RTC_CLK_EN, WDG_CLOCK, WDG_CLOCK);
	regmap_write(rb->map, SC2723_WDG_LOCK, WDG_UNLOCK_KEY);
	regmap_write(rb->map, SC2723_WDG_CTRL, WDG_NEW_VER_EN);
	for (i = 0; i < 100; i++) {
		if (regmap_read(rb->map, SC2723_WDG_INT_RAW, &val) ||
		    !(val & WDG_LOAD_BUSY))
			break;
		udelay(10);
	}
	regmap_write(rb->map, SC2723_WDG_LOAD_HIGH, load >> 16);
	regmap_write(rb->map, SC2723_WDG_LOAD_LOW, load & 0xffff);
	regmap_write(rb->map, SC2723_WDG_CTRL,
		     WDG_NEW_VER_EN | WDG_CNT_EN | WDG_RST_EN);
}

static int sc2723_restart(struct notifier_block *nb, unsigned long mode,
			  void *cmd)
{
	struct sc2723_reboot *rb = container_of(nb, struct sc2723_reboot,
						restart_nb);
	unsigned int ctrl = 0, raw = 0, count = 0;
	int i;

	regmap_write(rb->map, SC2723_RST_MONITOR, sc2723_reset_reason(cmd));

	for (i = 0; i < 3; i++) {
		sc2723_start_watchdog(rb);
		mdelay(500);

		regmap_read(rb->map, SC2723_WDG_CTRL, &ctrl);
		regmap_read(rb->map, SC2723_WDG_INT_RAW, &raw);
		regmap_read(rb->map, SC2723_WDG_CNT_LOW, &count);
		dev_emerg(rb->dev, "watchdog did not reset: control %#x, status %#x, count %#x\n",
			  ctrl, raw, count);
	}
	return NOTIFY_DONE;
}

static void sc2723_power_off(void)
{
	struct sc2723_reboot *rb = sc2723_poweroff;
	unsigned int val;
	int i;

	/* do not come back after a short battery contact loss */
	regmap_write(rb->map, SC2723_SMPL_CTRL0, 0);

	regmap_write(rb->map, SC2723_PWR_WR_PROT, PWR_WR_PROT_KEY);
	for (i = 0; i < 100; i++) {
		if (!regmap_read(rb->map, SC2723_PWR_WR_PROT, &val) &&
		    (val & PWR_WR_PROT_OPEN))
			break;
		udelay(10);
	}
	regmap_write(rb->map, SC2723_LDO_PD_CTRL, 0xfff);
	regmap_write(rb->map, SC2723_LDO_DCDC_PD, 0x7fff);

	mdelay(1000);
	dev_emerg(rb->dev, "power-off failed\n");
}

static int sc2723_reboot_probe(struct platform_device *pdev)
{
	struct sc2723_reboot *rb;
	int ret;

	rb = devm_kzalloc(&pdev->dev, sizeof(*rb), GFP_KERNEL);
	if (!rb)
		return -ENOMEM;

	rb->dev = &pdev->dev;
	rb->map = dev_get_regmap(pdev->dev.parent, NULL);
	if (!rb->map)
		return -ENODEV;

	rb->restart_nb.notifier_call = sc2723_restart;
	rb->restart_nb.priority = 192;
	ret = register_restart_handler(&rb->restart_nb);
	if (ret)
		return ret;

	sc2723_poweroff = rb;
	pm_power_off = sc2723_power_off;
	return 0;
}

static const struct of_device_id sc2723_reboot_of_match[] = {
	{ .compatible = "sprd,sc2723-reboot" },
	{ }
};

static struct platform_driver sc2723_reboot_driver = {
	.probe	= sc2723_reboot_probe,
	.driver	= {
		.name			= "sprd-sc2723-reboot",
		.of_match_table		= sc2723_reboot_of_match,
		.suppress_bind_attrs	= true,
	},
};
builtin_platform_driver(sc2723_reboot_driver);
