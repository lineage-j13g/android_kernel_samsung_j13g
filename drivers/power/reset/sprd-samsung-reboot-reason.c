// SPDX-License-Identifier: GPL-2.0
/*
 * Reboot reason for Samsung's boot loader on Spreadtrum SoCs
 *
 * The boot loader reads two words ("INFORM2" and "INFORM3") that survive a
 * reset in on-chip memory.  Values from sec-reboot.c of the vendor kernel.
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/string.h>

#define INFORM2			0x0
#define   INFORM2_NO_CHARGE_MODE	0x12345678
#define INFORM3			0x4
#define   INFORM3_REBOOT(mode)	(0x12345670 | (mode))

static void __iomem *inform;

static const struct {
	const char *cmd;
	u32 mode;
} reboot_modes[] = {
	{ "download",	1 },
	{ "upload",	2 },
	{ "recovery",	4 },
	{ "fota",	5 },
};

static int samsung_reboot_notify(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	const char *cmd = data;
	u32 mode = 0;
	int i;

	for (i = 0; cmd && i < ARRAY_SIZE(reboot_modes); i++)
		if (!strcmp(cmd, reboot_modes[i].cmd))
			mode = reboot_modes[i].mode;

	writel(INFORM2_NO_CHARGE_MODE, inform + INFORM2);
	writel(INFORM3_REBOOT(mode), inform + INFORM3);
	return NOTIFY_DONE;
}

static struct notifier_block samsung_reboot_nb = {
	.notifier_call = samsung_reboot_notify,
};

static int samsung_reboot_reason_probe(struct platform_device *pdev)
{
	struct resource *res;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	inform = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(inform))
		return PTR_ERR(inform);

	return register_reboot_notifier(&samsung_reboot_nb);
}

static const struct of_device_id samsung_reboot_reason_of_match[] = {
	{ .compatible = "samsung,sprd-reboot-reason" },
	{ }
};

static struct platform_driver samsung_reboot_reason_driver = {
	.probe	= samsung_reboot_reason_probe,
	.driver	= {
		.name			= "sprd-samsung-reboot-reason",
		.of_match_table		= samsung_reboot_reason_of_match,
		.suppress_bind_attrs	= true,
	},
};
builtin_platform_driver(samsung_reboot_reason_driver);
