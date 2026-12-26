// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G SDHCI host
 *
 * An SDHCI 3.0 controller with these differences:
 *  - it sits behind a gate and a soft reset in AP_AHB;
 *  - software reset needs bit 3 set along with the usual mask;
 *  - the clock divider field holds (divider / 2) - 1;
 *  - there are three delay registers for DDR timing.
 *
 * Based on sprd-sdhci-common-of.c of the vendor 3.10 and 3.18 kernels.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include <soc/sprd/glb.h>

#include "../core/card.h"
#include "sdhci-pltfm.h"

#define SPRD_SDHCI_WRITE_DELAY		0x80
#define SPRD_SDHCI_READ_POS_DELAY	0x84
#define SPRD_SDHCI_READ_NEG_DELAY	0x88
#define SPRD_SDHCI_RESET_HW		BIT(3)

/* AP_AHB soft reset */
#define AP_AHB_RST			0x0004

struct sprd_sdhci {
	struct clk *clk;
	u32 delay[3];			/* write, read positive, read negative */
	void (*request)(struct mmc_host *mmc, struct mmc_request *mrq);
};

/*
 * For bringing up a new board: user space can clear every read-only flag of
 * the block layer, and recovery images do.  Nothing gets past this one.
 */
static bool protect_emmc;
module_param(protect_emmc, bool, 0644);
MODULE_PARM_DESC(protect_emmc,
		 "refuse to write to a soldered-on card (read at probe)");

static struct sprd_sdhci *to_sprd_sdhci(struct sdhci_host *host)
{
	return sdhci_pltfm_priv(sdhci_priv(host));
}

static void sprd_sdhci_reset(struct sdhci_host *host, u8 mask)
{
	int i;

	if (mask & SDHCI_RESET_ALL) {
		sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);
		host->clock = 0;
	}

	sdhci_writeb(host, mask | SPRD_SDHCI_RESET_HW, SDHCI_SOFTWARE_RESET);

	for (i = 0; i < 10000; i++) {
		if (!(sdhci_readb(host, SDHCI_SOFTWARE_RESET) & mask))
			return;
		udelay(10);
	}
	pr_err("%s: reset %#x never completed\n",
	       mmc_hostname(host->mmc), mask);
}

static void sprd_sdhci_write_delays(struct sdhci_host *host)
{
	struct sprd_sdhci *sprd = to_sprd_sdhci(host);

	if (sprd->delay[0])
		sdhci_writel(host, sprd->delay[0], SPRD_SDHCI_WRITE_DELAY);
	if (sprd->delay[1])
		sdhci_writel(host, sprd->delay[1], SPRD_SDHCI_READ_POS_DELAY);
	if (sprd->delay[2])
		sdhci_writel(host, sprd->delay[2], SPRD_SDHCI_READ_NEG_DELAY);
}

static void sprd_sdhci_set_clock(struct sdhci_host *host, unsigned int clock)
{
	unsigned int div, field;
	u16 clk;

	host->mmc->actual_clock = 0;
	sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);
	if (!clock)
		return;

	for (div = 2; div < SDHCI_MAX_DIV_SPEC_300; div += 2)
		if (host->max_clk / div <= clock)
			break;
	if (host->max_clk <= clock)
		div = 1;

	host->mmc->actual_clock = host->max_clk / div;

	/* 0 passes the clock through or halves it; otherwise (div / 2) - 1 */
	field = div / 2;
	if (field)
		field--;

	clk = (field & SDHCI_DIV_MASK) << SDHCI_DIVIDER_SHIFT;
	clk |= ((field & SDHCI_DIV_HI_MASK) >> SDHCI_DIV_MASK_LEN)
		<< SDHCI_DIVIDER_HI_SHIFT;
	sdhci_enable_clk(host, clk);

	sprd_sdhci_write_delays(host);
}

static unsigned int sprd_sdhci_get_max_clock(struct sdhci_host *host)
{
	return clk_get_rate(to_sprd_sdhci(host)->clk);
}

static const struct sdhci_ops sprd_sdhci_ops = {
	.reset			= sprd_sdhci_reset,
	.set_clock		= sprd_sdhci_set_clock,
	.get_max_clock		= sprd_sdhci_get_max_clock,
	.set_bus_width		= sdhci_set_bus_width,
	.set_uhs_signaling	= sdhci_set_uhs_signaling,
};

static const struct sdhci_pltfm_data sprd_sdhci_pdata = {
	.ops		= &sprd_sdhci_ops,
	.quirks		= SDHCI_QUIRK_BROKEN_CARD_DETECTION |
			  SDHCI_QUIRK_DATA_TIMEOUT_USES_SDCLK |
			  SDHCI_QUIRK_DELAY_AFTER_POWER,
	.quirks2	= SDHCI_QUIRK2_PRESET_VALUE_BROKEN |
			  SDHCI_QUIRK2_BROKEN_HS200,
};

/*
 * An eMMC whose I/O rail is fixed at 1.8 V.  This controller does not latch
 * the "1.8 V signalling" bit, so the generic code would report a failed
 * switch and give up on a card that has been at 1.8 V all along.
 */
static int sprd_sdhci_fixed_1v8_switch(struct mmc_host *mmc,
				       struct mmc_ios *ios)
{
	struct sdhci_host *host = mmc_priv(mmc);
	u16 ctrl;

	if (ios->signal_voltage != MMC_SIGNAL_VOLTAGE_180)
		return -EINVAL;

	ctrl = sdhci_readw(host, SDHCI_HOST_CONTROL2);
	sdhci_writew(host, ctrl | SDHCI_CTRL_VDD_180, SDHCI_HOST_CONTROL2);
	return 0;
}

static int sprd_sdhci_soft_reset(struct device *dev)
{
	struct regmap *ap_ahb;
	u32 bit;
	int ret;

	ap_ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						 "sprd,syscon-ap-ahb");
	if (IS_ERR(ap_ahb))
		return PTR_ERR(ap_ahb);

	ret = of_property_read_u32_index(dev->of_node, "sprd,syscon-ap-ahb", 1,
					 &bit);
	if (ret)
		return ret;

	sprd_glb_set(ap_ahb, AP_AHB_RST, BIT(bit));
	udelay(100);
	sprd_glb_clr(ap_ahb, AP_AHB_RST, BIT(bit));
	udelay(100);
	return 0;
}

static void sprd_sdhci_protected_request(struct mmc_host *mmc,
					 struct mmc_request *mrq)
{
	switch (mrq->cmd->opcode) {
	case MMC_WRITE_BLOCK:
	case MMC_WRITE_MULTIPLE_BLOCK:
	case MMC_PROGRAM_CID:
	case MMC_PROGRAM_CSD:
	case MMC_SET_WRITE_PROT:
	case MMC_CLR_WRITE_PROT:
	case MMC_ERASE_GROUP_START:
	case MMC_ERASE_GROUP_END:
	case MMC_ERASE:
	case MMC_LOCK_UNLOCK:
		mrq->cmd->error = -EROFS;
		mmc_request_done(mmc, mrq);
		return;
	}
	to_sprd_sdhci(mmc_priv(mmc))->request(mmc, mrq);
}

static void sprd_sdhci_init_protected(struct mmc_host *mmc,
				      struct mmc_card *card)
{
	mmc_card_set_readonly(card);
}

static int sprd_sdhci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sprd_sdhci *sprd;
	struct sdhci_host *host;
	int ret;

	host = sdhci_pltfm_init(pdev, &sprd_sdhci_pdata, sizeof(*sprd));
	if (IS_ERR(host))
		return PTR_ERR(host);
	sprd = to_sprd_sdhci(host);

	of_property_read_u32_array(dev->of_node, "sprd,delays", sprd->delay,
				   ARRAY_SIZE(sprd->delay));

	sprd->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sprd->clk)) {
		ret = PTR_ERR(sprd->clk);
		goto err_free;
	}
	ret = clk_prepare_enable(sprd->clk);
	if (ret)
		goto err_free;

	ret = sprd_sdhci_soft_reset(dev);
	if (ret) {
		dev_err(dev, "no soft reset: %d\n", ret);
		goto err_clk;
	}

	sdhci_get_of_property(pdev);		/* no-1-8-v */
	ret = mmc_of_parse(host->mmc);
	if (ret)
		goto err_clk;

	/*
	 * SD and SDIO cards in high-speed mode: with the bit set, the
	 * controller moves its data edge and every transfer fails its
	 * checksum.  The vendor driver only sets it for UHS and DDR modes.
	 */
	if (mmc_card_is_removable(host->mmc) ||
	    of_property_read_bool(dev->of_node, "no-mmc"))
		host->quirks |= SDHCI_QUIRK_NO_HISPD_BIT;

	/* before sdhci_add_host(): a fixed card is only scanned once */
	if (of_property_read_bool(dev->of_node, "sprd,fixed-1v8-io"))
		host->mmc_host_ops.start_signal_voltage_switch =
			sprd_sdhci_fixed_1v8_switch;

	if (protect_emmc && !mmc_card_is_removable(host->mmc)) {
		dev_warn(dev, "writes are refused (protect_emmc)\n");
		sprd->request = host->mmc_host_ops.request;
		host->mmc_host_ops.request = sprd_sdhci_protected_request;
		host->mmc_host_ops.init_card = sprd_sdhci_init_protected;
	}

	ret = sdhci_add_host(host);
	if (ret)
		goto err_clk;

	return 0;

err_clk:
	clk_disable_unprepare(sprd->clk);
err_free:
	sdhci_pltfm_free(pdev);
	return ret;
}

static int sprd_sdhci_remove(struct platform_device *pdev)
{
	struct sdhci_host *host = platform_get_drvdata(pdev);
	struct clk *clk = to_sprd_sdhci(host)->clk;

	sdhci_remove_host(host, 0);
	clk_disable_unprepare(clk);
	sdhci_pltfm_free(pdev);
	return 0;
}

static int __maybe_unused sprd_sdhci_suspend(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);
	int ret = sdhci_suspend_host(host);

	if (!ret)
		clk_disable_unprepare(to_sprd_sdhci(host)->clk);
	return ret;
}

static int __maybe_unused sprd_sdhci_resume(struct device *dev)
{
	struct sdhci_host *host = dev_get_drvdata(dev);
	int ret = clk_prepare_enable(to_sprd_sdhci(host)->clk);

	return ret ?: sdhci_resume_host(host);
}

static SIMPLE_DEV_PM_OPS(sprd_sdhci_pm_ops, sprd_sdhci_suspend,
			 sprd_sdhci_resume);

static const struct of_device_id sprd_sdhci_of_match[] = {
	{ .compatible = "sprd,scx30g-sdhci" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_sdhci_of_match);

static struct platform_driver sprd_sdhci_driver = {
	.probe	= sprd_sdhci_probe,
	.remove	= sprd_sdhci_remove,
	.driver	= {
		.name		= "sprd-sdhci",
		.of_match_table	= sprd_sdhci_of_match,
		.pm		= &sprd_sdhci_pm_ops,
	},
};
module_platform_driver(sprd_sdhci_driver);

MODULE_DESCRIPTION("Spreadtrum SCX30G SDHCI host");
MODULE_LICENSE("GPL v2");
