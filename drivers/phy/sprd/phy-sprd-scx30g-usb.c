// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G USB 2.0 PHY
 *
 * Sequence from usb_hw.c of the vendor 3.10 kernel.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include <soc/sprd/glb.h>

#define AON_APB_PWR_CTRL	0x0024
#define   USB_PHY_POWER_DOWN	BIT(0)
#define AP_AHB_RST		0x0004
#define   USB_RESETS		GENMASK(7, 5)	/* core, UTMI, PHY */
#define AP_APB_USB_PHY_TUNE	0x3000

struct sprd_usb_phy {
	struct regmap *ap_ahb;
	struct regmap *ap_apb;
	struct regmap *aon_apb;
	struct regulator *vdd;
	struct clk *clk;
	u32 tune;
};

static int sprd_usb_phy_power_on(struct phy *phy)
{
	struct sprd_usb_phy *usb = phy_get_drvdata(phy);
	int ret;

	ret = regulator_enable(usb->vdd);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	sprd_glb_clr(usb->aon_apb, AON_APB_PWR_CTRL, USB_PHY_POWER_DOWN);
	ret = clk_prepare_enable(usb->clk);
	if (ret) {
		sprd_glb_set(usb->aon_apb, AON_APB_PWR_CTRL,
			     USB_PHY_POWER_DOWN);
		regulator_disable(usb->vdd);
		return ret;
	}
	usleep_range(2000, 3000);

	if (usb->tune)
		regmap_write(usb->ap_apb, AP_APB_USB_PHY_TUNE, usb->tune);

	/* with the clock running: resetting an unclocked core hangs the bus */
	sprd_glb_set(usb->ap_ahb, AP_AHB_RST, USB_RESETS);
	usleep_range(5000, 6000);
	sprd_glb_clr(usb->ap_ahb, AP_AHB_RST, USB_RESETS);
	usleep_range(3000, 4000);
	return 0;
}

static int sprd_usb_phy_power_off(struct phy *phy)
{
	struct sprd_usb_phy *usb = phy_get_drvdata(phy);

	sprd_glb_set(usb->aon_apb, AON_APB_PWR_CTRL, USB_PHY_POWER_DOWN);
	clk_disable_unprepare(usb->clk);
	return regulator_disable(usb->vdd);
}

static const struct phy_ops sprd_usb_phy_ops = {
	.power_on	= sprd_usb_phy_power_on,
	.power_off	= sprd_usb_phy_power_off,
	.owner		= THIS_MODULE,
};

static int sprd_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct sprd_usb_phy *usb;
	struct phy *phy;

	usb = devm_kzalloc(dev, sizeof(*usb), GFP_KERNEL);
	if (!usb)
		return -ENOMEM;

	usb->ap_ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "sprd,syscon-ap-ahb");
	usb->ap_apb = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "sprd,syscon-ap-apb");
	usb->aon_apb = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "sprd,syscon-aon-apb");
	if (IS_ERR(usb->ap_ahb) || IS_ERR(usb->ap_apb) || IS_ERR(usb->aon_apb))
		return -ENODEV;

	usb->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(usb->clk))
		return PTR_ERR(usb->clk);
	usb->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(usb->vdd))
		return PTR_ERR(usb->vdd);

	/* board tuning; without it the reset value stays */
	of_property_read_u32(dev->of_node, "sprd,tune", &usb->tune);

	phy = devm_phy_create(dev, NULL, &sprd_usb_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, usb);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id sprd_usb_phy_of_match[] = {
	{ .compatible = "sprd,scx30g-usb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_usb_phy_of_match);

static struct platform_driver sprd_usb_phy_driver = {
	.probe	= sprd_usb_phy_probe,
	.driver	= {
		.name		= "phy-sprd-scx30g-usb",
		.of_match_table	= sprd_usb_phy_of_match,
	},
};
module_platform_driver(sprd_usb_phy_driver);

MODULE_DESCRIPTION("Spreadtrum SCX30G USB PHY");
MODULE_LICENSE("GPL v2");
