// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G (SC7727S) clock driver
 *
 * Covers only the clocks that have a driver so far.  Anything not listed is
 * left as the boot loader set it.  Registers and dividers come from
 * chip_x30g/__clock_tree.h and scx30g-clocks.dtsi of the vendor 3.10 kernel.
 */
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/sprd,scx30g-clk.h>

#include "common.h"
#include "composite.h"
#include "gate.h"
#include "mux.h"

#define SC_OFFSET	0x1000

/* PLL dividers (PMU_APB CGM_AP_EN): the boot loader leaves these running */
static CLK_FIXED_FACTOR(fac_384m, "fac-384m", "tdpll", 2, 1, 0);
static CLK_FIXED_FACTOR(fac_256m, "fac-256m", "tdpll", 3, 1, 0);
static CLK_FIXED_FACTOR(fac_96m, "fac-96m", "tdpll", 8, 1, 0);
static CLK_FIXED_FACTOR(fac_48m, "fac-48m", "tdpll", 16, 1, 0);
static CLK_FIXED_FACTOR(fac_312m, "fac-312m", "cpll", 2, 1, 0);

#define CGM_AP_EN	0x118
static SPRD_SC_GATE_CLK(clk_312m, "clk-312m", "fac-312m", CGM_AP_EN, SC_OFFSET,
			BIT(7), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK(clk_384m, "clk-384m", "fac-384m", CGM_AP_EN, SC_OFFSET,
			BIT(8), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK(clk_256m, "clk-256m", "fac-256m", CGM_AP_EN, SC_OFFSET,
			BIT(9), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK(clk_96m, "clk-96m", "fac-96m", CGM_AP_EN, SC_OFFSET,
			BIT(13), CLK_IGNORE_UNUSED, 0);
static SPRD_SC_GATE_CLK(clk_48m, "clk-48m", "fac-48m", CGM_AP_EN, SC_OFFSET,
			BIT(17), CLK_IGNORE_UNUSED, 0);

static struct sprd_clk_common *scx30g_pll_div_clks[] = {
	&clk_312m.common, &clk_384m.common, &clk_256m.common,
	&clk_96m.common, &clk_48m.common,
};

static struct clk_hw_onecell_data scx30g_pll_div_hws = {
	.hws = {
		[CLK_384M]	= &clk_384m.common.hw,
		[CLK_312M]	= &clk_312m.common.hw,
		[CLK_256M]	= &clk_256m.common.hw,
		[CLK_96M]	= &clk_96m.common.hw,
		[CLK_48M]	= &clk_48m.common.hw,
	},
	.num = CLK_PLL_DIV_NUM,
};

static struct clk_hw *scx30g_fixed_factors[] = {
	&fac_384m.hw, &fac_256m.hw, &fac_96m.hw, &fac_48m.hw, &fac_312m.hw,
};

static const struct sprd_clk_desc scx30g_pll_div_desc = {
	.clk_clks	= scx30g_pll_div_clks,
	.num_clk_clks	= ARRAY_SIZE(scx30g_pll_div_clks),
	.hw_clks	= &scx30g_pll_div_hws,
};

/* AP_CLK */
static const char * const sd_parents[] = {
	"ext-26m", "clk-256m", "clk-312m", "clk-384m"
};
static SPRD_MUX_CLK(emmc_sel, "emmc-sel", sd_parents, 0x54, 0, 2, 0);
static SPRD_COMP_CLK(sdio0_sel, "sdio0-sel", sd_parents, 0x48,
		     0, 2, 8, 3, 0);

static const char * const sdio1_parents[] = {
	"clk-48m", "clk-76m8", "clk-96m", "clk-128m"
};
static SPRD_MUX_CLK(sdio1_sel, "sdio1-sel", sdio1_parents, 0x4c, 0, 2, 0);

static const char * const uart_parents[] = {
	"ext-26m", "clk-48m", "clk-51m2", "clk-96m"
};
static SPRD_COMP_CLK(uart0_sel, "uart0-sel", uart_parents, 0x64,
		     0, 2, 8, 3, 0);

static const char * const i2c_parents[] = {
	"ext-26m", "clk-48m", "clk-51m2", "clk-153m6"
};
static SPRD_COMP_CLK(i2c0_sel, "i2c0-sel", i2c_parents, 0x78, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK(i2c1_sel, "i2c1-sel", i2c_parents, 0x7c, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK(i2c2_sel, "i2c2-sel", i2c_parents, 0x80, 0, 2, 8, 3, 0);
static SPRD_COMP_CLK(i2c3_sel, "i2c3-sel", i2c_parents, 0x84, 0, 2, 8, 3, 0);

static struct sprd_clk_common *scx30g_ap_clks[] = {
	&emmc_sel.common, &sdio0_sel.common, &i2c0_sel.common,
	&i2c1_sel.common, &i2c2_sel.common, &i2c3_sel.common,
	&sdio1_sel.common, &uart0_sel.common,
};

static struct clk_hw_onecell_data scx30g_ap_clk_hws = {
	.hws = {
		[CLK_EMMC_SEL]	= &emmc_sel.common.hw,
		[CLK_SDIO0_SEL]	= &sdio0_sel.common.hw,
		[CLK_I2C0_SEL]	= &i2c0_sel.common.hw,
		[CLK_I2C1_SEL]	= &i2c1_sel.common.hw,
		[CLK_I2C2_SEL]	= &i2c2_sel.common.hw,
		[CLK_I2C3_SEL]	= &i2c3_sel.common.hw,
		[CLK_SDIO1_SEL]	= &sdio1_sel.common.hw,
		[CLK_UART0_SEL]	= &uart0_sel.common.hw,
	},
	.num = CLK_AP_CLK_NUM,
};

static const struct sprd_clk_desc scx30g_ap_clk_desc = {
	.clk_clks	= scx30g_ap_clks,
	.num_clk_clks	= ARRAY_SIZE(scx30g_ap_clks),
	.hw_clks	= &scx30g_ap_clk_hws,
};

/*
 * AON_APB.  The drivers for GPIO and EIC take no clock, and the modem uses
 * the ADI bus and the spinlocks as well: these gates must stay open.
 */
#define AON_GATE(_struct, _name, _parent, _reg, _bit, _flags)		\
	static SPRD_SC_GATE_CLK(_struct, _name, _parent, _reg, SC_OFFSET, \
				BIT(_bit), _flags, 0)
AON_GATE(gpio_eb, "gpio-eb", "ext-26m", 0x00, 3, CLK_IS_CRITICAL);
AON_GATE(kpd_eb, "kpd-eb", "ext-26m", 0x00, 8, 0);
AON_GATE(eic_eb, "eic-eb", "ext-26m", 0x00, 14, CLK_IS_CRITICAL);
AON_GATE(adi_eb, "adi-eb", "ext-26m", 0x00, 16, CLK_IS_CRITICAL);
AON_GATE(splk_eb, "splk-eb", "ext-26m", 0x00, 22, CLK_IS_CRITICAL);
AON_GATE(kpd_rtc_eb, "kpd-rtc-eb", "ext-32k", 0x10, 1, 0);
AON_GATE(eic_rtc_eb, "eic-rtc-eb", "ext-32k", 0x10, 6, CLK_IS_CRITICAL);
AON_GATE(eic_rtcdv5_eb, "eic-rtcdv5-eb", "ext-32k", 0x10, 7, CLK_IS_CRITICAL);

/*
 * A clock for other chips on the board.  Seven more sources exist; only this
 * one is known to be needed.
 */
static const char * const aux_parents[] = { "ext-32k" };
static SPRD_COMP_CLK(aux0_sel, "aux0-sel", aux_parents, 0x3020,
		     0, 3, 16, 4, 0);
AON_GATE(aux0, "aux0", "aux0-sel", 0x04, 2, CLK_SET_RATE_PARENT);

static struct sprd_clk_common *scx30g_aon_gates[] = {
	&gpio_eb.common, &kpd_eb.common, &eic_eb.common, &adi_eb.common,
	&splk_eb.common, &kpd_rtc_eb.common, &eic_rtc_eb.common,
	&eic_rtcdv5_eb.common, &aux0_sel.common, &aux0.common,
};

static struct clk_hw_onecell_data scx30g_aon_gate_hws = {
	.hws = {
		[CLK_GPIO_EB]		= &gpio_eb.common.hw,
		[CLK_KPD_EB]		= &kpd_eb.common.hw,
		[CLK_EIC_EB]		= &eic_eb.common.hw,
		[CLK_ADI_EB]		= &adi_eb.common.hw,
		[CLK_SPLK_EB]		= &splk_eb.common.hw,
		[CLK_KPD_RTC_EB]	= &kpd_rtc_eb.common.hw,
		[CLK_EIC_RTC_EB]	= &eic_rtc_eb.common.hw,
		[CLK_EIC_RTCDV5_EB]	= &eic_rtcdv5_eb.common.hw,
		[CLK_AUX0]		= &aux0.common.hw,
		[CLK_AUX0_SEL]		= &aux0_sel.common.hw,
	},
	.num = CLK_AON_GATE_NUM,
};

static const struct sprd_clk_desc scx30g_aon_gate_desc = {
	.clk_clks	= scx30g_aon_gates,
	.num_clk_clks	= ARRAY_SIZE(scx30g_aon_gates),
	.hw_clks	= &scx30g_aon_gate_hws,
};

/* AP_AHB */
static SPRD_SC_GATE_CLK(sdio0_clk, "sdio0", "sdio0-sel", 0x00, SC_OFFSET,
			BIT(8), CLK_SET_RATE_PARENT, 0);
static SPRD_SC_GATE_CLK(sdio1_clk, "sdio1", "sdio1-sel", 0x00, SC_OFFSET,
			BIT(9), CLK_SET_RATE_PARENT, 0);
static SPRD_SC_GATE_CLK(emmc_clk, "emmc", "emmc-sel", 0x00, SC_OFFSET,
			BIT(11), CLK_SET_RATE_PARENT, 0);
static SPRD_SC_GATE_CLK(spinlock_eb, "spinlock-eb", "ext-26m", 0x00, SC_OFFSET,
			BIT(13), CLK_IS_CRITICAL, 0);

static SPRD_SC_GATE_CLK(usb_eb, "usb-eb", "ext-26m", 0x00, SC_OFFSET,
			BIT(4), 0, 0);

static struct sprd_clk_common *scx30g_ap_ahb_gates[] = {
	&sdio0_clk.common, &emmc_clk.common, &spinlock_eb.common,
	&usb_eb.common, &sdio1_clk.common,
};

static struct clk_hw_onecell_data scx30g_ap_ahb_gate_hws = {
	.hws = {
		[CLK_SDIO0]		= &sdio0_clk.common.hw,
		[CLK_EMMC]		= &emmc_clk.common.hw,
		[CLK_SPINLOCK_EB]	= &spinlock_eb.common.hw,
		[CLK_USB_EB]		= &usb_eb.common.hw,
		[CLK_SDIO1]		= &sdio1_clk.common.hw,
	},
	.num = CLK_AP_AHB_GATE_NUM,
};

static const struct sprd_clk_desc scx30g_ap_ahb_gate_desc = {
	.clk_clks	= scx30g_ap_ahb_gates,
	.num_clk_clks	= ARRAY_SIZE(scx30g_ap_ahb_gates),
	.hw_clks	= &scx30g_ap_ahb_gate_hws,
};

/*
 * AP_APB.  sprd_serial reads the rate of its clock but never enables it, so
 * the UART gates are left alone when unused clocks are switched off, and those
 * of Bluetooth (0) and GPS (3) are opened here.
 */
#define UART_GATE(_n, _parent, _bit, _flags)				\
	static SPRD_SC_GATE_CLK(uart##_n##_clk, "uart" #_n, _parent,	\
				0x00, SC_OFFSET, BIT(_bit), _flags, 0)
UART_GATE(0, "uart0-sel", 13, CLK_IS_CRITICAL);
UART_GATE(1, "ext-26m", 14, CLK_IGNORE_UNUSED);
UART_GATE(2, "ext-26m", 15, CLK_IGNORE_UNUSED);
UART_GATE(3, "ext-26m", 16, CLK_IS_CRITICAL);

#define I2C_GATE(_n, _bit)						\
	static SPRD_SC_GATE_CLK(i2c##_n##_clk, "i2c" #_n,		\
				"i2c" #_n "-sel", 0x00, SC_OFFSET,	\
				BIT(_bit), CLK_SET_RATE_PARENT, 0)
I2C_GATE(0, 8);
I2C_GATE(1, 9);
I2C_GATE(2, 10);
I2C_GATE(3, 11);

static struct sprd_clk_common *scx30g_ap_apb_gates[] = {
	&uart0_clk.common, &uart1_clk.common, &uart2_clk.common,
	&uart3_clk.common, &i2c0_clk.common, &i2c1_clk.common,
	&i2c2_clk.common, &i2c3_clk.common,
};

static struct clk_hw_onecell_data scx30g_ap_apb_gate_hws = {
	.hws = {
		[CLK_UART0]	= &uart0_clk.common.hw,
		[CLK_UART1]	= &uart1_clk.common.hw,
		[CLK_UART2]	= &uart2_clk.common.hw,
		[CLK_UART3]	= &uart3_clk.common.hw,
		[CLK_I2C0]	= &i2c0_clk.common.hw,
		[CLK_I2C1]	= &i2c1_clk.common.hw,
		[CLK_I2C2]	= &i2c2_clk.common.hw,
		[CLK_I2C3]	= &i2c3_clk.common.hw,
	},
	.num = CLK_AP_APB_GATE_NUM,
};

static const struct sprd_clk_desc scx30g_ap_apb_gate_desc = {
	.clk_clks	= scx30g_ap_apb_gates,
	.num_clk_clks	= ARRAY_SIZE(scx30g_ap_apb_gates),
	.hw_clks	= &scx30g_ap_apb_gate_hws,
};

static const struct of_device_id scx30g_clk_ids[] = {
	{ .compatible = "sprd,scx30g-pll-div", .data = &scx30g_pll_div_desc },
	{ .compatible = "sprd,scx30g-ap-clk", .data = &scx30g_ap_clk_desc },
	{ .compatible = "sprd,scx30g-aon-gate", .data = &scx30g_aon_gate_desc },
	{ .compatible = "sprd,scx30g-ap-ahb-gate",
	  .data = &scx30g_ap_ahb_gate_desc },
	{ .compatible = "sprd,scx30g-ap-apb-gate",
	  .data = &scx30g_ap_apb_gate_desc },
	{ }
};

static int scx30g_clk_probe(struct platform_device *pdev)
{
	const struct sprd_clk_desc *desc;
	int i, ret;

	desc = of_device_get_match_data(&pdev->dev);
	if (!desc)
		return -ENODEV;

	ret = sprd_clk_regmap_init(pdev, desc);
	if (ret)
		return ret;

	if (desc == &scx30g_pll_div_desc) {
		for (i = 0; i < ARRAY_SIZE(scx30g_fixed_factors); i++) {
			ret = devm_clk_hw_register(&pdev->dev,
						   scx30g_fixed_factors[i]);
			if (ret)
				return ret;
		}
	}

	return sprd_clk_probe(&pdev->dev, desc->hw_clks);
}

static struct platform_driver scx30g_clk_driver = {
	.probe	= scx30g_clk_probe,
	.driver	= {
		.name			= "scx30g-clk",
		.of_match_table		= scx30g_clk_ids,
		.suppress_bind_attrs	= true,
	},
};

static int __init scx30g_clk_init(void)
{
	return platform_driver_register(&scx30g_clk_driver);
}
core_initcall(scx30g_clk_init);
