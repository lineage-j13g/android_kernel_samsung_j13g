/* SPDX-License-Identifier: GPL-2.0 */
/* Spreadtrum SCX30G (SC7727S) clocks */
#ifndef _DT_BINDINGS_CLK_SPRD_SCX30G_H
#define _DT_BINDINGS_CLK_SPRD_SCX30G_H

/* sprd,scx30g-pll-div: fixed dividers behind the PLLs, gated in PMU_APB */
#define CLK_384M		0
#define CLK_312M		1
#define CLK_256M		2
#define CLK_96M			3
#define CLK_48M			4
#define CLK_PLL_DIV_NUM		5

/* sprd,scx30g-ap-clk: source selection in AP_CLK */
#define CLK_EMMC_SEL		0
#define CLK_SDIO0_SEL		1
#define CLK_I2C0_SEL		2
#define CLK_I2C1_SEL		3
#define CLK_I2C2_SEL		4
#define CLK_I2C3_SEL		5
#define CLK_SDIO1_SEL		6
#define CLK_UART0_SEL		7
#define CLK_AP_CLK_NUM		8

/* sprd,scx30g-aon-gate: AON_APB */
#define CLK_GPIO_EB		0
#define CLK_KPD_EB		1
#define CLK_EIC_EB		2
#define CLK_ADI_EB		3
#define CLK_SPLK_EB		4
#define CLK_KPD_RTC_EB		5
#define CLK_EIC_RTC_EB		6
#define CLK_EIC_RTCDV5_EB	7
#define CLK_AUX0		8
#define CLK_AUX0_SEL		9
#define CLK_AON_GATE_NUM	10

/* sprd,scx30g-ap-ahb-gate: AP_AHB */
#define CLK_SDIO0		0
#define CLK_EMMC		1
#define CLK_SPINLOCK_EB		2
#define CLK_USB_EB		3
#define CLK_SDIO1		4
#define CLK_AP_AHB_GATE_NUM	5

/* sprd,scx30g-ap-apb-gate: AP_APB */
#define CLK_UART0		0
#define CLK_UART1		1
#define CLK_UART2		2
#define CLK_UART3		3
#define CLK_I2C0		4
#define CLK_I2C1		5
#define CLK_I2C2		6
#define CLK_I2C3		7
#define CLK_AP_APB_GATE_NUM	8

#endif
