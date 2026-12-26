/* SPDX-License-Identifier: GPL-2.0 */
/* MM_AHB of the Spreadtrum SCX30G: shared by the drivers of the multimedia block */
#ifndef __SOC_SPRD_SCX30G_MM_H
#define __SOC_SPRD_SCX30G_MM_H

#include <linux/types.h>

#define MM_AHB_EB		0x0000
#define   MM_DCAM_EB		BIT(0)
#define   MM_VSP_EB		BIT(3)
#define   MM_CSI_EB		BIT(4)
#define   MM_CKG_EB		BIT(6)
#define   MM_MMU_EB		BIT(7)
#define MM_AHB_RST		0x0004
#define   MM_DCAM_SOFT_RST	(BIT(0) | BIT(1) | BIT(7) | BIT(8) | BIT(9))
#define   MM_VSP_SOFT_RST	BIT(4)
#define   MM_CSI_SOFT_RST	BIT(5)
#define MM_GEN_CKG_CFG		0x0008
#define   MM_DCAM_MIPI_CKG_EN	BIT(0)
#define   MM_CSI_CKG_EN		BIT(1)
#define   MM_SENSOR_CKG_EN	BIT(2)
#define   MM_DCAM_CKG_EN	BIT(3)
#define   MM_VSP_CKG_EN		BIT(5)
#define   MM_BUS_CKG_EN		(BIT(7) | BIT(8))
#define MM_CSI_PHY_CTRL		0x000c

/* not every register has set and clear mirrors, and all are shared */
void scx30g_mm_update(void __iomem *reg, u32 clear, u32 set);

#endif
