/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum "global" register blocks: AP_AHB, AP_APB, AON_APB, PMU_APB.
 *
 * Each block is a syscon.  Every register is mirrored twice: writing a mask
 * at +0x1000 sets those bits and at +0x2000 clears them, so one bit can be
 * changed without a read-modify-write.  Only registers below 0x1000 have
 * mirrors; change others, such as AP_AHB's at 0x3000, the ordinary way.
 *
 * The modem processor shares some of these registers and serialises its own
 * accesses with hardware spinlock 1.  Take that lock here before the modem
 * is ever started.
 */
#ifndef __SOC_SPRD_GLB_H
#define __SOC_SPRD_GLB_H

#include <linux/regmap.h>

#define SPRD_GLB_SET_OFFSET	0x1000
#define SPRD_GLB_CLR_OFFSET	0x2000

static inline int sprd_glb_set(struct regmap *map, unsigned int reg, u32 bits)
{
	return regmap_write(map, reg + SPRD_GLB_SET_OFFSET, bits);
}

static inline int sprd_glb_clr(struct regmap *map, unsigned int reg, u32 bits)
{
	return regmap_write(map, reg + SPRD_GLB_CLR_OFFSET, bits);
}

#endif /* __SOC_SPRD_GLB_H */
