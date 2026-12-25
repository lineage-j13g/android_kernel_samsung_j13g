/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum SCX30G secondary CPU holding pen
 *
 * Based on arch/arm/mach-sc/headsmp.S of the vendor 3.10 kernel.
 */
#include <linux/linkage.h>
#include <linux/init.h>

/*
 * A core leaving reset jumps here with the MMU off.  It waits until the boot
 * CPU has written its number into sprd_pen_release, so that two cores never
 * use secondary_data at the same time.  MPIDR reads 0xf00, 0xf01, ...
 */
ENTRY(sprd_secondary_startup)
	mrc	p15, 0, r0, c0, c0, 5
	and	r0, r0, #15
	adr	r4, 1f
	ldmia	r4, {r5, r6}
	sub	r4, r4, r5
	add	r6, r6, r4
pen:	ldr	r7, [r6]
	cmp	r7, r0
	bne	pen

	b	secondary_startup
ENDPROC(sprd_secondary_startup)

	.align	2
1:	.long	.
	.long	sprd_pen_release
