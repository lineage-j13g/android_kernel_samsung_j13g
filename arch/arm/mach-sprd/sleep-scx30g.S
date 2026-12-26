/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum SCX30G deep sleep: the parts that run from on-chip RAM
 *
 * From standby-scx35.S of the vendor 3.10 kernel, without the wait for the
 * modem: that is only needed when the memory controller loses power too.
 */
#include <linux/linkage.h>
#include <asm/assembler.h>

	.arm
	.align	3
/*
 * Wait for the power to go.  Called with the MMU on, the data cache off and
 * this core out of coherency.  Returns if an interrupt came first.
 *
 * The loop runs twice.  The first round only brings the code into the
 * instruction cache, because once WFI has let go the core must not touch the
 * bus for 6 cycles of the 32 kHz clock.
 */
ENTRY(scx30g_iram_sleep)
	mrc	p15, 0, r3, c1, c0, 0
	orr	r2, r3, #0x1000			@ instruction cache on
	mcr	p15, 0, r2, c1, c0, 0
	isb
	mov	r1, #0
1:	cmp	r1, #1
	wfieq
	movne	r0, #1
	moveq	r0, #0x20000
2:	subs	r0, r0, #1
	bne	2b
	add	r1, r1, #1
	cmp	r1, #1
	beq	1b
	mcr	p15, 0, r3, c1, c0, 0
	isb
	ret	lr
ENDPROC(scx30g_iram_sleep)

/*
 * The core comes out of reset here, with everything off.  RAM may be used
 * once the memory controller and its PHY report themselves powered.
 */
ENTRY(scx30g_iram_resume)
	cpsid	aif
	adr	r3, 3f
	ldmia	r3, {r0, r4, r5, r6}
	str	r5, [r4]			@ TRACE_CPU_BACK
	mov	r2, #3
1:	ldr	r1, [r0]
	tst	r1, #0xf000			@ PHY
	tsteq	r1, #0x00f0			@ controller
	movne	r2, #3
	bne	1b
	subs	r2, r2, #1
	bne	1b
	mov	r1, #0x4000			@ the RAM's clock settles
2:	subs	r1, r1, #1
	bne	2b
	ldr	r1, [r6]			@ does RAM answer, and rightly?
	str	r1, [r4, #8]
	bx	r6
	.align	2
3:	.long	0x402b00c8			@ PWR_STATUS3_DBG
	.long	0xfb0				@ IRAM_TRACE
	.long	0x55555555
	.long	0				@ where to go, filled in at boot
ENTRY(scx30g_iram_end)

	.text
	.arm
ENTRY(scx30g_cpu_resume)
	bl	v7_invalidate_l1
	b	cpu_resume
ENDPROC(scx30g_cpu_resume)
