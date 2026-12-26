// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G timers
 *
 * The Cortex-A7 cores have no usable architected timer.  Each CPU gets
 * channel 0 of its own timer block, all running from the 32.768 kHz clock:
 *   CPU0 AON_TMR, CPU1 AP_TMR0, CPU2 AP_TMR1, CPU3 AP_TMR2.
 * AP_TMR0 channel 1 is a spare clock event for tick broadcast, and AON_TMR
 * channel 1 runs freely as clock source and sched_clock.
 *
 * Based on arch/arm/mach-sc/timer_sc8830.c of the vendor 3.10 kernel.
 */
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/percpu.h>
#include <linux/sched_clock.h>

#include <soc/sprd/glb.h>

#define TIMER_RATE		32768
#define TIMER_MAX_CPUS		4
#define TIMER_MIN_DELTA		4

/* registers of one channel */
#define TIMER_CHANNEL(n)	((n) * 0x20)
#define TIMER_LOAD		0x00
#define TIMER_CTL		0x08
#define   TIMER_CTL_PERIODIC	BIT(6)
#define   TIMER_CTL_ENABLE	BIT(7)
#define TIMER_INT		0x0c
#define   TIMER_INT_EN		BIT(0)
#define   TIMER_INT_CLR		BIT(3)
#define   TIMER_INT_BUSY	BIT(4)
#define TIMER_CNT		0x10

/* AON_APB clock gates */
#define AON_APB_EB0		0x0000
#define   EB0_TIMERS		(BIT(11) | BIT(12))	/* AON_TMR, AP_TMR0 */
#define AON_APB_EB1		0x0004
#define   EB1_TIMERS		(BIT(9) | BIT(10))	/* AP_TMR1, AP_TMR2 */
#define AON_APB_RTC_EB		0x0010
#define   RTC_EB_TIMERS		(BIT(4) | BIT(5) | BIT(15) | BIT(16))

struct sprd_timer {
	struct clock_event_device evt;
	void __iomem *base;
	int irq;
};

static DEFINE_PER_CPU(struct sprd_timer, sprd_local_timer);
static struct sprd_timer sprd_bc_timer;
static void __iomem *sprd_source_base;

static struct sprd_timer *to_sprd_timer(struct clock_event_device *evt)
{
	return container_of(evt, struct sprd_timer, evt);
}

static void sprd_timer_start(struct sprd_timer *t, unsigned long cycles,
			     u32 mode)
{
	u32 val;

	/* a load that is still crossing clock domains must not be disturbed */
	readl_relaxed_poll_timeout_atomic(t->base + TIMER_INT, val,
					  !(val & TIMER_INT_BUSY), 0, 200);

	writel_relaxed(mode, t->base + TIMER_CTL);
	writel_relaxed(cycles, t->base + TIMER_LOAD);
	writel_relaxed(TIMER_INT_EN, t->base + TIMER_INT);
	writel_relaxed(mode | TIMER_CTL_ENABLE, t->base + TIMER_CTL);
}

static int sprd_timer_shutdown(struct clock_event_device *evt)
{
	struct sprd_timer *t = to_sprd_timer(evt);

	writel_relaxed(0, t->base + TIMER_CTL);
	writel_relaxed(TIMER_INT_CLR, t->base + TIMER_INT);
	return 0;
}

static int sprd_timer_set_periodic(struct clock_event_device *evt)
{
	sprd_timer_start(to_sprd_timer(evt), DIV_ROUND_CLOSEST(TIMER_RATE, HZ),
			 TIMER_CTL_PERIODIC);
	return 0;
}

static int sprd_timer_set_next_event(unsigned long cycles,
				     struct clock_event_device *evt)
{
	sprd_timer_start(to_sprd_timer(evt), cycles, 0);
	return 0;
}

static irqreturn_t sprd_timer_interrupt(int irq, void *dev_id)
{
	struct sprd_timer *t = dev_id;

	writel_relaxed(TIMER_INT_EN | TIMER_INT_CLR, t->base + TIMER_INT);
	t->evt.event_handler(&t->evt);
	return IRQ_HANDLED;
}

static void sprd_timer_setup(struct sprd_timer *t, const char *name,
			     int rating, const struct cpumask *mask)
{
	struct clock_event_device *evt = &t->evt;

	evt->name		= name;
	evt->features		= CLOCK_EVT_FEAT_PERIODIC |
				  CLOCK_EVT_FEAT_ONESHOT;
	evt->rating		= rating;
	evt->irq		= t->irq;
	evt->cpumask		= mask;
	evt->set_state_shutdown	= sprd_timer_shutdown;
	evt->set_state_oneshot	= sprd_timer_shutdown;
	evt->set_state_periodic	= sprd_timer_set_periodic;
	evt->set_next_event	= sprd_timer_set_next_event;
	evt->tick_resume	= sprd_timer_shutdown;

	clockevents_config_and_register(evt, TIMER_RATE, TIMER_MIN_DELTA,
					0xf0000000);
}

static int sprd_timer_starting_cpu(unsigned int cpu)
{
	struct sprd_timer *t = per_cpu_ptr(&sprd_local_timer, cpu);

	if (!t->base)
		return -ENODEV;

	irq_force_affinity(t->irq, cpumask_of(cpu));
	enable_irq(t->irq);
	sprd_timer_setup(t, "sprd-local", 400, cpumask_of(cpu));
	return 0;
}

static int sprd_timer_dying_cpu(unsigned int cpu)
{
	struct sprd_timer *t = per_cpu_ptr(&sprd_local_timer, cpu);

	sprd_timer_shutdown(&t->evt);
	disable_irq_nosync(t->irq);
	return 0;
}

static u64 notrace sprd_read_sched_clock(void)
{
	return ~readl_relaxed(sprd_source_base + TIMER_CNT);
}

static u64 sprd_source_read(struct clocksource *cs)
{
	return ~readl_relaxed(sprd_source_base + TIMER_CNT);
}

static struct clocksource sprd_source = {
	.name	= "sprd-aon-timer",
	.rating	= 300,
	.read	= sprd_source_read,
	.mask	= CLOCKSOURCE_MASK(32),
	/* on the 32 kHz clock, in a domain that stays on while we sleep */
	.flags	= CLOCK_SOURCE_IS_CONTINUOUS | CLOCK_SOURCE_SUSPEND_NONSTOP,
};

static int __init sprd_scx30g_timer_init(struct device_node *np)
{
	void __iomem *base[TIMER_MAX_CPUS] = { NULL };
	struct regmap *aon_apb;
	unsigned int cpu;
	int i, ret;

	aon_apb = syscon_regmap_lookup_by_phandle(np, "sprd,syscon-aon-apb");
	if (IS_ERR(aon_apb))
		return PTR_ERR(aon_apb);

	sprd_glb_set(aon_apb, AON_APB_EB0, EB0_TIMERS);
	sprd_glb_set(aon_apb, AON_APB_EB1, EB1_TIMERS);
	sprd_glb_set(aon_apb, AON_APB_RTC_EB, RTC_EB_TIMERS);

	for (i = 0; i < TIMER_MAX_CPUS; i++) {
		base[i] = of_iomap(np, i);
		if (!base[i])
			break;
	}
	if (i < 2) {
		pr_err("%pOF: AON_TMR and AP_TMR0 are both needed\n", np);
		return -EINVAL;
	}

	/* clock source: 32-bit, counts down, reloads itself */
	sprd_source_base = base[0] + TIMER_CHANNEL(1);
	writel_relaxed(0, sprd_source_base + TIMER_CTL);
	writel_relaxed(TIMER_INT_CLR, sprd_source_base + TIMER_INT);
	writel_relaxed(~0, sprd_source_base + TIMER_LOAD);
	writel_relaxed(TIMER_CTL_PERIODIC | TIMER_CTL_ENABLE,
		       sprd_source_base + TIMER_CTL);

	ret = clocksource_register_hz(&sprd_source, TIMER_RATE);
	if (ret)
		return ret;
	sched_clock_register(sprd_read_sched_clock, 32, TIMER_RATE);

	for_each_possible_cpu(cpu) {
		struct sprd_timer *t = per_cpu_ptr(&sprd_local_timer, cpu);

		if (cpu >= TIMER_MAX_CPUS || !base[cpu])
			break;

		t->irq = irq_of_parse_and_map(np, cpu);
		if (!t->irq)
			return -EINVAL;

		writel_relaxed(0, base[cpu] + TIMER_CTL);
		writel_relaxed(TIMER_INT_CLR, base[cpu] + TIMER_INT);

		irq_set_status_flags(t->irq, IRQ_NOAUTOEN);
		ret = request_irq(t->irq, sprd_timer_interrupt,
				  IRQF_TIMER | IRQF_NOBALANCING,
				  "sprd-local-timer", t);
		if (ret)
			return ret;
		t->base = base[cpu];
	}

	ret = cpuhp_setup_state(CPUHP_AP_ARM_TWD_STARTING,
				"clockevents/sprd/scx30g:starting",
				sprd_timer_starting_cpu, sprd_timer_dying_cpu);
	if (ret)
		return ret;

	/* broadcast timer: optional, only used once CPUs lose their own tick */
	sprd_bc_timer.base = base[1] + TIMER_CHANNEL(1);
	sprd_bc_timer.irq = of_irq_get_byname(np, "broadcast");
	if (sprd_bc_timer.irq > 0) {
		sprd_timer_shutdown(&sprd_bc_timer.evt);
		ret = request_irq(sprd_bc_timer.irq, sprd_timer_interrupt,
				  IRQF_TIMER | IRQF_NOBALANCING,
				  "sprd-bc-timer", &sprd_bc_timer);
		if (!ret)
			sprd_timer_setup(&sprd_bc_timer, "sprd-broadcast", 200,
					 cpu_possible_mask);
	}

	return 0;
}
TIMER_OF_DECLARE(sprd_scx30g, "sprd,scx30g-timer", sprd_scx30g_timer_init);
