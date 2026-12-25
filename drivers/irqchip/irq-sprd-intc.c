// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G secondary interrupt controllers (INTC0-3 and AON mux)
 *
 * These blocks mirror the GIC's enables: an SPI has a bit in one of the four
 * AP controllers, and interrupts from the always-on domain also share a bit
 * in the AON mux.  The domain is stacked on top of the GIC, whose driver is
 * used unchanged.
 *
 * Tables from arch/arm/mach-sc/irq.c of the vendor 3.10 kernel.
 */
#include <linux/bitmap.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <dt-bindings/interrupt-controller/arm-gic.h>
#include <soc/sprd/glb.h>

#define INTC_IRQ_EN		0x08
#define INTC_IRQ_DIS		0x0c
#define INTC_FIQ_DIS		0x2c

#define INTC_NR_BANKS		4
#define INTC_NR_SPIS		128
#define INTC_NO_MUX		0xff

/* clock gates */
#define AP_APB_EB		0x0000
#define   INTC0_3_EB		GENMASK(22, 19)
#define AON_APB_EB0		0x0000
#define   INTC_EB		BIT(15)

struct sprd_intc {
	void __iomem *bank[INTC_NR_BANKS];
	void __iomem *aon;
	raw_spinlock_t lock;
	DECLARE_BITMAP(unmasked, INTC_NR_SPIS);
	u8 mux[INTC_NR_SPIS];		/* AON mux bit, or INTC_NO_MUX */
	u8 mux_users[32];		/* unmasked SPIs behind each mux bit */
};

static const struct { u8 spi, bit; } sprd_aon_mux[] __initconst = {
	{  28,  2 }, {  29,  2 }, {  30,  2 }, {  31,  2 },
	{ 118,  2 }, { 119,  2 }, { 120,  2 }, { 121,  2 },
	{  21,  3 }, {  22,  3 }, {  23,  3 }, {  24,  3 },
	{  20,  4 }, {  25,  4 }, {  27,  4 }, {  34,  4 },
	{  35,  4 }, {  36,  4 }, {  38,  4 },
	{  40,  5 }, {  41,  5 }, {  42,  5 }, {  43,  5 },
	{  44,  5 }, {  45,  5 },
	{  39,  6 },
	{  83,  7 }, {  84,  7 }, {  85,  7 },
	{  67,  8 }, {  68,  8 }, {  69,  8 },
	{  70,  9 }, {  71,  9 }, {  72,  9 },
	{  73, 10 }, {  74, 10 },
	{ 123, 11 }, { 124, 11 },
	{  26, 12 }, { 122, 12 },
	{  86, 13 },
	{  37, 14 },
};

/* PPIs and SGIs do not pass through these controllers. */
static bool sprd_intc_is_spi(irq_hw_number_t hwirq)
{
	return hwirq >= 32 && hwirq < 32 + INTC_NR_SPIS;
}

static void sprd_intc_mask(struct irq_data *d)
{
	struct sprd_intc *intc = irq_data_get_irq_chip_data(d);
	unsigned int spi = d->hwirq - 32;
	unsigned long flags;
	u8 mux;

	irq_chip_mask_parent(d);

	if (!sprd_intc_is_spi(d->hwirq))
		return;

	raw_spin_lock_irqsave(&intc->lock, flags);
	if (__test_and_clear_bit(spi, intc->unmasked)) {
		writel_relaxed(BIT(spi % 32), intc->bank[spi / 32] + INTC_IRQ_DIS);
		mux = intc->mux[spi];
		if (mux != INTC_NO_MUX && !--intc->mux_users[mux])
			writel_relaxed(BIT(mux), intc->aon + INTC_IRQ_DIS);
	}
	raw_spin_unlock_irqrestore(&intc->lock, flags);
}

static void sprd_intc_unmask(struct irq_data *d)
{
	struct sprd_intc *intc = irq_data_get_irq_chip_data(d);
	unsigned int spi = d->hwirq - 32;
	unsigned long flags;
	u8 mux;

	if (sprd_intc_is_spi(d->hwirq)) {
		raw_spin_lock_irqsave(&intc->lock, flags);
		if (!__test_and_set_bit(spi, intc->unmasked)) {
			mux = intc->mux[spi];
			if (mux != INTC_NO_MUX && !intc->mux_users[mux]++)
				writel_relaxed(BIT(mux),
					       intc->aon + INTC_IRQ_EN);
			writel_relaxed(BIT(spi % 32),
				       intc->bank[spi / 32] + INTC_IRQ_EN);
		}
		raw_spin_unlock_irqrestore(&intc->lock, flags);
	}

	irq_chip_unmask_parent(d);
}

static struct irq_chip sprd_intc_chip = {
	.name			= "SPRD-INTC",
	.irq_mask		= sprd_intc_mask,
	.irq_unmask		= sprd_intc_unmask,
	.irq_eoi		= irq_chip_eoi_parent,
	.irq_set_type		= irq_chip_set_type_parent,
	.irq_retrigger		= irq_chip_retrigger_hierarchy,
#ifdef CONFIG_SMP
	.irq_set_affinity	= irq_chip_set_affinity_parent,
#endif
	.flags			= IRQCHIP_MASK_ON_SUSPEND |
				  IRQCHIP_SKIP_SET_WAKE,
};

static int sprd_intc_translate(struct irq_domain *d, struct irq_fwspec *fwspec,
			       unsigned long *hwirq, unsigned int *type)
{
	if (!is_of_node(fwspec->fwnode) || fwspec->param_count != 3)
		return -EINVAL;

	*hwirq = fwspec->param[1] + (fwspec->param[0] == GIC_SPI ? 32 : 16);
	*type = fwspec->param[2] & IRQ_TYPE_SENSE_MASK;
	return 0;
}

static int sprd_intc_alloc(struct irq_domain *domain, unsigned int virq,
			   unsigned int nr_irqs, void *arg)
{
	struct irq_fwspec *fwspec = arg;
	struct irq_fwspec parent = *fwspec;
	irq_hw_number_t hwirq;
	unsigned int type, i;
	int ret;

	ret = sprd_intc_translate(domain, fwspec, &hwirq, &type);
	if (ret)
		return ret;

	for (i = 0; i < nr_irqs; i++)
		irq_domain_set_hwirq_and_chip(domain, virq + i, hwirq + i,
					      &sprd_intc_chip,
					      domain->host_data);

	parent.fwnode = domain->parent->fwnode;
	return irq_domain_alloc_irqs_parent(domain, virq, nr_irqs, &parent);
}

static const struct irq_domain_ops sprd_intc_domain_ops = {
	.translate	= sprd_intc_translate,
	.alloc		= sprd_intc_alloc,
	.free		= irq_domain_free_irqs_common,
};

static int __init sprd_intc_init(struct device_node *node,
				 struct device_node *parent)
{
	struct irq_domain *parent_domain, *domain;
	struct regmap *ap_apb, *aon_apb;
	struct sprd_intc *intc;
	int i, ret;

	parent_domain = irq_find_host(parent);
	if (!parent_domain) {
		pr_err("%pOF: no parent domain\n", node);
		return -EINVAL;
	}

	ap_apb = syscon_regmap_lookup_by_phandle(node, "sprd,syscon-ap-apb");
	aon_apb = syscon_regmap_lookup_by_phandle(node, "sprd,syscon-aon-apb");
	if (IS_ERR(ap_apb) || IS_ERR(aon_apb)) {
		pr_err("%pOF: clock gate registers missing\n", node);
		return -ENODEV;
	}

	intc = kzalloc(sizeof(*intc), GFP_KERNEL);
	if (!intc)
		return -ENOMEM;
	raw_spin_lock_init(&intc->lock);

	ret = -ENOMEM;
	for (i = 0; i < INTC_NR_BANKS; i++) {
		intc->bank[i] = of_iomap(node, i);
		if (!intc->bank[i])
			goto err_unmap;
	}
	intc->aon = of_iomap(node, INTC_NR_BANKS);
	if (!intc->aon)
		goto err_unmap;

	memset(intc->mux, INTC_NO_MUX, sizeof(intc->mux));
	for (i = 0; i < ARRAY_SIZE(sprd_aon_mux); i++)
		intc->mux[sprd_aon_mux[i].spi] = sprd_aon_mux[i].bit;

	sprd_glb_set(ap_apb, AP_APB_EB, INTC0_3_EB);
	sprd_glb_set(aon_apb, AON_APB_EB0, INTC_EB);

	/* start with everything masked, whatever the bootloader left on */
	for (i = 0; i < INTC_NR_BANKS; i++) {
		writel_relaxed(~0, intc->bank[i] + INTC_IRQ_DIS);
		writel_relaxed(~0, intc->bank[i] + INTC_FIQ_DIS);
	}
	writel_relaxed(~0, intc->aon + INTC_IRQ_DIS);
	writel_relaxed(~0, intc->aon + INTC_FIQ_DIS);

	domain = irq_domain_add_hierarchy(parent_domain, 0, 32 + INTC_NR_SPIS,
					  node, &sprd_intc_domain_ops, intc);
	if (!domain)
		goto err_unmap;

	return 0;

err_unmap:
	if (intc->aon)
		iounmap(intc->aon);
	for (i = 0; i < INTC_NR_BANKS; i++)
		if (intc->bank[i])
			iounmap(intc->bank[i]);
	kfree(intc);
	return ret;
}
IRQCHIP_DECLARE(sprd_scx30g_intc, "sprd,scx30g-intc", sprd_intc_init);
