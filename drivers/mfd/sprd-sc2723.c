// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SC2723 PMIC on the SCX30G ADI bus
 *
 * PMIC registers appear in a 4 KiB window, 16 bits each on a 32-bit stride.
 * Writes go straight to the window and are queued in a FIFO.  Reads are
 * indirect: the register's physical address goes into RD_CMD, then RD_DATA
 * is polled.
 *
 * The modem processor uses the same bus.  Every access, and every
 * read-modify-write, therefore runs under a hardware spinlock; regmap takes
 * it for us.
 *
 * The register layout differs from the ADI master in drivers/spi/
 * spi-sprd-adi.c (SC9860): everything from GSSI_CFG0 on sits 4 bytes lower.
 */
#include <linux/delay.h>
#include <linux/hwspinlock.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

/* ADI master */
#define ADI_CHNL_PRI		0x08
#define ADI_GSSI_CFG0		0x1c
#define   GSSI_FRAME_LEN(x)	((x) & 0x3f)
#define   GSSI_DATA_LEN(x)	(((x) >> 11) & 0x1f)
#define ADI_RD_CMD		0x24
#define ADI_RD_DATA		0x28
#define   RD_CMD_BUSY		BIT(31)
#define   RD_ADDR(x)		(((x) >> 16) & 0x7fff)
#define   RD_VALUE(x)		((x) & 0xffff)
#define ADI_FIFO_STS		0x2c
#define   FIFO_EMPTY		BIT(10)
#define   FIFO_FULL		BIT(11)
#define ADI_CHNL_EN		0x3c
#define   CHNL_EN_AUDIO		(BIT(2) | BIT(3))

#define ADI_TIMEOUT_US		1000

/* PMIC */
#define SC2723_INT_MASK_STS	0x380
#define SC2723_INT_EN		0x388
#define SC2723_NR_IRQS		11
#define SC2723_MODULE_EN	0x800
#define   MODULE_EN_EIC		BIT(3)
#define   MODULE_EN_WDG		BIT(2)
#define   MODULE_EN_RTC		BIT(1)
#define SC2723_RTC_CLK_EN	0x808
#define SC2723_CHIP_ID_LOW	0x93c
#define SC2723_CHIP_ID_HIGH	0x940
#define SC2723_CHIP_ID		0x2723

struct sc2723 {
	struct device *dev;
	void __iomem *adi;
	void __iomem *window;
	phys_addr_t window_phys;
	u32 echo_mask;
	struct regmap *regmap;
	struct regmap_irq irqs[SC2723_NR_IRQS];
	struct regmap_irq_chip irq_chip;
	struct regmap_irq_chip_data *irq_data;
	int irq;
};

/* regmap calls these two with the hardware spinlock held, IRQs off */
static int sc2723_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct sc2723 *pmic = context;
	u32 addr = pmic->window_phys + reg;
	u32 data;
	int ret;

	writel(addr, pmic->adi + ADI_RD_CMD);
	ret = readl_poll_timeout_atomic(pmic->adi + ADI_RD_DATA, data,
					!(data & RD_CMD_BUSY), 0,
					ADI_TIMEOUT_US);
	if (ret) {
		dev_err_ratelimited(pmic->dev, "read of %#x timed out\n", reg);
		return ret;
	}

	/* the reply echoes the low address bits */
	if ((RD_ADDR(data) & pmic->echo_mask) != (addr & pmic->echo_mask)) {
		dev_err_ratelimited(pmic->dev, "read of %#x answered %#x\n",
				    reg, data);
		return -EIO;
	}

	*val = RD_VALUE(data);
	return 0;
}

static int sc2723_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct sc2723 *pmic = context;
	u32 sts;
	int ret;

	ret = readl_poll_timeout_atomic(pmic->adi + ADI_FIFO_STS, sts,
					!(sts & FIFO_FULL), 0, ADI_TIMEOUT_US);
	if (ret)
		goto err;

	writel(val, pmic->window + reg);

	/* a read may overtake queued writes, so wait until this one is out */
	ret = readl_poll_timeout_atomic(pmic->adi + ADI_FIFO_STS, sts,
					sts & FIFO_EMPTY, 0, ADI_TIMEOUT_US);
	if (!ret)
		return 0;
err:
	dev_err_ratelimited(pmic->dev, "write of %#x timed out\n", reg);
	return ret;
}

static void sc2723_adi_init(struct sc2723 *pmic)
{
	u32 cfg;

	/*
	 * The boot loader and the modem already use the bus: never reset it.
	 * All channels share one priority, and the audio channels are on.
	 */
	writel(0, pmic->adi + ADI_CHNL_PRI);
	writel(readl(pmic->adi + ADI_CHNL_EN) | CHNL_EN_AUDIO,
	       pmic->adi + ADI_CHNL_EN);

	cfg = readl(pmic->adi + ADI_GSSI_CFG0);
	pmic->echo_mask = BIT(GSSI_FRAME_LEN(cfg) - GSSI_DATA_LEN(cfg) + 1) - 1;
}

static int sc2723_probe(struct platform_device *pdev)
{
	struct regmap_config config = {
		.reg_bits	= 32,
		.val_bits	= 16,
		.reg_stride	= 4,
		.max_register	= 0xffc,
		.reg_read	= sc2723_reg_read,
		.reg_write	= sc2723_reg_write,
		.fast_io	= true,
		.use_hwlock	= true,
		.hwlock_mode	= HWLOCK_IRQSTATE,
	};
	struct device *dev = &pdev->dev;
	unsigned int id_low, id_high;
	struct resource *res;
	struct sc2723 *pmic;
	int irq, ret, i;

	ret = of_hwspin_lock_get_id(dev->of_node, 0);
	if (ret < 0) {
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "no hardware spinlock: %d\n", ret);
		return ret;
	}
	config.hwlock_id = ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	pmic = devm_kzalloc(dev, sizeof(*pmic), GFP_KERNEL);
	if (!pmic)
		return -ENOMEM;
	pmic->dev = dev;
	pmic->irq = irq;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	pmic->adi = devm_ioremap_resource(dev, res);
	if (IS_ERR(pmic->adi))
		return PTR_ERR(pmic->adi);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	pmic->window = devm_ioremap_resource(dev, res);
	if (IS_ERR(pmic->window))
		return PTR_ERR(pmic->window);
	pmic->window_phys = res->start;

	sc2723_adi_init(pmic);

	pmic->regmap = devm_regmap_init(dev, NULL, pmic, &config);
	if (IS_ERR(pmic->regmap)) {
		dev_err(dev, "no regmap: %ld\n", PTR_ERR(pmic->regmap));
		return PTR_ERR(pmic->regmap);
	}

	ret = regmap_read(pmic->regmap, SC2723_CHIP_ID_HIGH, &id_high);
	if (!ret)
		ret = regmap_read(pmic->regmap, SC2723_CHIP_ID_LOW, &id_low);
	if (ret)
		return ret;
	if (id_high != SC2723_CHIP_ID) {
		dev_err(dev, "unexpected chip ID %04x%04x\n", id_high, id_low);
		return -ENODEV;
	}
	dev_info(dev, "PMIC chip ID %04x%04x\n", id_high, id_low);

	/* clocks for the functions that have a driver; others stay as found */
	ret = regmap_update_bits(pmic->regmap, SC2723_MODULE_EN,
				 MODULE_EN_EIC | MODULE_EN_WDG | MODULE_EN_RTC,
				 MODULE_EN_EIC | MODULE_EN_WDG | MODULE_EN_RTC);
	if (!ret)
		ret = regmap_update_bits(pmic->regmap, SC2723_RTC_CLK_EN,
				MODULE_EN_EIC | MODULE_EN_WDG | MODULE_EN_RTC,
				MODULE_EN_EIC | MODULE_EN_WDG | MODULE_EN_RTC);
	if (ret)
		return ret;

	for (i = 0; i < SC2723_NR_IRQS; i++)
		pmic->irqs[i].mask = BIT(i);

	pmic->irq_chip.name		= dev_name(dev);
	pmic->irq_chip.status_base	= SC2723_INT_MASK_STS;
	pmic->irq_chip.mask_base	= SC2723_INT_EN;
	pmic->irq_chip.mask_invert	= true;
	pmic->irq_chip.num_regs		= 1;
	pmic->irq_chip.irqs		= pmic->irqs;
	pmic->irq_chip.num_irqs		= SC2723_NR_IRQS;

	ret = devm_regmap_add_irq_chip(dev, pmic->regmap, irq,
				       IRQF_ONESHOT, 0,
				       &pmic->irq_chip, &pmic->irq_data);
	if (ret) {
		dev_err(dev, "no interrupt controller: %d\n", ret);
		return ret;
	}

	platform_set_drvdata(pdev, pmic);
	return devm_of_platform_populate(dev);
}

/*
 * Power key, alarm clock and charger all arrive through this one interrupt,
 * so it always ends sleep.
 */
static int __maybe_unused sc2723_suspend(struct device *dev)
{
	struct sc2723 *pmic = dev_get_drvdata(dev);

	return enable_irq_wake(pmic->irq);
}

static int __maybe_unused sc2723_resume(struct device *dev)
{
	struct sc2723 *pmic = dev_get_drvdata(dev);

	return disable_irq_wake(pmic->irq);
}

static SIMPLE_DEV_PM_OPS(sc2723_pm_ops, sc2723_suspend, sc2723_resume);

static const struct of_device_id sc2723_of_match[] = {
	{ .compatible = "sprd,scx30g-sc2723" },
	{ }
};

static struct platform_driver sc2723_driver = {
	.probe	= sc2723_probe,
	.driver	= {
		.name			= "sprd-sc2723",
		.of_match_table		= sc2723_of_match,
		.pm			= &sc2723_pm_ops,
		.suppress_bind_attrs	= true,
	},
};

/* before the drivers that depend on its rails, clocks and interrupts */
static int __init sc2723_init(void)
{
	return platform_driver_register(&sc2723_driver);
}
subsys_initcall(sc2723_init);
