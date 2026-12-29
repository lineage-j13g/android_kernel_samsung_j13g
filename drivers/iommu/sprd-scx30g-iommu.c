// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G: IOMMU of the multimedia block
 *
 * One window of bus addresses for video codec, JPEG codec and camera
 * interface together.  Its page table is memory inside the IOMMU: one word per
 * page of 4 KiB with the address of the page.  There are no faults: a device
 * that uses an address without a page gets nonsense.
 *
 * The table loses its content with the power of the multimedia block, so a
 * copy is kept here.  The devices behind the IOMMU hold it active through
 * device links.
 *
 * Registers from sprd_iommu_common.c and sprd_iommu.h of the vendor 3.10
 * kernel.
 */
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>

#include <asm/dma-iommu.h>

#define MMU_CTRL		0x0000
#define   MMU_EN		BIT(0)
#define   MMU_TLB_EN		BIT(1)
#define   MMU_RAMCLK_DIV2_EN	BIT(2)	/* the table needs it */
/* bits 20 to 31: where the window starts */

#define WINDOW_START		0x20000000
#define NO_PAGE			0xffffffff

struct sprd_iommu {
	struct iommu_device iommu;
	struct device *dev;
	void __iomem *table, *ctrl;
	struct dma_iommu_mapping *mapping;
	u32 *pages;			/* the copy */
	unsigned int n_pages;
	spinlock_t lock;		/* the copy, the table, on */
	bool on;
};

struct sprd_iommu_domain {
	struct iommu_domain domain;
	struct sprd_iommu *mmu;
};

/* there is one, and iommu_domain_alloc() does not say for whom it asks */
static struct sprd_iommu *the_mmu;

static struct sprd_iommu_domain *to_sprd(struct iommu_domain *domain)
{
	return container_of(domain, struct sprd_iommu_domain, domain);
}

/* The TLB also remembers that there was no page.  Off and on empties it. */
static void sprd_iommu_flush(struct sprd_iommu *mmu)
{
	u32 ctrl = WINDOW_START | MMU_RAMCLK_DIV2_EN | MMU_EN;

	writel(ctrl, mmu->ctrl + MMU_CTRL);
	writel(ctrl | MMU_TLB_EN, mmu->ctrl + MMU_CTRL);
}

static int sprd_iommu_map(struct iommu_domain *domain, unsigned long iova,
			  phys_addr_t paddr, size_t size, int prot)
{
	struct sprd_iommu *mmu = to_sprd(domain)->mmu;
	unsigned int first = (iova - WINDOW_START) >> PAGE_SHIFT;
	unsigned int n = size >> PAGE_SHIFT, i;
	unsigned long flags;

	if (iova < WINDOW_START || first + n > mmu->n_pages)
		return -ERANGE;

	spin_lock_irqsave(&mmu->lock, flags);
	for (i = first; i < first + n; i++)
		if (mmu->pages[i] != NO_PAGE)
			break;
	if (i < first + n) {
		spin_unlock_irqrestore(&mmu->lock, flags);
		return -EADDRINUSE;
	}
	for (i = first; i < first + n; i++, paddr += PAGE_SIZE) {
		mmu->pages[i] = paddr;
		if (mmu->on)
			writel_relaxed(paddr, mmu->table + 4 * i);
	}
	if (mmu->on)
		sprd_iommu_flush(mmu);
	spin_unlock_irqrestore(&mmu->lock, flags);
	return 0;
}

static size_t sprd_iommu_unmap(struct iommu_domain *domain, unsigned long iova,
			       size_t size)
{
	struct sprd_iommu *mmu = to_sprd(domain)->mmu;
	unsigned int first = (iova - WINDOW_START) >> PAGE_SHIFT;
	unsigned int n = size >> PAGE_SHIFT, i;
	unsigned long flags;

	if (iova < WINDOW_START || first + n > mmu->n_pages)
		return 0;

	spin_lock_irqsave(&mmu->lock, flags);
	for (i = first; i < first + n; i++) {
		mmu->pages[i] = NO_PAGE;
		if (mmu->on)
			writel_relaxed(NO_PAGE, mmu->table + 4 * i);
	}
	if (mmu->on)
		sprd_iommu_flush(mmu);
	spin_unlock_irqrestore(&mmu->lock, flags);
	return size;
}

static phys_addr_t sprd_iommu_iova_to_phys(struct iommu_domain *domain,
					   dma_addr_t iova)
{
	struct sprd_iommu *mmu = to_sprd(domain)->mmu;
	unsigned int i = (iova - WINDOW_START) >> PAGE_SHIFT;
	u32 page;

	if (iova < WINDOW_START || i >= mmu->n_pages)
		return 0;
	page = READ_ONCE(mmu->pages[i]);
	return page == NO_PAGE ? 0 : page | (iova & ~PAGE_MASK);
}

static struct iommu_domain *sprd_iommu_domain_alloc(unsigned int type)
{
	struct sprd_iommu_domain *domain;

	if (type != IOMMU_DOMAIN_UNMANAGED || !the_mmu)
		return NULL;
	domain = kzalloc(sizeof(*domain), GFP_KERNEL);
	if (!domain)
		return NULL;
	domain->mmu = the_mmu;
	domain->domain.geometry.aperture_start = WINDOW_START;
	domain->domain.geometry.aperture_end = WINDOW_START +
			((dma_addr_t)the_mmu->n_pages << PAGE_SHIFT) - 1;
	domain->domain.geometry.force_aperture = true;
	return &domain->domain;
}

static void sprd_iommu_domain_free(struct iommu_domain *domain)
{
	kfree(to_sprd(domain));
}

/* All devices always see the one table; there is nothing to switch */
static int sprd_iommu_attach_dev(struct iommu_domain *domain,
				 struct device *dev)
{
	struct sprd_iommu *mmu = to_sprd(domain)->mmu;

	/* a second domain would write to the same table */
	if (mmu->mapping && domain != mmu->mapping->domain)
		return -EBUSY;
	return 0;
}

static void sprd_iommu_detach_dev(struct iommu_domain *domain,
				  struct device *dev)
{
}

static const struct iommu_ops sprd_iommu_ops;

static int sprd_iommu_of_xlate(struct device *dev, struct of_phandle_args *args)
{
	return 0;
}

static int sprd_iommu_add_device(struct device *dev)
{
	struct iommu_group *group;
	int ret;

	if (!dev->iommu_fwspec || dev->iommu_fwspec->ops != &sprd_iommu_ops)
		return -ENODEV;

	/* ARM's DMA code cannot attach a group of several devices */
	group = iommu_group_alloc();
	if (IS_ERR(group))
		return PTR_ERR(group);
	ret = iommu_group_add_device(group, dev);
	iommu_group_put(group);
	if (ret)
		return ret;

	if (!device_link_add(dev, the_mmu->dev, DL_FLAG_PM_RUNTIME)) {
		ret = -ENODEV;
		goto err_group;
	}
	ret = arm_iommu_attach_device(dev, the_mmu->mapping);
	if (ret)
		goto err_group;
	iommu_device_link(&the_mmu->iommu, dev);
	return 0;

err_group:
	iommu_group_remove_device(dev);
	return ret;
}

static void sprd_iommu_remove_device(struct device *dev)
{
	if (!dev->iommu_fwspec || dev->iommu_fwspec->ops != &sprd_iommu_ops)
		return;
	iommu_device_unlink(&the_mmu->iommu, dev);
	arm_iommu_detach_device(dev);
	iommu_group_remove_device(dev);
	iommu_fwspec_free(dev);
}

static const struct iommu_ops sprd_iommu_ops = {
	.domain_alloc	= sprd_iommu_domain_alloc,
	.domain_free	= sprd_iommu_domain_free,
	.attach_dev	= sprd_iommu_attach_dev,
	.detach_dev	= sprd_iommu_detach_dev,
	.map		= sprd_iommu_map,
	.unmap		= sprd_iommu_unmap,
	.iova_to_phys	= sprd_iommu_iova_to_phys,
	.add_device	= sprd_iommu_add_device,
	.remove_device	= sprd_iommu_remove_device,
	.of_xlate	= sprd_iommu_of_xlate,
	/* larger ones are just more entries, but fewer calls */
	.pgsize_bitmap	= SZ_4K | SZ_64K | SZ_1M,
};

static int sprd_iommu_runtime_resume(struct device *dev)
{
	struct sprd_iommu *mmu = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&mmu->lock, flags);
	/* the clock of the table's memory comes with this */
	writel(WINDOW_START | MMU_RAMCLK_DIV2_EN, mmu->ctrl + MMU_CTRL);
	__iowrite32_copy(mmu->table, mmu->pages, mmu->n_pages);
	sprd_iommu_flush(mmu);
	mmu->on = true;
	spin_unlock_irqrestore(&mmu->lock, flags);
	return 0;
}

static int sprd_iommu_runtime_suspend(struct device *dev)
{
	struct sprd_iommu *mmu = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&mmu->lock, flags);
	mmu->on = false;
	writel(0, mmu->ctrl + MMU_CTRL);
	spin_unlock_irqrestore(&mmu->lock, flags);
	return 0;
}

static void sprd_iommu_free_pages(void *pages)
{
	vfree(pages);
}

static int sprd_iommu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sprd_iommu *mmu;
	struct resource *res;
	int ret;

	/* 4.19 probes even when the power domain is missing */
	if (!dev->pm_domain)
		return -EPROBE_DEFER;
	if (the_mmu)
		return -EBUSY;

	mmu = devm_kzalloc(dev, sizeof(*mmu), GFP_KERNEL);
	if (!mmu)
		return -ENOMEM;
	mmu->dev = dev;
	spin_lock_init(&mmu->lock);
	platform_set_drvdata(pdev, mmu);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	mmu->table = devm_ioremap_resource(dev, res);
	if (IS_ERR(mmu->table))
		return PTR_ERR(mmu->table);
	mmu->n_pages = resource_size(res) / 4;
	mmu->ctrl = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 1));
	if (IS_ERR(mmu->ctrl))
		return PTR_ERR(mmu->ctrl);

	mmu->pages = vmalloc(4 * mmu->n_pages);
	if (!mmu->pages)
		return -ENOMEM;
	memset(mmu->pages, 0xff, 4 * mmu->n_pages);	/* NO_PAGE */
	ret = devm_add_action_or_reset(dev, sprd_iommu_free_pages, mmu->pages);
	if (ret)
		return ret;

	pm_runtime_enable(dev);
	ret = iommu_device_sysfs_add(&mmu->iommu, dev, NULL, "%s",
				     dev_name(dev));
	if (ret)
		goto err_pm;
	iommu_device_set_ops(&mmu->iommu, &sprd_iommu_ops);
	iommu_device_set_fwnode(&mmu->iommu, &dev->of_node->fwnode);
	ret = iommu_device_register(&mmu->iommu);
	if (ret)
		goto err_sysfs;

	the_mmu = mmu;
	ret = bus_set_iommu(&platform_bus_type, &sprd_iommu_ops);
	if (ret)
		goto err_register;
	mmu->mapping = arm_iommu_create_mapping(&platform_bus_type,
			WINDOW_START, (u64)mmu->n_pages << PAGE_SHIFT);
	if (IS_ERR(mmu->mapping)) {
		ret = PTR_ERR(mmu->mapping);
		mmu->mapping = NULL;
		bus_set_iommu(&platform_bus_type, NULL);
		goto err_register;
	}
	return 0;

err_register:
	the_mmu = NULL;
	iommu_device_unregister(&mmu->iommu);
err_sysfs:
	iommu_device_sysfs_remove(&mmu->iommu);
err_pm:
	pm_runtime_disable(dev);
	return ret;
}

static const struct dev_pm_ops sprd_iommu_pm_ops = {
	SET_RUNTIME_PM_OPS(sprd_iommu_runtime_suspend,
			   sprd_iommu_runtime_resume, NULL)
	SET_LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				     pm_runtime_force_resume)
};

static const struct of_device_id sprd_iommu_of_match[] = {
	{ .compatible = "sprd,scx30g-mm-iommu" },
	{ }
};

static struct platform_driver sprd_iommu_driver = {
	.probe	= sprd_iommu_probe,
	.driver	= {
		.name			= "sprd-scx30g-iommu",
		.of_match_table		= sprd_iommu_of_match,
		.pm			= &sprd_iommu_pm_ops,
		.suppress_bind_attrs	= true,
	},
};

/* before the devices that use it; their drivers would not wait otherwise */
static int __init sprd_iommu_init(void)
{
	return platform_driver_register(&sprd_iommu_driver);
}
subsys_initcall_sync(sprd_iommu_init);
