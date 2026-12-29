// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum VSP video codec (SCX30G)
 *
 * Spreadtrum's codec libraries program the hardware themselves: they map its
 * registers and only ask the kernel for power, clock, a lock and to wait for
 * the interrupt.  So whoever may open the device can make it read and write
 * any memory.  The node belongs to root unless userspace decides otherwise.
 *
 * Interface and registers from sprd_vsp_sc8830.c of the vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <soc/sprd/scx30g-mm.h>

#include "sprd-vsp.h"

/* accelerator part */
#define ARM_INT_STS		0x0010
#define ARM_INT_CLR		0x0018
#define   ARM_INT_ALL		(BIT(0) | BIT(1) | BIT(2))
/* codec part */
#define VSP_INT_STS		0x1000
#define VSP_INT_CLR		0x1008
#define   VSP_INT_VLC_DONE	BIT(1)
#define   VSP_INT_MBW_DONE	BIT(2)
#define   VSP_INT_VLD_ERROR	BIT(4)
#define   VSP_INT_TIMEOUT	BIT(5)
#define   VSP_INT_ALL		(VSP_INT_VLC_DONE | VSP_INT_MBW_DONE |	\
				 VSP_INT_VLD_ERROR | VSP_INT_TIMEOUT)

/* what VSP_COMPLETE reports besides those bits */
#define STATUS_NOTHING		0xff
#define STATUS_INTERRUPTED	BIT(30)
#define STATUS_NO_INTERRUPT	BIT(31)

#define ACQUIRE_TIMEOUT		msecs_to_jiffies(500)
#define COMPLETE_TIMEOUT	msecs_to_jiffies(200)

#define CAPABILITY_SCX30G	2
#define MAX_BUFFERS		64

static const unsigned long vsp_rates[] = {
	256000000, 192000000, 128000000, 76800000
};

struct vsp {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *base, *ahb, *clk;
	phys_addr_t phys;
	struct semaphore lock;		/* handed over between processes */
	struct mutex state;		/* owner, enabled, level, buffers */
	struct vsp_file *owner;
	unsigned int level;
	bool enabled;

	wait_queue_head_t wait;
	spinlock_t irq_lock;		/* status, done */
	u32 status;
	bool done;
};

struct vsp_file {
	struct vsp *vsp;
	struct list_head buffers;
	int n_buffers;
};

struct vsp_buffer {
	struct list_head list;
	struct dma_buf *buf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	u32 address, size;
};

static irqreturn_t vsp_interrupt(int irq, void *data)
{
	struct vsp *vsp = data;
	u32 sts, acc;

	/* off: the line belongs to us alone, but do not touch the registers */
	if (!READ_ONCE(vsp->enabled))
		return IRQ_NONE;

	sts = readl(vsp->base + VSP_INT_STS) & VSP_INT_ALL;
	acc = readl(vsp->base + ARM_INT_STS) & ARM_INT_ALL;
	if (!sts && !acc)
		return IRQ_NONE;

	/* the libraries expect one bit at a time, in this order */
	if (sts)
		sts = BIT(__ffs(sts));
	writel(sts, vsp->base + VSP_INT_CLR);
	writel(acc, vsp->base + ARM_INT_CLR);

	spin_lock(&vsp->irq_lock);
	vsp->status = sts ?: STATUS_NOTHING;
	vsp->done = true;
	spin_unlock(&vsp->irq_lock);
	wake_up_interruptible(&vsp->wait);
	return IRQ_HANDLED;
}

static void vsp_set_clock(struct vsp *vsp, unsigned int level)
{
	/* the selector counts the other way round */
	writel(ARRAY_SIZE(vsp_rates) - 1 - level, vsp->clk);
	vsp->level = level;
}

/* only while the domain is on; the state lock keeps others out */
static void vsp_enable(struct vsp *vsp, bool on)
{
	if (on == vsp->enabled)
		return;
	if (on) {
		pm_stay_awake(vsp->dev);
		vsp_set_clock(vsp, vsp->level);
		scx30g_mm_update(vsp->ahb + MM_AHB_EB, 0, MM_VSP_EB);
		scx30g_mm_update(vsp->ahb + MM_GEN_CKG_CFG, 0, MM_VSP_CKG_EN);
		readl(vsp->ahb + MM_GEN_CKG_CFG);
		udelay(1);
		WRITE_ONCE(vsp->enabled, true);
	} else {
		WRITE_ONCE(vsp->enabled, false);
		synchronize_irq(platform_get_irq(to_platform_device(vsp->dev),
						 0));
		scx30g_mm_update(vsp->ahb + MM_GEN_CKG_CFG, MM_VSP_CKG_EN, 0);
		scx30g_mm_update(vsp->ahb + MM_AHB_EB, MM_VSP_EB, 0);
		pm_relax(vsp->dev);
	}
}

static void vsp_reset(struct vsp *vsp)
{
	scx30g_mm_update(vsp->ahb + MM_AHB_RST, 0, MM_VSP_SOFT_RST);
	readl(vsp->ahb + MM_AHB_RST);
	udelay(1);
	scx30g_mm_update(vsp->ahb + MM_AHB_RST, MM_VSP_SOFT_RST, 0);
}

static long vsp_complete(struct vsp *vsp, u32 __user *arg)
{
	unsigned long flags;
	u32 status;
	long ret;

	ret = wait_event_interruptible_timeout(vsp->wait, vsp->done,
					       COMPLETE_TIMEOUT);

	spin_lock_irqsave(&vsp->irq_lock, flags);
	status = vsp->status;
	if (ret >= 0) {
		vsp->status = 0;
		vsp->done = false;
	}
	spin_unlock_irqrestore(&vsp->irq_lock, flags);

	if (ret < 0) {
		status |= STATUS_INTERRUPTED;
		ret = -EINTR;
	} else if (ret == 0) {
		dev_err_ratelimited(vsp->dev, "no interrupt\n");
		status |= STATUS_NO_INTERRUPT;
		if (vsp->enabled) {
			writel(VSP_INT_ALL, vsp->base + VSP_INT_CLR);
			writel(ARM_INT_ALL, vsp->base + ARM_INT_CLR);
		}
		ret = -ETIMEDOUT;
	} else {
		ret = 0;
	}
	return put_user(status, arg) ? -EFAULT : ret;
}

static void vsp_free_buffer(struct vsp_buffer *b)
{
	list_del(&b->list);
	dma_buf_unmap_attachment(b->attach, b->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(b->buf, b->attach);
	dma_buf_put(b->buf);
	kfree(b);
}

static long vsp_map_buffer(struct vsp_file *file,
			   struct sprd_vsp_buffer __user *arg)
{
	struct vsp *vsp = file->vsp;
	struct sprd_vsp_buffer req;
	struct vsp_buffer *b, *old;
	struct scatterlist *sg;
	dma_addr_t next;
	long ret = 0;
	int i;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->buf = dma_buf_get(req.fd);
	if (IS_ERR(b->buf)) {
		ret = PTR_ERR(b->buf);
		goto err_free;
	}

	/* the same buffers come again and again */
	mutex_lock(&vsp->state);
	list_for_each_entry(old, &file->buffers, list) {
		if (old->buf != b->buf)
			continue;
		req.address = old->address;
		req.size = old->size;
		mutex_unlock(&vsp->state);
		goto known;
	}
	mutex_unlock(&vsp->state);

	b->attach = dma_buf_attach(b->buf, vsp->dev);
	if (IS_ERR(b->attach)) {
		ret = PTR_ERR(b->attach);
		goto err_put;
	}
	b->sgt = dma_buf_map_attachment(b->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(b->sgt)) {
		ret = PTR_ERR(b->sgt);
		goto err_detach;
	}

	next = sg_dma_address(b->sgt->sgl);
	b->address = next;
	for_each_sg(b->sgt->sgl, sg, b->sgt->nents, i) {
		/* behind an IOMMU, the first entry can stand for all */
		if (!sg_dma_len(sg))
			break;
		if (sg_dma_address(sg) != next) {
			ret = -EINVAL;
			goto err_unmap;
		}
		next += sg_dma_len(sg);
	}
	b->size = next - b->address;

	mutex_lock(&vsp->state);
	if (file->n_buffers == MAX_BUFFERS) {
		mutex_unlock(&vsp->state);
		ret = -ENOSPC;
		goto err_unmap;
	}
	list_add(&b->list, &file->buffers);
	file->n_buffers++;
	req.address = b->address;
	req.size = b->size;
	mutex_unlock(&vsp->state);
	/* on a fault the buffer goes when the file is closed */
	return copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;

known:
	if (copy_to_user(arg, &req, sizeof(req)))
		ret = -EFAULT;
	goto err_put;

err_unmap:
	dma_buf_unmap_attachment(b->attach, b->sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(b->buf, b->attach);
err_put:
	dma_buf_put(b->buf);
err_free:
	kfree(b);
	return ret;
}

static void vsp_let_go(struct vsp_file *file)
{
	struct vsp *vsp = file->vsp;

	vsp_enable(vsp, false);
	vsp->owner = NULL;
	up(&vsp->lock);
}

static long vsp_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct vsp_file *file = filp->private_data;
	struct vsp *vsp = file->vsp;
	u32 __user *uarg = (u32 __user *)arg;
	unsigned long flags;
	unsigned int val;
	long ret = 0;

	switch (cmd) {
	case VSP_CAPABILITY:
		return put_user(CAPABILITY_SCX30G, uarg);
	case VSP_HW_INFO:		/* "is the multimedia block on?" */
		return put_user(BIT(25), uarg);
	case VSP_GET_FREQ:
		return put_user(vsp->level, uarg);
	case VSP_MAP_BUFFER:
		return vsp_map_buffer(file, (void __user *)arg);
	case VSP_CONFIG_FREQ:
		if (get_user(val, uarg))
			return -EFAULT;
		mutex_lock(&vsp->state);
		vsp_set_clock(vsp, val < ARRAY_SIZE(vsp_rates) ? val : 0);
		mutex_unlock(&vsp->state);
		return 0;
	case VSP_ACQUIRE:
		if (READ_ONCE(vsp->owner) == file)
			return -EDEADLK;
		ret = down_timeout(&vsp->lock, ACQUIRE_TIMEOUT);
		if (ret)
			return ret;
		spin_lock_irqsave(&vsp->irq_lock, flags);
		vsp->status = 0;
		vsp->done = false;
		spin_unlock_irqrestore(&vsp->irq_lock, flags);
		WRITE_ONCE(vsp->owner, file);
		return 0;
	}

	if (READ_ONCE(vsp->owner) != file)
		return -EPERM;
	if (cmd == VSP_COMPLETE)
		return vsp_complete(vsp, uarg);

	mutex_lock(&vsp->state);
	switch (cmd) {
	case VSP_ENABLE:
		vsp_enable(vsp, true);
		break;
	case VSP_DISABLE:
		vsp_enable(vsp, false);
		break;
	case VSP_RESET:
		vsp_reset(vsp);
		break;
	case VSP_RELEASE:
		vsp_let_go(file);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&vsp->state);
	return ret;
}

static int vsp_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct vsp *vsp = ((struct vsp_file *)filp->private_data)->vsp;

	if (vma->vm_end - vma->vm_start > SPRD_VSP_MAP_SIZE)
		return -EINVAL;
	/* the libraries pass any offset; there is only one thing to map */
	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	return io_remap_pfn_range(vma, vma->vm_start, vsp->phys >> PAGE_SHIFT,
				  vma->vm_end - vma->vm_start,
				  vma->vm_page_prot);
}

static int vsp_open(struct inode *inode, struct file *filp)
{
	struct vsp *vsp = container_of(filp->private_data, struct vsp, misc);
	struct vsp_file *file;
	int ret;

	file = kzalloc(sizeof(*file), GFP_KERNEL);
	if (!file)
		return -ENOMEM;
	file->vsp = vsp;
	INIT_LIST_HEAD(&file->buffers);

	ret = pm_runtime_get_sync(vsp->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(vsp->dev);
		kfree(file);
		return ret;
	}
	filp->private_data = file;
	return 0;
}

static int vsp_release(struct inode *inode, struct file *filp)
{
	struct vsp_file *file = filp->private_data;
	struct vsp *vsp = file->vsp;
	struct vsp_buffer *b, *next;

	mutex_lock(&vsp->state);
	if (vsp->owner == file) {
		/* died at work: stop it before its memory goes away */
		if (vsp->enabled)
			vsp_reset(vsp);
		vsp_let_go(file);
	}
	list_for_each_entry_safe(b, next, &file->buffers, list)
		vsp_free_buffer(b);
	mutex_unlock(&vsp->state);
	pm_runtime_put(vsp->dev);
	kfree(file);
	return 0;
}

static const struct file_operations vsp_fops = {
	.owner		= THIS_MODULE,
	.open		= vsp_open,
	.release	= vsp_release,
	.unlocked_ioctl	= vsp_ioctl,
	.mmap		= vsp_mmap,
	.llseek		= noop_llseek,
};

static void vsp_pm_disable(void *data)
{
	pm_runtime_disable(data);
}

static int vsp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource *res, ahb;
	struct vsp *vsp;
	int irq, ret;

	/* 4.19 probes even when the power domain is missing */
	if (!dev->pm_domain)
		return -EPROBE_DEFER;

	vsp = devm_kzalloc(dev, sizeof(*vsp), GFP_KERNEL);
	if (!vsp)
		return -ENOMEM;
	vsp->dev = dev;
	sema_init(&vsp->lock, 1);
	mutex_init(&vsp->state);
	spin_lock_init(&vsp->irq_lock);
	init_waitqueue_head(&vsp->wait);
	platform_set_drvdata(pdev, vsp);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	vsp->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(vsp->base))
		return PTR_ERR(vsp->base);
	vsp->phys = res->start;
	vsp->clk = devm_ioremap_resource(dev,
			platform_get_resource(pdev, IORESOURCE_MEM, 1));
	if (IS_ERR(vsp->clk))
		return PTR_ERR(vsp->clk);
	np = of_parse_phandle(dev->of_node, "sprd,syscon-mm-ahb", 0);
	ret = np ? of_address_to_resource(np, 0, &ahb) : -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;
	vsp->ahb = devm_ioremap(dev, ahb.start, resource_size(&ahb));
	if (!vsp->ahb)
		return -ENOMEM;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, vsp_interrupt, 0, "sprd-vsp", vsp);
	if (ret)
		return ret;

	/* with an IOMMU, a buffer is in one piece for the codec, however large */
	if (!dev->dma_parms) {
		dev->dma_parms = devm_kzalloc(dev, sizeof(*dev->dma_parms),
					      GFP_KERNEL);
		if (!dev->dma_parms)
			return -ENOMEM;
	}
	ret = dma_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	device_init_wakeup(dev, true);
	pm_runtime_enable(dev);
	ret = devm_add_action_or_reset(dev, vsp_pm_disable, dev);
	if (ret)
		return ret;

	vsp->misc.minor = MISC_DYNAMIC_MINOR;
	vsp->misc.name = "sprd_vsp";
	vsp->misc.fops = &vsp_fops;
	vsp->misc.parent = dev;
	return misc_register(&vsp->misc);
}

static int vsp_remove(struct platform_device *pdev)
{
	struct vsp *vsp = platform_get_drvdata(pdev);

	misc_deregister(&vsp->misc);
	return 0;
}

static const struct of_device_id vsp_of_match[] = {
	{ .compatible = "sprd,scx30g-vsp" },
	{ }
};
MODULE_DEVICE_TABLE(of, vsp_of_match);

static struct platform_driver vsp_driver = {
	.probe	= vsp_probe,
	.remove	= vsp_remove,
	.driver	= {
		.name			= "sprd-vsp",
		.of_match_table		= vsp_of_match,
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(vsp_driver);

MODULE_DESCRIPTION("Spreadtrum VSP video codec");
MODULE_LICENSE("GPL v2");
