// SPDX-License-Identifier: GPL-2.0
/*
 * Link to the modem processor of the Spreadtrum SCX30G family (SC7727S)
 *
 * The boot loader loads the modem's firmware and settings into RAM and starts
 * it, long before Linux.  All there is to do here is to answer it: both sides
 * exchange 8-byte messages over two rings and ring each other's doorbell.
 * Channels made of messages carry pipes, whose buffers lie in shared RAM.
 *
 * Every pipe becomes a character device with the name it has in the vendor
 * kernel: /dev/stty_w* take AT commands, /dev/slog_w0 is the modem's log, and
 * /dev/spipe_w* serve Android's modem daemons.  A pipe can be opened once the
 * modem has answered on its channel.
 *
 * This driver cannot load, stop or restart the modem, and it cannot store the
 * modem's settings.  That is up to a daemon, if there is one.  Not here:
 * network interfaces for mobile data, and sound for calls.
 *
 * Protocol from drivers/sipc of the vendor 3.10 kernel.
 */
#include <linux/cdev.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/genalloc.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <soc/sprd/glb.h>
#include <soc/sprd/sipc.h>

/* rings of messages, in the last page of the modem's RAM */
#define SMSG_RING_NR		128
#define SMSG_TX			0x000
#define SMSG_RX			0x400
#define SMSG_TX_RD		0x800
#define SMSG_TX_WR		0x804
#define SMSG_RX_RD		0x808
#define SMSG_RX_WR		0x80c

/* doorbells */
#define IPI_TO_CP		0x00
#define IPI_FROM_CP_CLR		0x04
#define   IPI_CP0		BIT(0)

/* AON_APB */
#define APB_EB0			0x0000
#define   IPI_EB		BIT(21)

/* a channel's shared RAM: the number of pipes, then this for each of them */
#define SBUF_HDR(pipe)		(4 + (pipe) * 32)
#define   TX_ADDR		0
#define   TX_SIZE		4
#define   TX_RD			8
#define   TX_WR			12
#define   RX_ADDR		16
#define   RX_SIZE		20
#define   RX_RD			24
#define   RX_WR			28

struct sipc_ring {
	u32 size;
	void __iomem *data, *rd, *wr;
	struct mutex lock;		/* one reader or writer at a time */
	wait_queue_head_t wait;
};

struct sipc_pipe {
	struct sipc_channel *ch;
	struct sipc_ring tx, rx;
};

struct sipc_channel_desc {
	const char *name;
	u8 id;
	u8 pipes;
	u32 tx_size, rx_size;
};

/* numbers and sizes are the modem firmware's */
static const struct sipc_channel_desc sipc_channels[] = {
	{ "spipe_w",	SMSG_CH_PIPE,	9,	0x1000,	0x1000 },
	{ "slog_w",	SMSG_CH_PLOG,	1,	0x8000,	0x40000 },
	{ "stty_w",	SMSG_CH_TTY,	32,	0x800,	0x800 },
};

struct sipc_channel {
	const struct sipc_channel_desc *desc;
	struct sipc *sipc;
	bool opened;			/* by the modem */
	bool ready;			/* the modem knows the buffers */
	unsigned int first_minor;
	void __iomem *smem;
	phys_addr_t smem_phys;
	struct sipc_pipe *pipes;
};

struct sipc {
	struct device *dev;
	void __iomem *ring, *ipi, *smem;
	struct resource smem_res;
	struct gen_pool *pool;
	spinlock_t tx_lock;
	struct sipc_channel channels[ARRAY_SIZE(sipc_channels)];
	struct wakeup_source *ws;
	struct cdev cdev;
	dev_t devt;
	unsigned int minors;
	struct class *class;
	/* for debugfs */
	unsigned long sent, received, dropped;
	u32 wanted;			/* channels that nobody here serves */
};

/* ---- messages ---- */

static int sipc_send(struct sipc *sipc, u8 channel, u8 type, u16 flag,
		     u32 value)
{
	struct sprd_smsg msg = {
		.channel	= channel,
		.type		= type,
		.flag		= cpu_to_le16(flag),
		.value		= cpu_to_le32(value),
	};
	unsigned long flags;
	int ret = 0;
	u32 wr;

	spin_lock_irqsave(&sipc->tx_lock, flags);
	wr = readl(sipc->ring + SMSG_TX_WR);
	if (wr - readl(sipc->ring + SMSG_TX_RD) >= SMSG_RING_NR) {
		ret = -EBUSY;
	} else {
		memcpy_toio(sipc->ring + SMSG_TX +
			    wr % SMSG_RING_NR * sizeof(msg), &msg, sizeof(msg));
		writel(wr + 1, sipc->ring + SMSG_TX_WR);
		writel(IPI_CP0, sipc->ipi + IPI_TO_CP);
		sipc->sent++;
	}
	spin_unlock_irqrestore(&sipc->tx_lock, flags);
	if (ret)
		dev_err_ratelimited(sipc->dev, "the modem takes no messages\n");
	return ret;
}

static void sipc_wake_pipes(struct sipc_channel *ch)
{
	int i;

	for (i = 0; i < ch->desc->pipes; i++) {
		wake_up_interruptible(&ch->pipes[i].rx.wait);
		wake_up_interruptible(&ch->pipes[i].tx.wait);
	}
}

static void sipc_receive(struct sipc *sipc, const struct sprd_smsg *msg)
{
	u32 value = le32_to_cpu(msg->value);
	u16 flag = le16_to_cpu(msg->flag);
	struct sipc_channel *ch = NULL;
	int i;

	if (msg->type == SMSG_TYPE_DIE) {
		dev_err(sipc->dev, "the modem has crashed\n");
		for (i = 0; i < ARRAY_SIZE(sipc->channels); i++) {
			WRITE_ONCE(sipc->channels[i].ready, false);
			sipc_wake_pipes(&sipc->channels[i]);
		}
		return;
	}
	for (i = 0; i < ARRAY_SIZE(sipc->channels); i++)
		if (sipc->channels[i].desc->id == msg->channel)
			ch = &sipc->channels[i];
	if (!ch) {
		sipc->dropped++;
		if (msg->type == SMSG_TYPE_OPEN && msg->channel < 32)
			sipc->wanted |= BIT(msg->channel);
		return;
	}

	switch (msg->type) {
	case SMSG_TYPE_OPEN:
		if (flag != SMSG_OPEN_MAGIC)
			break;
		/* ours went out in probe; later ones mean a restarted modem */
		if (ch->opened)
			sipc_send(sipc, msg->channel, SMSG_TYPE_OPEN,
				  SMSG_OPEN_MAGIC, 0);
		ch->opened = true;
		break;
	case SMSG_TYPE_CLOSE:
		sipc_send(sipc, msg->channel, SMSG_TYPE_CLOSE,
			  SMSG_CLOSE_MAGIC, 0);
		WRITE_ONCE(ch->ready, false);
		sipc_wake_pipes(ch);
		break;
	case SMSG_TYPE_CMD:
		if (flag != SMSG_CMD_SBUF_INIT)
			break;
		sipc_send(sipc, msg->channel, SMSG_TYPE_DONE,
			  SMSG_DONE_SBUF_INIT, ch->smem_phys);
		if (!ch->ready)
			dev_info(sipc->dev, "the modem answers on %s*\n",
				 ch->desc->name);
		WRITE_ONCE(ch->ready, true);
		break;
	case SMSG_TYPE_EVENT:
		if (value >= ch->desc->pipes)
			break;
		if (flag == SMSG_EVENT_SBUF_RDPTR)
			wake_up_interruptible(&ch->pipes[value].tx.wait);
		else if (flag == SMSG_EVENT_SBUF_WRPTR)
			wake_up_interruptible(&ch->pipes[value].rx.wait);
		break;
	}
}

static irqreturn_t sipc_irq(int irq, void *data)
{
	struct sipc *sipc = data;
	struct sprd_smsg msg;
	u32 rd, wr;

	writel(IPI_CP0, sipc->ipi + IPI_FROM_CP_CLR);

	rd = readl(sipc->ring + SMSG_RX_RD);
	wr = readl(sipc->ring + SMSG_RX_WR);
	/* never trust the other side with the length of a loop */
	if (wr - rd > SMSG_RING_NR) {
		dev_err_ratelimited(sipc->dev, "ring pointers %u, %u\n", rd,
				    wr);
		writel(wr, sipc->ring + SMSG_RX_RD);
		return IRQ_HANDLED;
	}
	while (rd != wr) {
		memcpy_fromio(&msg, sipc->ring + SMSG_RX +
			      rd % SMSG_RING_NR * sizeof(msg), sizeof(msg));
		writel(++rd, sipc->ring + SMSG_RX_RD);
		sipc->received++;
		sipc_receive(sipc, &msg);
	}
	/* let whoever waits for this run before the phone sleeps again */
	__pm_wakeup_event(sipc->ws, 500);
	return IRQ_HANDLED;
}

/* ---- pipes ---- */

static u32 sipc_ring_used(struct sipc_ring *ring)
{
	u32 used = readl(ring->wr) - readl(ring->rd);

	return min(used, ring->size);
}

static ssize_t sipc_read(struct file *file, char __user *buf, size_t len,
			 loff_t *pos)
{
	struct sipc_pipe *pipe = file->private_data;
	struct sipc_channel *ch = pipe->ch;
	struct sipc_ring *ring = &pipe->rx;
	u32 rd, used, offset, part;
	void *tmp;
	int ret;

	len = min_t(size_t, len, ring->size);
	if (!len)
		return 0;
	if (mutex_lock_interruptible(&ring->lock))
		return -ERESTARTSYS;
	ret = -EAGAIN;
	if ((file->f_flags & O_NONBLOCK) && !sipc_ring_used(ring) &&
	    READ_ONCE(ch->ready))
		goto out;
	ret = wait_event_interruptible(ring->wait, sipc_ring_used(ring) ||
				       !READ_ONCE(ch->ready));
	if (ret)
		goto out;
	ret = -EIO;
	if (!READ_ONCE(ch->ready))
		goto out;

	used = sipc_ring_used(ring);
	rmb();		/* the pointer first, then what it covers */
	len = min_t(size_t, len, used);
	rd = readl(ring->rd);
	offset = rd % ring->size;
	part = min_t(u32, len, ring->size - offset);
	ret = -ENOMEM;
	tmp = kvmalloc(len, GFP_KERNEL);
	if (!tmp)
		goto out;
	memcpy_fromio(tmp, ring->data + offset, part);
	memcpy_fromio(tmp + part, ring->data, len - part);
	ret = copy_to_user(buf, tmp, len) ? -EFAULT : len;
	kvfree(tmp);
	if (ret < 0)
		goto out;
	mb();		/* done with the data before giving it back */
	writel(rd + len, ring->rd);
	/* it was full: the modem waits for room */
	if (used == ring->size)
		sipc_send(ch->sipc, ch->desc->id, SMSG_TYPE_EVENT,
			  SMSG_EVENT_SBUF_RDPTR, pipe - ch->pipes);
out:
	mutex_unlock(&ring->lock);
	return ret;
}

static ssize_t sipc_write(struct file *file, const char __user *buf,
			  size_t len, loff_t *pos)
{
	struct sipc_pipe *pipe = file->private_data;
	struct sipc_channel *ch = pipe->ch;
	struct sipc_ring *ring = &pipe->tx;
	u32 wr, used, offset, part;
	void *tmp;
	int ret;

	len = min_t(size_t, len, ring->size);
	if (!len)
		return 0;
	tmp = vmemdup_user(buf, len);
	if (IS_ERR(tmp))
		return PTR_ERR(tmp);
	if (mutex_lock_interruptible(&ring->lock)) {
		kvfree(tmp);
		return -ERESTARTSYS;
	}
	ret = -EAGAIN;
	if ((file->f_flags & O_NONBLOCK) &&
	    sipc_ring_used(ring) == ring->size && READ_ONCE(ch->ready))
		goto out;
	ret = wait_event_interruptible(ring->wait,
				       sipc_ring_used(ring) < ring->size ||
				       !READ_ONCE(ch->ready));
	if (ret)
		goto out;
	ret = -EIO;
	if (!READ_ONCE(ch->ready))
		goto out;

	used = sipc_ring_used(ring);
	len = min_t(size_t, len, ring->size - used);
	wr = readl(ring->wr);
	offset = wr % ring->size;
	part = min_t(u32, len, ring->size - offset);
	memcpy_toio(ring->data + offset, tmp, part);
	memcpy_toio(ring->data, tmp + part, len - part);
	wmb();		/* the data first, then the pointer */
	writel(wr + len, ring->wr);
	/* The modem only looks when told so.  It may have caught up already. */
	sipc_send(ch->sipc, ch->desc->id, SMSG_TYPE_EVENT,
		  SMSG_EVENT_SBUF_WRPTR, pipe - ch->pipes);
	ret = len;
out:
	mutex_unlock(&ring->lock);
	kvfree(tmp);
	return ret;
}

static __poll_t sipc_poll(struct file *file, poll_table *wait)
{
	struct sipc_pipe *pipe = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &pipe->rx.wait, wait);
	poll_wait(file, &pipe->tx.wait, wait);
	if (!READ_ONCE(pipe->ch->ready))
		return EPOLLERR | EPOLLHUP;
	if (sipc_ring_used(&pipe->rx))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (sipc_ring_used(&pipe->tx) < pipe->tx.size)
		mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static int sipc_open(struct inode *inode, struct file *file)
{
	struct sipc *sipc = container_of(inode->i_cdev, struct sipc, cdev);
	unsigned int minor = iminor(inode) - MINOR(sipc->devt);
	struct sipc_channel *ch = sipc->channels;

	while (minor >= ch->first_minor + ch->desc->pipes)
		ch++;
	if (!READ_ONCE(ch->ready))
		return -ENODEV;
	file->private_data = &ch->pipes[minor - ch->first_minor];
	return nonseekable_open(inode, file);
}

static const struct file_operations sipc_fops = {
	.owner		= THIS_MODULE,
	.open		= sipc_open,
	.read		= sipc_read,
	.write		= sipc_write,
	.poll		= sipc_poll,
	.llseek		= no_llseek,
};

/* ---- setup ---- */

static int sipc_status_show(struct seq_file *m, void *unused)
{
	struct sipc *sipc = m->private;
	int i, j;

	seq_printf(m, "sent %lu, received %lu, dropped %lu, unserved channels %#x\n",
		   sipc->sent, sipc->received, sipc->dropped, sipc->wanted);
	seq_printf(m, "ring to modem %u/%u, from modem %u/%u\n",
		   readl(sipc->ring + SMSG_TX_RD),
		   readl(sipc->ring + SMSG_TX_WR),
		   readl(sipc->ring + SMSG_RX_RD),
		   readl(sipc->ring + SMSG_RX_WR));
	for (i = 0; i < ARRAY_SIZE(sipc->channels); i++) {
		struct sipc_channel *ch = &sipc->channels[i];

		seq_printf(m, "%s: %s\n", ch->desc->name, ch->ready ? "ready" :
			   ch->opened ? "opened" : "no answer");
		for (j = 0; j < ch->desc->pipes; j++) {
			struct sipc_pipe *p = &ch->pipes[j];
			u32 out = readl(p->tx.wr), in = readl(p->rx.wr);

			if (out || in)
				seq_printf(m, "  %d: out %u/%u, in %u/%u\n", j,
					   readl(p->tx.rd), out,
					   readl(p->rx.rd), in);
		}
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sipc_status);

static int sipc_setup_channel(struct sipc *sipc, struct sipc_channel *ch,
			      const struct sipc_channel_desc *desc)
{
	u32 header = SBUF_HDR(desc->pipes);
	u32 size = header + desc->pipes * (desc->tx_size + desc->rx_size);
	unsigned long va;
	int i;

	ch->sipc = sipc;
	ch->desc = desc;
	ch->pipes = devm_kcalloc(sipc->dev, desc->pipes, sizeof(*ch->pipes),
				 GFP_KERNEL);
	if (!ch->pipes)
		return -ENOMEM;
	va = gen_pool_alloc(sipc->pool, size);
	if (!va)
		return -ENOMEM;
	ch->smem = (void __iomem *)va;
	ch->smem_phys = gen_pool_virt_to_phys(sipc->pool, va);

	memset_io(ch->smem, 0, header);
	writel(desc->pipes, ch->smem);
	for (i = 0; i < desc->pipes; i++) {
		void __iomem *hdr = ch->smem + SBUF_HDR(i);
		u32 data = header + i * (desc->tx_size + desc->rx_size);
		struct sipc_pipe *pipe = &ch->pipes[i];

		pipe->ch = ch;
		pipe->tx.data = ch->smem + data;
		pipe->tx.size = desc->tx_size;
		pipe->tx.rd = hdr + TX_RD;
		pipe->tx.wr = hdr + TX_WR;
		pipe->rx.data = ch->smem + data + desc->tx_size;
		pipe->rx.size = desc->rx_size;
		pipe->rx.rd = hdr + RX_RD;
		pipe->rx.wr = hdr + RX_WR;
		mutex_init(&pipe->tx.lock);
		mutex_init(&pipe->rx.lock);
		init_waitqueue_head(&pipe->tx.wait);
		init_waitqueue_head(&pipe->rx.wait);

		writel(ch->smem_phys + data, hdr + TX_ADDR);
		writel(desc->tx_size, hdr + TX_SIZE);
		writel(ch->smem_phys + data + desc->tx_size, hdr + RX_ADDR);
		writel(desc->rx_size, hdr + RX_SIZE);
	}
	ch->first_minor = sipc->minors;
	sipc->minors += desc->pipes;
	return 0;
}

static int sipc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource *res;
	struct regmap *aon;
	struct sipc *sipc;
	int i, j, irq, ret;

	sipc = devm_kzalloc(dev, sizeof(*sipc), GFP_KERNEL);
	if (!sipc)
		return -ENOMEM;
	sipc->dev = dev;
	spin_lock_init(&sipc->tx_lock);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	sipc->ipi = devm_ioremap_resource(dev, res);
	if (IS_ERR(sipc->ipi))
		return PTR_ERR(sipc->ipi);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res)
		return -EINVAL;
	/* part of the modem's RAM, which is not ours to claim */
	sipc->ring = devm_ioremap(dev, res->start, resource_size(res));
	if (!sipc->ring)
		return -ENOMEM;

	aon = syscon_regmap_lookup_by_phandle(dev->of_node,
					      "sprd,syscon-aon-apb");
	if (IS_ERR(aon))
		return PTR_ERR(aon);
	ret = sprd_glb_set(aon, APB_EB0, IPI_EB);
	if (ret)
		return ret;

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	ret = np ? of_address_to_resource(np, 0, &sipc->smem_res) : -EINVAL;
	of_node_put(np);
	if (ret)
		return ret;
	sipc->smem = devm_ioremap(dev, sipc->smem_res.start,
				  resource_size(&sipc->smem_res));
	if (!sipc->smem)
		return -ENOMEM;
	sipc->pool = devm_gen_pool_create(dev, PAGE_SHIFT, -1, NULL);
	if (IS_ERR(sipc->pool))
		return PTR_ERR(sipc->pool);
	ret = gen_pool_add_virt(sipc->pool, (unsigned long)sipc->smem,
				sipc->smem_res.start,
				resource_size(&sipc->smem_res), -1);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(sipc_channels); i++) {
		ret = sipc_setup_channel(sipc, &sipc->channels[i],
					 &sipc_channels[i]);
		if (ret)
			return ret;
	}
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	sipc->ws = wakeup_source_register(dev, dev_name(dev));
	if (!sipc->ws)
		return -ENOMEM;

	ret = alloc_chrdev_region(&sipc->devt, 0, sipc->minors, "sprd-sipc");
	if (ret)
		goto err_ws;
	cdev_init(&sipc->cdev, &sipc_fops);
	ret = cdev_add(&sipc->cdev, sipc->devt, sipc->minors);
	if (ret)
		goto err_region;
	sipc->class = class_create(THIS_MODULE, "sprd-sipc");
	if (IS_ERR(sipc->class)) {
		ret = PTR_ERR(sipc->class);
		goto err_cdev;
	}

	/* the modem has been talking since long before; this reads all of it */
	ret = devm_request_irq(dev, irq, sipc_irq, IRQF_NO_SUSPEND,
			       dev_name(dev), sipc);
	if (ret)
		goto err_class;
	disable_irq(irq);
	sipc_irq(irq, sipc);
	enable_irq(irq);
	for (i = 0; i < ARRAY_SIZE(sipc->channels); i++)
		sipc_send(sipc, sipc->channels[i].desc->id, SMSG_TYPE_OPEN,
			  SMSG_OPEN_MAGIC, 0);

	for (i = 0; i < ARRAY_SIZE(sipc->channels); i++) {
		struct sipc_channel *ch = &sipc->channels[i];

		for (j = 0; j < ch->desc->pipes; j++)
			device_create(sipc->class, dev,
				      sipc->devt + ch->first_minor + j, NULL,
				      "%s%d", ch->desc->name, j);
	}
	debugfs_create_file("sprd-sipc", 0400, NULL, sipc, &sipc_status_fops);
	platform_set_drvdata(pdev, sipc);
	return 0;

err_class:
	class_destroy(sipc->class);
err_cdev:
	cdev_del(&sipc->cdev);
err_region:
	unregister_chrdev_region(sipc->devt, sipc->minors);
err_ws:
	wakeup_source_unregister(sipc->ws);
	return ret;
}

static const struct of_device_id sipc_of_match[] = {
	{ .compatible = "sprd,scx30g-sipc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sipc_of_match);

static struct platform_driver sipc_driver = {
	.probe	= sipc_probe,
	.driver	= {
		.name			= "sprd-sipc",
		.of_match_table		= sipc_of_match,
		.suppress_bind_attrs	= true,
	},
};

/* The modem keeps using the buffers, so there is no way back. */
static int __init sipc_init(void)
{
	return platform_driver_register(&sipc_driver);
}
module_init(sipc_init);

MODULE_DESCRIPTION("Link to the modem of Spreadtrum SoCs");
MODULE_LICENSE("GPL v2");
