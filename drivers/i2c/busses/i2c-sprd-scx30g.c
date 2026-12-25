// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G I2C master
 *
 * Runs one byte command at a time; command and data share a register.  This
 * is not the FIFO-based controller that i2c-sprd.c drives (SC9860).
 *
 * Based on i2c-sprd.c of the vendor 3.10 kernel.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define I2C_CTL			0x00
#define   CTL_INT		BIT(0)
#define   CTL_IE		BIT(3)
#define   CTL_EN		BIT(4)
#define I2C_CMD			0x04
#define   CMD_INT_ACK		BIT(0)
#define   CMD_TX_NACK		BIT(1)	/* do not acknowledge a read byte */
#define   CMD_WRITE		BIT(2)
#define   CMD_READ		BIT(3)
#define   CMD_STOP		BIT(4)
#define   CMD_START		BIT(5)
#define   CMD_NACK		BIT(6)	/* read back: target did not answer */
#define   CMD_BUSY		BIT(7)
#define   CMD_DATA(x)		((x) << 8)
#define   CMD_DATA_MASK		GENMASK(15, 8)
#define I2C_CLKD0		0x08
#define I2C_CLKD1		0x0c
#define I2C_RST			0x10

#define SPRD_I2C_TIMEOUT_US	5000

struct sprd_i2c {
	struct i2c_adapter adap;
	void __iomem *base;
	struct clk *clk;
	u32 bus_freq;
};

static void sprd_i2c_hw_init(struct sprd_i2c *i2c)
{
	u32 div = clk_get_rate(i2c->clk) / (4 * i2c->bus_freq) - 1;

	writel(1, i2c->base + I2C_RST);
	udelay(10);
	writel(0, i2c->base + I2C_RST);
	udelay(10);

	writel(0, i2c->base + I2C_CTL);
	writel(div & 0xffff, i2c->base + I2C_CLKD0);
	writel(div >> 16, i2c->base + I2C_CLKD1);
	/* the "done" flag only latches with the interrupt enabled; we poll it */
	writel(CTL_EN | CTL_IE, i2c->base + I2C_CTL);
	writel(CMD_INT_ACK, i2c->base + I2C_CMD);
}

/* Run one byte command.  Returns the CMD register, or a negative error. */
static int sprd_i2c_command(struct sprd_i2c *i2c, u32 cmd)
{
	u32 val;
	int ret;

	writel(cmd, i2c->base + I2C_CMD);

	ret = readl_poll_timeout_atomic(i2c->base + I2C_CTL, val, val & CTL_INT,
					1, SPRD_I2C_TIMEOUT_US);
	if (!ret)
		ret = readl_poll_timeout_atomic(i2c->base + I2C_CMD, val,
						!(val & CMD_BUSY), 1,
						SPRD_I2C_TIMEOUT_US);
	if (ret)
		return ret;

	writel((val & CMD_DATA_MASK) | CMD_INT_ACK, i2c->base + I2C_CMD);

	return readl(i2c->base + I2C_CMD);
}

static int sprd_i2c_write_byte(struct sprd_i2c *i2c, u8 byte, u32 flags)
{
	int ret = sprd_i2c_command(i2c, CMD_DATA(byte) | CMD_WRITE | flags);

	if (ret < 0)
		return ret;
	return ret & CMD_NACK ? -ENXIO : 0;
}

static int sprd_i2c_msg(struct sprd_i2c *i2c, struct i2c_msg *msg, bool last)
{
	int i, ret;

	ret = sprd_i2c_write_byte(i2c, i2c_8bit_addr_from_msg(msg),
				  CMD_START | (last && !msg->len ? CMD_STOP : 0));
	if (ret)
		return ret;

	for (i = 0; i < msg->len; i++) {
		bool end = i == msg->len - 1;

		if (msg->flags & I2C_M_RD) {
			ret = sprd_i2c_command(i2c, CMD_READ |
				(end ? CMD_TX_NACK : 0) |
				(end && last ? CMD_STOP : 0));
			if (ret < 0)
				return ret;
			msg->buf[i] = (ret & CMD_DATA_MASK) >> 8;
		} else {
			ret = sprd_i2c_write_byte(i2c, msg->buf[i],
						  end && last ? CMD_STOP : 0);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int sprd_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
			 int num)
{
	struct sprd_i2c *i2c = i2c_get_adapdata(adap);
	int i, ret;

	ret = clk_enable(i2c->clk);
	if (ret)
		return ret;

	for (i = 0; i < num && !ret; i++)
		ret = sprd_i2c_msg(i2c, &msgs[i], i == num - 1);

	if (ret) {
		/* release the bus, then start from a clean controller */
		writel(CMD_STOP, i2c->base + I2C_CMD);
		udelay(20);
		sprd_i2c_hw_init(i2c);
	}

	clk_disable(i2c->clk);
	return ret ?: num;
}

static u32 sprd_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm sprd_i2c_algo = {
	.master_xfer	= sprd_i2c_xfer,
	.functionality	= sprd_i2c_func,
};

static int sprd_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sprd_i2c *i2c;
	struct resource *res;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	i2c->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	i2c->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(i2c->clk))
		return PTR_ERR(i2c->clk);

	i2c->bus_freq = 100000;
	of_property_read_u32(dev->of_node, "clock-frequency", &i2c->bus_freq);
	if (!i2c->bus_freq || i2c->bus_freq > 400000)
		return -EINVAL;

	ret = clk_prepare_enable(i2c->clk);
	if (ret)
		return ret;
	sprd_i2c_hw_init(i2c);
	clk_disable(i2c->clk);

	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &sprd_i2c_algo;
	i2c->adap.retries = 3;
	i2c->adap.dev.parent = dev;
	i2c->adap.dev.of_node = dev->of_node;
	strscpy(i2c->adap.name, dev_name(dev), sizeof(i2c->adap.name));
	i2c_set_adapdata(&i2c->adap, i2c);
	platform_set_drvdata(pdev, i2c);

	ret = i2c_add_adapter(&i2c->adap);
	if (ret)
		clk_unprepare(i2c->clk);
	return ret;
}

static int sprd_i2c_remove(struct platform_device *pdev)
{
	struct sprd_i2c *i2c = platform_get_drvdata(pdev);

	i2c_del_adapter(&i2c->adap);
	clk_unprepare(i2c->clk);
	return 0;
}

static const struct of_device_id sprd_i2c_of_match[] = {
	{ .compatible = "sprd,scx30g-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_i2c_of_match);

static struct platform_driver sprd_i2c_driver = {
	.probe	= sprd_i2c_probe,
	.remove	= sprd_i2c_remove,
	.driver	= {
		.name		= "i2c-sprd-scx30g",
		.of_match_table	= sprd_i2c_of_match,
	},
};
module_platform_driver(sprd_i2c_driver);

MODULE_DESCRIPTION("Spreadtrum SCX30G I2C master");
MODULE_LICENSE("GPL v2");
