// SPDX-License-Identifier: GPL-2.0
/*
 * MIPI DSI link and panel power of the Spreadtrum SCX30G display
 *
 * The boot loader sets up the link (Synopsys DWC MIPI DSI host 1.21a with a
 * second generation D-PHY) and the panel.  This remembers how, switches both
 * off, and brings them back the same way.  Only the PHY's PLL cannot be read
 * back; it is programmed from the lane rate.
 *
 * Panels differ by batch behind the same board, so the device tree lists the
 * known ones and the boot loader's "lcd_id=" selects.  An unknown panel is
 * never switched off.
 *
 * From sprdfb_dsi.c, sprdfb_panel.c, sprdfb_gen_panel.c and dsi_1_21a/ of the
 * vendor 3.10 kernel.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>

#include <soc/sprd/glb.h>

#include <soc/sprd/scx30g-dsi.h>

#define DSI_VERSION		0x00
#define   DSI_VERSION_1_21	0x3132312a
#define DSI_PWR_UP		0x04
#define DSI_MODE_CFG		0x34
#define   DSI_MODE_COMMAND	BIT(0)
#define DSI_CMD_MODE_CFG	0x68
#define   DSI_CMD_ALL_LP	0x01ffff00
#define DSI_GEN_HDR		0x6c
#define DSI_GEN_PLD_DATA	0x70
#define DSI_CMD_PKT_STATUS	0x74
#define   DSI_CMD_EMPTY		BIT(0)
#define   DSI_CMD_FULL		BIT(1)
#define   DSI_PLD_EMPTY		BIT(2)
#define   DSI_PLD_FULL		BIT(3)
#define DSI_LPCLK_CTRL		0x94
#define   DSI_CLK_HS		BIT(0)
#define DSI_PHY_TMR_CFG		0x9c
#define DSI_PHY_RSTZ		0xa0
#define   PHY_SHUTDOWNZ		BIT(0)
#define   PHY_RSTZ		BIT(1)
#define   PHY_ENABLECLK		BIT(2)
#define DSI_PHY_IF_CFG		0xa4
#define DSI_PHY_STATUS		0xb0
#define   PHY_LOCK		BIT(0)
#define   PHY_CLK_STOP		BIT(2)
#define DSI_PHY_TST_CTRL0	0xb4
#define   PHY_TESTCLR		BIT(0)
#define   PHY_TESTCLK		BIT(1)
#define DSI_PHY_TST_CTRL1	0xb8
#define   PHY_TESTEN		BIT(16)
#define DSI_INT_ST0		0xbc
#define DSI_INT_ST1		0xc0
#define DSI_INT_MSK0		0xc4
#define DSI_INT_MSK1		0xc8

/* AP_AHB */
#define AHB_EB			0x0000
#define AHB_RST			0x0004
#define   AHB_DSI		BIT(0)
#define MISC_CKG_EN		0x3008
#define   DPHY_CKG_EN		(BIT(0) | BIT(1))
/* AON_APB */
#define PWR_CTRL		0x0024
#define   DSI_PHY_PD		BIT(12)

#define PHY_REF_KHZ		26000

/* what the boot loader chose: every register up to the PHY's timing */
#define SAVED_REGS		(DSI_PHY_TMR_CFG / 4 + 1)

struct sprd_dsi {
	struct device *dev;
	void __iomem *base;
	struct regmap *ahb, *aon;
	struct gpio_desc *reset;
	const u8 *init, *on, *off;
	int init_len, on_len, off_len;
	u32 rate_khz;
	u32 saved[SAVED_REGS];
	u32 phy_if;
};

static u32 sprd_dsi_boot_panel;

static int __init sprd_dsi_panel_setup(char *str)
{
	if (!strncmp(str, "ID", 2))
		return !kstrtou32(str + 2, 16, &sprd_dsi_boot_panel);
	return 0;
}
__setup("lcd_id=", sprd_dsi_panel_setup);

static void dsi_write(struct sprd_dsi *dsi, u32 val, u32 reg)
{
	writel(val, dsi->base + reg);
}

static u32 dsi_read(struct sprd_dsi *dsi, u32 reg)
{
	return readl(dsi->base + reg);
}

/* ---- D-PHY ---- */

static void sprd_dphy_write(struct sprd_dsi *dsi, u8 reg, const u8 *data,
			    int len)
{
	dsi_write(dsi, PHY_TESTCLK, DSI_PHY_TST_CTRL0);
	dsi_write(dsi, reg, DSI_PHY_TST_CTRL1);
	dsi_write(dsi, reg | PHY_TESTEN, DSI_PHY_TST_CTRL1);
	dsi_write(dsi, 0, DSI_PHY_TST_CTRL0);
	dsi_write(dsi, reg, DSI_PHY_TST_CTRL1);
	while (len--) {
		dsi_write(dsi, data[len], DSI_PHY_TST_CTRL1);
		dsi_write(dsi, PHY_TESTCLK, DSI_PHY_TST_CTRL0);
		dsi_write(dsi, 0, DSI_PHY_TST_CTRL0);
	}
}

static void sprd_dphy_set(struct sprd_dsi *dsi, u8 reg, u8 val)
{
	sprd_dphy_write(dsi, reg, &val, 1);
}

/* the ranges a two lane panel of this size can need */
static const struct {
	u16 mbps;
	u8 hs_freq, vco, cp, lpf;
} sprd_dphy_ranges[] = {
	{ 330, 0x05, 2, 0x09, 0x04 }, { 360, 0x15, 2, 0x09, 0x04 },
	{ 400, 0x25, 2, 0x09, 0x04 }, { 450, 0x06, 2, 0x06, 0x04 },
	{ 500, 0x16, 2, 0x06, 0x04 }, { 550, 0x07, 3, 0x06, 0x04 },
	{ 600, 0x17, 3, 0x06, 0x04 },
};

/* finds n and an even m so that 26 MHz / n * m is the lane rate */
static int sprd_dphy_divider(u32 khz, u32 *n, u32 *m)
{
	for (*n = 1; *n <= PHY_REF_KHZ / 1000; (*n)++) {
		*m = khz * *n / PHY_REF_KHZ;
		if (!(*m & 1) && *m <= 1024 && PHY_REF_KHZ * *m == khz * *n)
			return 0;
	}
	return -EINVAL;
}

static int sprd_dphy_start(struct sprd_dsi *dsi)
{
	u32 n, m, val;
	u8 loop[2];
	int i;

	for (i = 0; i < ARRAY_SIZE(sprd_dphy_ranges); i++)
		if (dsi->rate_khz / 1000 <= sprd_dphy_ranges[i].mbps)
			break;
	if (i == ARRAY_SIZE(sprd_dphy_ranges) ||
	    sprd_dphy_divider(dsi->rate_khz, &n, &m))
		return -EINVAL;

	dsi_write(dsi, 0, DSI_PHY_RSTZ);
	dsi_write(dsi, PHY_TESTCLR, DSI_PHY_TST_CTRL0);
	udelay(1);
	dsi_write(dsi, 0, DSI_PHY_TST_CTRL0);
	udelay(1);

	sprd_dphy_set(dsi, 0x60, 0x83);		/* clock lane LPX */
	sprd_dphy_set(dsi, 0x70, 0x83);		/* data lane LPX */
	sprd_dphy_set(dsi, 0x16, 0x70);
	sprd_dphy_set(dsi, 0x44, sprd_dphy_ranges[i].hs_freq << 1);
	sprd_dphy_set(dsi, 0x10, BIT(7) | sprd_dphy_ranges[i].vco << 3);
	sprd_dphy_set(dsi, 0x19, BIT(5) | BIT(4));	/* use our n and m */
	sprd_dphy_set(dsi, 0x11, sprd_dphy_ranges[i].cp);
	sprd_dphy_set(dsi, 0x12, BIT(7) | BIT(6) | sprd_dphy_ranges[i].lpf);
	sprd_dphy_set(dsi, 0x17, n - 1);
	sprd_dphy_set(dsi, 0x07, 0x04);
	sprd_dphy_set(dsi, 0x22, 0x8b);
	loop[0] = (m - 1) & 0x1f;
	loop[1] = BIT(7) | ((m - 1) >> 5 & 0x1f);
	sprd_dphy_write(dsi, 0x18, loop, 2);

	dsi_write(dsi, dsi->phy_if, DSI_PHY_IF_CFG);
	dsi_write(dsi, PHY_ENABLECLK, DSI_PHY_RSTZ);
	udelay(1);
	dsi_write(dsi, PHY_ENABLECLK | PHY_SHUTDOWNZ, DSI_PHY_RSTZ);
	udelay(1);
	dsi_write(dsi, PHY_ENABLECLK | PHY_SHUTDOWNZ | PHY_RSTZ, DSI_PHY_RSTZ);

	return readl_poll_timeout(dsi->base + DSI_PHY_STATUS, val,
				  (val & (PHY_LOCK | PHY_CLK_STOP)) ==
				  (PHY_LOCK | PHY_CLK_STOP), 100, 50000);
}

/* ---- commands, all in low power mode ---- */

static int sprd_dsi_send(struct sprd_dsi *dsi, u8 type, const u8 *data,
			 int len)
{
	u32 val, word;
	int i, j, ret;

	if (type == 0x39) {		/* long write */
		for (i = 0; i < len; i += 4) {
			word = 0;
			for (j = 0; j < 4 && i + j < len; j++)
				word |= data[i + j] << (8 * j);
			ret = readl_poll_timeout(dsi->base + DSI_CMD_PKT_STATUS,
						 val, !(val & DSI_PLD_FULL),
						 10, 20000);
			if (ret)
				return ret;
			dsi_write(dsi, word, DSI_GEN_PLD_DATA);
		}
		word = len << 8;
	} else {
		word = data[0] << 8 | (len > 1 ? data[1] << 16 : 0);
	}
	ret = readl_poll_timeout(dsi->base + DSI_CMD_PKT_STATUS, val,
				 !(val & DSI_CMD_FULL), 10, 20000);
	if (ret)
		return ret;
	dsi_write(dsi, word | type, DSI_GEN_HDR);

	/* sent completely */
	return readl_poll_timeout(dsi->base + DSI_CMD_PKT_STATUS, val,
				  (val & (DSI_CMD_EMPTY | DSI_PLD_EMPTY)) ==
				  (DSI_CMD_EMPTY | DSI_PLD_EMPTY), 10, 20000);
}

/* entries of: packet type, milliseconds to wait afterwards, length, data */
static int sprd_dsi_sequence(struct sprd_dsi *dsi, const u8 *p, int len)
{
	int ret;

	while (len > 0) {
		ret = sprd_dsi_send(dsi, p[0], p + 3, p[2]);
		if (ret)
			return ret;
		if (p[1])
			msleep(p[1]);
		len -= 3 + p[2];
		p += 3 + p[2];
	}
	return 0;
}

static bool sprd_dsi_sequence_ok(const u8 *p, int len)
{
	while (len >= 4 && p[2] && len >= 3 + p[2]) {
		if (p[0] != 0x39 && p[0] != (p[2] == 1 ? 0x05 : 0x15))
			return false;
		len -= 3 + p[2];
		p += 3 + p[2];
	}
	return !len;
}

/* ---- on and off ---- */

static void sprd_dsi_command_mode(struct sprd_dsi *dsi)
{
	dsi_write(dsi, DSI_MODE_COMMAND, DSI_MODE_CFG);
	dsi_write(dsi, DSI_CMD_ALL_LP, DSI_CMD_MODE_CFG);
	dsi_write(dsi, dsi->saved[DSI_LPCLK_CTRL / 4] & ~DSI_CLK_HS,
		  DSI_LPCLK_CTRL);
}

int sprd_dsi_panel_off(struct sprd_dsi *dsi)
{
	sprd_dsi_command_mode(dsi);
	usleep_range(17000, 20000);		/* the frame on its way */
	return sprd_dsi_sequence(dsi, dsi->off, dsi->off_len);
}

void sprd_dsi_link_off(struct sprd_dsi *dsi)
{
	dsi_write(dsi, 0, DSI_PWR_UP);
	dsi_write(dsi, 0, DSI_PHY_RSTZ);
	regmap_update_bits(dsi->ahb, MISC_CKG_EN, DPHY_CKG_EN, 0);
	sprd_glb_clr(dsi->ahb, AHB_EB, AHB_DSI);
	sprd_glb_set(dsi->aon, PWR_CTRL, DSI_PHY_PD);
}

static int sprd_dsi_try_on(struct sprd_dsi *dsi)
{
	int i, ret;

	sprd_glb_clr(dsi->aon, PWR_CTRL, DSI_PHY_PD);
	regmap_update_bits(dsi->ahb, MISC_CKG_EN, DPHY_CKG_EN, DPHY_CKG_EN);
	sprd_glb_set(dsi->ahb, AHB_EB, AHB_DSI);
	sprd_glb_set(dsi->ahb, AHB_RST, AHB_DSI);
	udelay(10);
	sprd_glb_clr(dsi->ahb, AHB_RST, AHB_DSI);
	udelay(10);

	dsi_write(dsi, ~0, DSI_INT_MSK0);
	dsi_write(dsi, ~0, DSI_INT_MSK1);
	dsi_write(dsi, 0, DSI_PWR_UP);
	for (i = DSI_PWR_UP / 4 + 1; i < SAVED_REGS; i++) {
		if (i >= DSI_GEN_HDR / 4 && i <= DSI_CMD_PKT_STATUS / 4)
			continue;		/* writing these sends */
		dsi_write(dsi, dsi->saved[i], i * 4);
	}
	sprd_dsi_command_mode(dsi);
	dsi_write(dsi, 1, DSI_PWR_UP);

	ret = sprd_dphy_start(dsi);
	if (ret) {
		dev_err(dsi->dev, "link does not start, status %#x\n",
			dsi_read(dsi, DSI_PHY_STATUS));
		return ret;
	}

	gpiod_direction_output(dsi->reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(dsi->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(dsi->reset, 0);
	msleep(120);

	ret = sprd_dsi_sequence(dsi, dsi->init, dsi->init_len);
	if (!ret)
		ret = sprd_dsi_sequence(dsi, dsi->on, dsi->on_len);
	if (ret) {
		dev_err(dsi->dev, "panel commands stuck, status %#x\n",
			dsi_read(dsi, DSI_CMD_PKT_STATUS));
		return ret;
	}

	/* back to video, as the boot loader had it */
	dsi_write(dsi, dsi->saved[DSI_LPCLK_CTRL / 4] | DSI_CLK_HS,
		  DSI_LPCLK_CTRL);
	dsi_write(dsi, dsi->saved[DSI_CMD_MODE_CFG / 4], DSI_CMD_MODE_CFG);
	dsi_write(dsi, 0, DSI_MODE_CFG);
	dsi_write(dsi, 0, DSI_PWR_UP);
	udelay(100);
	dsi_write(dsi, 1, DSI_PWR_UP);
	usleep_range(3000, 3500);
	dsi_read(dsi, DSI_INT_ST0);
	dsi_read(dsi, DSI_INT_ST1);
	return 0;
}

int sprd_dsi_panel_on(struct sprd_dsi *dsi)
{
	int ret = sprd_dsi_try_on(dsi);

	if (ret) {
		sprd_dsi_link_off(dsi);
		msleep(20);
		ret = sprd_dsi_try_on(dsi);
	}
	return ret;
}

/* ---- start ---- */

static int sprd_dsi_get_sequence(struct device_node *np, const char *name,
				 const u8 **data, int *len)
{
	*data = of_get_property(np, name, len);
	return *data && sprd_dsi_sequence_ok(*data, *len) ? 0 : -EINVAL;
}

struct sprd_dsi *sprd_dsi_init(struct device *dev)
{
	struct device_node *np;
	struct sprd_dsi *dsi;
	struct resource res;
	u32 id, n, m;
	int i;

	for_each_available_child_of_node(dev->of_node, np)
		if (!of_property_read_u32(np, "reg", &id) &&
		    id == sprd_dsi_boot_panel)
			break;
	if (!np) {
		dev_info(dev, "panel %06x is not known, so it stays on\n",
			 sprd_dsi_boot_panel);
		return ERR_PTR(-ENODEV);
	}

	/* np is kept: the sequences live in it */
	dsi = devm_kzalloc(dev, sizeof(*dsi), GFP_KERNEL);
	if (!dsi)
		return ERR_PTR(-ENOMEM);
	dsi->dev = dev;

	if (of_property_read_u32(np, "sprd,lane-rate-khz", &dsi->rate_khz) ||
	    sprd_dphy_divider(dsi->rate_khz, &n, &m) ||
	    sprd_dsi_get_sequence(np, "init-sequence", &dsi->init,
				  &dsi->init_len) ||
	    sprd_dsi_get_sequence(np, "on-sequence", &dsi->on, &dsi->on_len) ||
	    sprd_dsi_get_sequence(np, "off-sequence", &dsi->off,
				  &dsi->off_len)) {
		dev_err(dev, "%pOF: not usable\n", np);
		return ERR_PTR(-EINVAL);
	}

	dsi->ahb = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-ap-ahb");
	dsi->aon = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "sprd,syscon-aon-apb");
	if (IS_ERR(dsi->ahb) || IS_ERR(dsi->aon) ||
	    of_address_to_resource(dev->of_node, 1, &res))
		return ERR_PTR(-EINVAL);
	dsi->base = devm_ioremap(dev, res.start, resource_size(&res));
	if (!dsi->base)
		return ERR_PTR(-ENOMEM);
	/* not touched yet: the slightest pulse would blank the running panel */
	dsi->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(dsi->reset))
		return ERR_CAST(dsi->reset);

	if (dsi_read(dsi, DSI_VERSION) != DSI_VERSION_1_21 ||
	    !(dsi_read(dsi, DSI_PWR_UP) & 1) ||
	    (dsi_read(dsi, DSI_MODE_CFG) & DSI_MODE_COMMAND)) {
		dev_err(dev, "link not as expected (%#x %#x %#x): panel stays on\n",
			dsi_read(dsi, DSI_VERSION), dsi_read(dsi, DSI_PWR_UP),
			dsi_read(dsi, DSI_MODE_CFG));
		return ERR_PTR(-ENODEV);
	}
	for (i = 0; i < SAVED_REGS; i++)
		dsi->saved[i] = dsi_read(dsi, i * 4);
	dsi->phy_if = dsi_read(dsi, DSI_PHY_IF_CFG);
	dev_info(dev, "panel %06x, %u lanes at %u kbit/s\n", id,
		 (dsi->phy_if & 3) + 1, dsi->rate_khz);
	return dsi;
}
