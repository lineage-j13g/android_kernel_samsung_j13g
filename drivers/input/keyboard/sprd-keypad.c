// SPDX-License-Identifier: GPL-2.0
/*
 * Spreadtrum SCX30G matrix keypad
 *
 * The controller scans the matrix itself and reports up to four keys at a
 * time, each with its own press and release interrupt.
 *
 * Based on sc_keypad.c of the vendor 3.10 kernel.  The power, volume-down
 * and flip-cover inputs that driver also handled are separate gpio-keys.
 */
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/input/matrix_keypad.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <soc/sprd/glb.h>

#define KPD_CTRL		0x00
#define   KPD_CTRL_EN		BIT(0)
#define   KPD_CTRL_SLEEP_EN	BIT(1)
#define   KPD_CTRL_COLS(mask)	((mask) << 8)
#define   KPD_CTRL_ROWS(mask)	((mask) << 16)
#define KPD_INT_EN		0x04
#define KPD_INT_MASK_STS	0x0c
#define   KPD_INT_PRESS(n)	BIT(n)
#define   KPD_INT_RELEASE(n)	BIT((n) + 4)
#define   KPD_INT_KEYS		0x0ff
#define KPD_INT_CLR		0x10
#define   KPD_INT_ALL		0xfff
#define KPD_POLARITY		0x18
#define KPD_DEBOUNCE_CNT	0x1c
#define KPD_SLEEP_CNT		0x24
#define KPD_CLK_DIV_CNT		0x28
#define KPD_KEY_STATUS		0x2c
#define   KPD_KEY_COL(sts, n)	(((sts) >> ((n) * 8)) & 0x7)
#define   KPD_KEY_ROW(sts, n)	(((sts) >> ((n) * 8 + 4)) & 0x7)

#define KPD_MAX_LINES		8
#define KPD_MAX_KEYS		4

/* AON_APB soft reset */
#define AON_APB_RST0		0x0008
#define   KPD_SOFT_RST		BIT(8)

struct sprd_keypad {
	struct input_dev *input;
	void __iomem *base;
	struct regmap *aon_apb;
	struct clk *clk;
	struct clk *rtc_clk;
	unsigned int row_shift;
	u32 ctrl;
	u32 debounce;
};

static irqreturn_t sprd_keypad_irq(int irq, void *data)
{
	struct sprd_keypad *kpd = data;
	const unsigned short *keymap = kpd->input->keycode;
	u32 sts, keys;
	int n;

	sts = readl_relaxed(kpd->base + KPD_INT_MASK_STS);
	keys = readl_relaxed(kpd->base + KPD_KEY_STATUS);
	if (!sts)
		return IRQ_NONE;
	writel_relaxed(sts, kpd->base + KPD_INT_CLR);

	for (n = 0; n < KPD_MAX_KEYS; n++) {
		unsigned int code = MATRIX_SCAN_CODE(KPD_KEY_ROW(keys, n),
						     KPD_KEY_COL(keys, n),
						     kpd->row_shift);

		if (!(sts & (KPD_INT_PRESS(n) | KPD_INT_RELEASE(n))) ||
		    code >= kpd->input->keycodemax)
			continue;

		/* a quick tap can latch both; report it as down, then up */
		if (sts & KPD_INT_PRESS(n)) {
			input_event(kpd->input, EV_MSC, MSC_SCAN, code);
			input_report_key(kpd->input, keymap[code], 1);
			input_sync(kpd->input);
		}
		if (sts & KPD_INT_RELEASE(n)) {
			input_event(kpd->input, EV_MSC, MSC_SCAN, code);
			input_report_key(kpd->input, keymap[code], 0);
			input_sync(kpd->input);
		}
	}

	return IRQ_HANDLED;
}

static void sprd_keypad_hw_init(struct sprd_keypad *kpd)
{
	sprd_glb_set(kpd->aon_apb, AON_APB_RST0, KPD_SOFT_RST);
	usleep_range(2000, 3000);
	sprd_glb_clr(kpd->aon_apb, AON_APB_RST0, KPD_SOFT_RST);

	writel_relaxed(KPD_INT_ALL, kpd->base + KPD_INT_CLR);
	writel_relaxed(0xffff, kpd->base + KPD_POLARITY);
	writel_relaxed(1, kpd->base + KPD_CLK_DIV_CNT);
	writel_relaxed(kpd->debounce, kpd->base + KPD_DEBOUNCE_CNT);
	/* scan at a lower rate after one second without a key */
	writel_relaxed(32768 - 1, kpd->base + KPD_SLEEP_CNT);
	writel_relaxed(KPD_INT_KEYS, kpd->base + KPD_INT_EN);
	writel_relaxed(kpd->ctrl, kpd->base + KPD_CTRL);
}

static void sprd_keypad_hw_stop(void *data)
{
	struct sprd_keypad *kpd = data;

	writel_relaxed(0, kpd->base + KPD_INT_EN);
	writel_relaxed(0, kpd->base + KPD_CTRL);
	clk_disable_unprepare(kpd->rtc_clk);
	clk_disable_unprepare(kpd->clk);
}

static int sprd_keypad_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned int rows, cols;
	struct sprd_keypad *kpd;
	struct input_dev *input;
	struct resource *res;
	int irq, ret;

	ret = matrix_keypad_parse_of_params(dev, &rows, &cols);
	if (ret)
		return ret;
	if (rows > KPD_MAX_LINES || cols > KPD_MAX_LINES)
		return -EINVAL;

	kpd = devm_kzalloc(dev, sizeof(*kpd), GFP_KERNEL);
	if (!kpd)
		return -ENOMEM;

	kpd->row_shift = get_count_order(cols);
	kpd->ctrl = KPD_CTRL_EN | KPD_CTRL_SLEEP_EN |
		    KPD_CTRL_ROWS(GENMASK(rows - 1, 0)) |
		    KPD_CTRL_COLS(GENMASK(cols - 1, 0));
	kpd->debounce = 5;
	of_property_read_u32(dev->of_node, "debounce-interval", &kpd->debounce);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	kpd->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(kpd->base))
		return PTR_ERR(kpd->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	kpd->aon_apb = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "sprd,syscon-aon-apb");
	if (IS_ERR(kpd->aon_apb))
		return PTR_ERR(kpd->aon_apb);

	kpd->clk = devm_clk_get(dev, "enable");
	if (IS_ERR(kpd->clk))
		return PTR_ERR(kpd->clk);
	kpd->rtc_clk = devm_clk_get(dev, "rtc");
	if (IS_ERR(kpd->rtc_clk))
		return PTR_ERR(kpd->rtc_clk);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	kpd->input = input;

	/* Android key layout files refer to the vendor driver's name */
	input->name = "sci-keypad";
	input->phys = "sci-key/input0";
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x0001;
	input->id.product = 0x0001;
	input->id.version = 0x0100;

	ret = matrix_keypad_build_keymap(NULL, NULL, rows, cols, NULL, input);
	if (ret) {
		dev_err(dev, "no usable keymap: %d\n", ret);
		return ret;
	}
	input_set_capability(input, EV_MSC, MSC_SCAN);

	ret = clk_prepare_enable(kpd->clk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(kpd->rtc_clk);
	if (ret) {
		clk_disable_unprepare(kpd->clk);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, sprd_keypad_hw_stop, kpd);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, irq, sprd_keypad_irq, IRQF_NO_SUSPEND,
			       dev_name(dev), kpd);
	if (ret)
		return ret;

	ret = input_register_device(input);
	if (ret)
		return ret;

	sprd_keypad_hw_init(kpd);
	device_init_wakeup(dev, true);
	return 0;
}

static const struct of_device_id sprd_keypad_of_match[] = {
	{ .compatible = "sprd,scx30g-keypad" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_keypad_of_match);

static struct platform_driver sprd_keypad_driver = {
	.probe	= sprd_keypad_probe,
	.driver	= {
		.name		= "sprd-keypad",
		.of_match_table	= sprd_keypad_of_match,
	},
};
module_platform_driver(sprd_keypad_driver);

MODULE_DESCRIPTION("Spreadtrum SCX30G matrix keypad");
MODULE_LICENSE("GPL v2");
