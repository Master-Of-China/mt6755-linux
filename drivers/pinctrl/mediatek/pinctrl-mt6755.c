// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MT6755 pinctrl/GPIO/EINT driver (Meizu M5 Note).
 *
 * Only what the touch panel needs: mode, direction, input and output
 * registers of the GPIO block at 0x10005000, plus the EINT block at
 * 0x1000b000. Pull configuration is supported for MSDC1 (IOCFG_0 combo
 * fields) and GPIO11 (hall sensor, PULLEN/PULLSEL bits in IOCFG_0).
 *
 * Register layout read from the stock 3.18 kernel (mt_set_gpio_*_base,
 * mt_eint_*):
 *   dir 0x000, dout 0x100, din 0x200, stride 0x10, 32 pins per register
 *   mode 0x300 + 0x10 * (pin / 10): two groups of five 3-bit fields,
 *        at bits 0-14 and 16-30
 *   EINT: stat 0x000, ack 0x040, mask 0x080/0x0c0/0x100, sens 0x140/0x180/0x1c0,
 *        pol 0x340/0x380 (set/clear), 32 EINTs per register, 160 EINTs
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "pinctrl-mtk-mt6755.h"
#include "pinctrl-paris.h"

static const struct mtk_pin_field_calc mt6755_pin_mode_range[] = {
	PIN_FIELD(0, 4, 0x300, 0x10, 0, 3),
	PIN_FIELD(5, 9, 0x300, 0x10, 16, 3),
	PIN_FIELD(10, 14, 0x310, 0x10, 0, 3),
	PIN_FIELD(15, 19, 0x310, 0x10, 16, 3),
	PIN_FIELD(20, 24, 0x320, 0x10, 0, 3),
	PIN_FIELD(25, 29, 0x320, 0x10, 16, 3),
	PIN_FIELD(30, 34, 0x330, 0x10, 0, 3),
	PIN_FIELD(35, 39, 0x330, 0x10, 16, 3),
	PIN_FIELD(40, 44, 0x340, 0x10, 0, 3),
	PIN_FIELD(45, 49, 0x340, 0x10, 16, 3),
	PIN_FIELD(50, 54, 0x350, 0x10, 0, 3),
	PIN_FIELD(55, 59, 0x350, 0x10, 16, 3),
	PIN_FIELD(60, 64, 0x360, 0x10, 0, 3),
	PIN_FIELD(65, 69, 0x360, 0x10, 16, 3),
	PIN_FIELD(70, 74, 0x370, 0x10, 0, 3),
	PIN_FIELD(75, 79, 0x370, 0x10, 16, 3),
	PIN_FIELD(80, 84, 0x380, 0x10, 0, 3),
	PIN_FIELD(85, 89, 0x380, 0x10, 16, 3),
	PIN_FIELD(90, 94, 0x390, 0x10, 0, 3),
	PIN_FIELD(95, 99, 0x390, 0x10, 16, 3),
	PIN_FIELD(100, 104, 0x3a0, 0x10, 0, 3),
	PIN_FIELD(105, 109, 0x3a0, 0x10, 16, 3),
	PIN_FIELD(110, 114, 0x3b0, 0x10, 0, 3),
	PIN_FIELD(115, 119, 0x3b0, 0x10, 16, 3),
	PIN_FIELD(120, 124, 0x3c0, 0x10, 0, 3),
	PIN_FIELD(125, 129, 0x3c0, 0x10, 16, 3),
	PIN_FIELD(130, 134, 0x3d0, 0x10, 0, 3),
	PIN_FIELD(135, 139, 0x3d0, 0x10, 16, 3),
	PIN_FIELD(140, 144, 0x3e0, 0x10, 0, 3),
	PIN_FIELD(145, 149, 0x3e0, 0x10, 16, 3),
	PIN_FIELD(150, 154, 0x3f0, 0x10, 0, 3),
	PIN_FIELD(155, 159, 0x3f0, 0x10, 16, 3),
	PIN_FIELD(160, 164, 0x400, 0x10, 0, 3),
	PIN_FIELD(165, 169, 0x400, 0x10, 16, 3),
	PIN_FIELD(170, 174, 0x410, 0x10, 0, 3),
	PIN_FIELD(175, 179, 0x410, 0x10, 16, 3),
	PIN_FIELD(180, 184, 0x420, 0x10, 0, 3),
	PIN_FIELD(185, 189, 0x420, 0x10, 16, 3),
};

static const struct mtk_pin_field_calc mt6755_pin_dir_range[] = {
	PIN_FIELD(0, 189, 0x0, 0x10, 0, 1),
};

static const struct mtk_pin_field_calc mt6755_pin_di_range[] = {
	PIN_FIELD(0, 189, 0x200, 0x10, 0, 1),
};

static const struct mtk_pin_field_calc mt6755_pin_do_range[] = {
	PIN_FIELD(0, 189, 0x100, 0x10, 0, 1),
};

static const struct mtk_pin_reg_calc mt6755_reg_cals[PINCTRL_PIN_REG_MAX] = {
	[PINCTRL_PIN_REG_MODE] = MTK_RANGE(mt6755_pin_mode_range),
	[PINCTRL_PIN_REG_DIR] = MTK_RANGE(mt6755_pin_dir_range),
	[PINCTRL_PIN_REG_DI] = MTK_RANGE(mt6755_pin_di_range),
	[PINCTRL_PIN_REG_DO] = MTK_RANGE(mt6755_pin_do_range),
};

static const char * const mt6755_pinctrl_register_base_names[] = {
	"gpio",
	"iocfg",
};

/*
 * MSDC1 pads live in IOCFG_0 at 0x10002000.  The pull fields are 3 bits
 * wide, one field every 4 bits, but they are ordered by *signal*, not by
 * GPIO number:
 *
 *   bits  0..2  CMD   (GPIO32)
 *   bits  4..6  CLK   (GPIO30)
 *   bits  8..10 DAT0  (GPIO33)
 *   bits 12..14 DAT1  (GPIO35)
 *   bits 16..18 DAT2  (GPIO34)
 *   bits 20..22 DAT3  (GPIO31)
 *
 * The stock driver uses 0x2 for 50k pull-up, 0x6 for 50k pull-down and
 * 0x4 for "no pull" (msdc_pin_config_by_id()).
 */
#define MT6755_IOCFG_MSDC1_PUPD	0x0c0
#define MT6755_IOCFG_MSDC1_PIN_FIRST	30
#define MT6755_IOCFG_MSDC1_PIN_LAST	35

static const u8 mt6755_msdc1_pupd_shift[] = {
	[30] = 4,	/* CLK */
	[31] = 20,	/* DAT3 */
	[32] = 0,	/* CMD */
	[33] = 8,	/* DAT0 */
	[34] = 16,	/* DAT2 */
	[35] = 12,	/* DAT1 */
};

/*
 * GPIO11 (EINT11, hall sensor) uses the generic IOCFG_0 PULLEN/PULLSEL
 * registers: PULLEN at +0x060 bit 5, PULLSEL at +0x080 bit 5.
 * PULLEN enables the selected resistor, PULLSEL=1 selects pull-up and
 * PULLSEL=0 selects pull-down (mt_set_gpio_pull_*_base in stock).
 */
#define MT6755_IOCFG_GPIO11_PIN		11
#define MT6755_IOCFG_GPIO11_PULLEN	0x060
#define MT6755_IOCFG_GPIO11_PULLSEL	0x080
#define MT6755_IOCFG_GPIO11_PULL_SHIFT	5

static int mt6755_bias_set_combo(struct mtk_pinctrl *hw,
				 const struct mtk_pin_desc *desc,
				 u32 pullup, u32 arg)
{
	void __iomem *reg = hw->base[1] + MT6755_IOCFG_MSDC1_PUPD;
	unsigned int pin = desc->number;
	u32 shift, val, tmp;

	if (pin == MT6755_IOCFG_GPIO11_PIN) {
		void __iomem *pullen = hw->base[1] + MT6755_IOCFG_GPIO11_PULLEN;
		void __iomem *pullsel = hw->base[1] + MT6755_IOCFG_GPIO11_PULLSEL;
		u32 bit = BIT(MT6755_IOCFG_GPIO11_PULL_SHIFT);

		tmp = readl(pullen);
		if (!pullup && arg == MTK_DISABLE) {
			writel(tmp & ~bit, pullen);
			tmp = readl(pullsel);
			writel(tmp & ~bit, pullsel);
			return 0;
		}

		writel(tmp | bit, pullen);
		tmp = readl(pullsel);
		if (pullup)
			writel(tmp | bit, pullsel);
		else
			writel(tmp & ~bit, pullsel);
		return 0;
	}

	if (pin < MT6755_IOCFG_MSDC1_PIN_FIRST ||
	    pin > MT6755_IOCFG_MSDC1_PIN_LAST)
		return -ENOTSUPP;

	if (pullup)
		val = 2;		/* 50k pull-up */
	else if (arg == MTK_DISABLE)
		val = 4;		/* high-Z */
	else
		val = 6;		/* 50k pull-down */

	shift = mt6755_msdc1_pupd_shift[pin];
	tmp = readl(reg);
	tmp = (tmp & ~(GENMASK(2, 0) << shift)) | (val << shift);
	writel(tmp, reg);

	return 0;
}

static int mt6755_bias_get_combo(struct mtk_pinctrl *hw,
				 const struct mtk_pin_desc *desc,
				 u32 *pullup, u32 *arg)
{
	void __iomem *reg = hw->base[1] + MT6755_IOCFG_MSDC1_PUPD;
	unsigned int pin = desc->number;
	u32 val;

	if (pin == MT6755_IOCFG_GPIO11_PIN) {
		void __iomem *pullen = hw->base[1] + MT6755_IOCFG_GPIO11_PULLEN;
		void __iomem *pullsel = hw->base[1] + MT6755_IOCFG_GPIO11_PULLSEL;
		u32 bit = BIT(MT6755_IOCFG_GPIO11_PULL_SHIFT);

		if (!(readl(pullen) & bit)) {
			*pullup = 0;
			*arg = MTK_DISABLE;
		} else if (readl(pullsel) & bit) {
			*pullup = 1;
			*arg = 1;
		} else {
			*pullup = 0;
			*arg = 1;
		}
		return 0;
	}

	if (pin < MT6755_IOCFG_MSDC1_PIN_FIRST ||
	    pin > MT6755_IOCFG_MSDC1_PIN_LAST)
		return -ENOTSUPP;

	val = (readl(reg) >> mt6755_msdc1_pupd_shift[pin]) &
	      GENMASK(2, 0);

	if (val == 2) {
		*pullup = 1;
		*arg = 1;
	} else if (val == 6) {
		*pullup = 0;
		*arg = 1;
	} else {
		*pullup = 0;
		*arg = MTK_DISABLE;
	}

	return 0;
}

/*
 * 160 EINTs in 5 banks of 32 (stock DTB: max_eint_num = 0xa0). port_mask is
 * copied from mt6779 and the debounce table is left out: both unverified,
 * and not needed for the touch interrupt.
 */
static const struct mtk_eint_hw mt6755_eint_hw = {
	.port_mask = 7,
	.ports     = 5,
	.ap_num    = 160,
	.db_cnt    = 0,
};

static const struct mtk_pin_soc mt6755_data = {
	.reg_cal = mt6755_reg_cals,
	.pins = mtk_pins_mt6755,
	.npins = ARRAY_SIZE(mtk_pins_mt6755),
	.ngrps = ARRAY_SIZE(mtk_pins_mt6755),
	.eint_hw = &mt6755_eint_hw,
	.gpio_m = 0,
	.base_names = mt6755_pinctrl_register_base_names,
	.nbase_names = ARRAY_SIZE(mt6755_pinctrl_register_base_names),
	.bias_set_combo = mt6755_bias_set_combo,
	.bias_get_combo = mt6755_bias_get_combo,
};

static const struct of_device_id mt6755_pinctrl_of_match[] = {
	{ .compatible = "mediatek,mt6755-pinctrl", .data = &mt6755_data },
	{ }
};

static struct platform_driver mt6755_pinctrl_driver = {
	.driver = {
		.name = "mt6755-pinctrl",
		.of_match_table = mt6755_pinctrl_of_match,
	},
	.probe = mtk_paris_pinctrl_probe,
};

static int __init mt6755_pinctrl_init(void)
{
	return platform_driver_register(&mt6755_pinctrl_driver);
}
arch_initcall(mt6755_pinctrl_init);
