// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 APMIXED audio PLL clocks.
 *
 * The APLLs are kept running by the bootloader and are only used as rate
 * sources by the AFE; the driver therefore models them with rate operations
 * only and never powers down the PLLs or the system PLL used as the parent
 * of the audio bus clocks.
 */

#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <dt-bindings/clock/mt6755-clk.h>

#include "clk-mtk.h"
#include "clk-pll.h"

#define MT6755_PLL_FMAX		(3000UL * MHZ)

#define MT6755_PLL(_id, _name, _reg, _pwr_reg, _en_mask, _flags,	\
		   _pcwbits, _pd_reg, _pd_shift, _tuner_reg,		\
		   _pcw_reg, _pcw_shift) {				\
		.id = _id,						\
		.name = _name,						\
		.parent_name = "clk26m",				\
		.reg = _reg,						\
		.pwr_reg = _pwr_reg,					\
		.en_mask = _en_mask,					\
		.flags = _flags,					\
		.rst_bar_mask = BIT(24),				\
		.fmax = MT6755_PLL_FMAX,				\
		.pcwbits = _pcwbits,					\
		.pd_reg = _pd_reg,					\
		.pd_shift = _pd_shift,					\
		.tuner_reg = _tuner_reg,				\
		.pcw_reg = _pcw_reg,					\
		.pcw_shift = _pcw_shift,				\
	}

static const struct mtk_pll_data mt6755_plls[] = {
	MT6755_PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x0220, 0x022c,
		   0xf0000101, HAVE_RST_BAR, 21, 0x0220, 4, 0x0,
		   0x0224, 0),
	MT6755_PLL(CLK_APMIXED_APLL1, "apll1", 0x02a0, 0x02b0,
		   0x00000001, 0, 31, 0x02a0, 4, 0x02a8, 0x02a4, 0),
	MT6755_PLL(CLK_APMIXED_APLL2, "apll2", 0x02b4, 0x02c4,
		   0x00000001, 0, 31, 0x02b4, 4, 0x02bc, 0x02b8, 0),
};

/* Audio PLLs support rate changes but remain powered by the bootloader. */
static const struct clk_ops mt6755_aud_pll_ops = {
	.recalc_rate = mtk_pll_recalc_rate,
	.round_rate = mtk_pll_round_rate,
	.set_rate = mtk_pll_set_rate,
};

/* System PLL is only a rate reference here, never reprogrammed by audio. */
static const struct clk_ops mt6755_ro_pll_ops = {
	.recalc_rate = mtk_pll_recalc_rate,
};

static int clk_mt6755_apmixed_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clk_data;
	struct device_node *node = dev->of_node;
	void __iomem *base;
	int i, ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mt6755_plls); i++) {
		const struct mtk_pll_data *data = &mt6755_plls[i];
		const struct clk_ops *ops;
		struct mtk_clk_pll *pll;
		struct clk_hw *hw;

		if (data->id == CLK_APMIXED_MAINPLL)
			ops = &mt6755_ro_pll_ops;
		else
			ops = &mt6755_aud_pll_ops;

		pll = kzalloc(sizeof(*pll), GFP_KERNEL);
		if (!pll) {
			ret = -ENOMEM;
			goto err_unregister;
		}

		hw = mtk_clk_register_pll_ops(pll, data, base, ops);
		if (IS_ERR(hw)) {
			ret = PTR_ERR(hw);
			dev_err_probe(dev, ret, "failed to register %s\n",
				      data->name);
			goto err_unregister;
		}

		clk_data->hws[data->id] = hw;
	}

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto err_unregister;

	platform_set_drvdata(pdev, clk_data);
	return 0;

err_unregister:
	for (i = 0; i < ARRAY_SIZE(mt6755_plls); i++) {
		struct clk_hw *hw = clk_data->hws[mt6755_plls[i].id];

		if (!IS_ERR_OR_NULL(hw)) {
			mtk_clk_unregister_pll(hw);
			clk_data->hws[mt6755_plls[i].id] = ERR_PTR(-ENOENT);
		}
	}
	mtk_free_clk_data(clk_data);
	return ret;
}

static void clk_mt6755_apmixed_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);
	int i;

	of_clk_del_provider(pdev->dev.of_node);

	for (i = 0; i < ARRAY_SIZE(mt6755_plls); i++) {
		struct clk_hw *hw = clk_data->hws[mt6755_plls[i].id];

		if (!IS_ERR_OR_NULL(hw))
			mtk_clk_unregister_pll(hw);
	}
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id of_match_clk_mt6755_apmixed[] = {
	{ .compatible = "mediatek,mt6755-apmixedsys" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6755_apmixed);

static struct platform_driver clk_mt6755_apmixed_drv = {
	.probe = clk_mt6755_apmixed_probe,
	.remove_new = clk_mt6755_apmixed_remove,
	.driver = {
		.name = "clk-mt6755-apmixed",
		.of_match_table = of_match_clk_mt6755_apmixed,
	},
};
module_platform_driver(clk_mt6755_apmixed_drv);

MODULE_DESCRIPTION("MediaTek MT6755 APMIXED audio PLL driver");
MODULE_LICENSE("GPL");
