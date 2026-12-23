// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 APMIXED audio PLL clocks.
 *
 * The APLLs are kept running by the bootloader and are only used as rate
 * sources by the AFE; the driver therefore models them with rate operations
 * only and never powers down the PLLs or the system PLL used as the parent
 * of the audio bus clocks.
 */

#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/mediatek/mt6755-fhctl.h>

#include <dt-bindings/clock/mt6755-clk.h>

#include "clk-mtk.h"
#include "clk-pll.h"

#define MT6755_PLL_FMAX		(3000UL * MHZ)

/*
 * GPU PLL (MMPLL).  The GPU changes its rate through FHCTL/DVFS on PLL4,
 * following the vendor mt_freqhopping.c / mt_gpufreq.c sequence, so the
 * PLL stays on register control with a valid CON1 value at rest.
 */
#define MT6755_MMPLL_CON1	0x0244
#define MT6755_FHCTL_PHYS	0x1000cf00
#define MT6755_FHCTL_SIZE	0x100
#define MT6755_MMPLL_FHCTL_ID	4

#define MT6755_FHCTL_HP_EN	0x0000
#define MT6755_FHCTL_CLK_CON	0x0004
#define MT6755_FHCTL_RST_CON	0x0008
#define MT6755_FHCTL_SLOPE0	0x000c
#define MT6755_FHCTL_CFG(pll)		(0x0038 + (pll) * 0x14)
#define MT6755_FHCTL_UPDNLMT(pll)	(0x003c + (pll) * 0x14)
#define MT6755_FHCTL_DDS(pll)		(0x0040 + (pll) * 0x14)
#define MT6755_FHCTL_DVFS(pll)		(0x0044 + (pll) * 0x14)
#define MT6755_FHCTL_MON(pll)		(0x0048 + (pll) * 0x14)

#define MT6755_FHCTL_SFSTRX_EN	BIT(2)
#define MT6755_FHCTL_FHCTLX_EN	BIT(0)
#define MT6755_DDS_MASK		0x1fffff
#define MT6755_PLL_CHG		BIT(31)

struct mt6755_mmpll {
	struct clk_hw hw;
	void __iomem *base;
	void __iomem *fhctl;
};

DEFINE_SPINLOCK(mt6755_fhctl_lock);
EXPORT_SYMBOL_GPL(mt6755_fhctl_lock);

static inline struct mt6755_mmpll *to_mt6755_mmpll(struct clk_hw *hw)
{
	return container_of(hw, struct mt6755_mmpll, hw);
}

static void mmpll_update_bits(void __iomem *addr, u32 mask, u32 val)
{
	u32 cur = readl(addr);

	writel((cur & ~mask) | (val & mask), addr);
}

static u32 mmpll_rate_to_dds(unsigned long rate)
{
	u64 dds = DIV_ROUND_CLOSEST_ULL((u64)rate * 32768, 13000000);

	return clamp_t(u32, dds, 0, MT6755_DDS_MASK);
}

static unsigned long mmpll_dds_to_rate(u32 dds)
{
	return DIV_ROUND_CLOSEST_ULL((u64)(dds & MT6755_DDS_MASK) * 406250,
				     1024);
}

static void mt6755_mmpll_fhctl_init(void __iomem *fhctl)
{
	u32 mask = BIT(MT6755_MMPLL_FHCTL_ID);
	unsigned long flags;

	spin_lock_irqsave(&mt6755_fhctl_lock, flags);
	mmpll_update_bits(fhctl + MT6755_FHCTL_CLK_CON, mask, mask);
	mmpll_update_bits(fhctl + MT6755_FHCTL_RST_CON, mask, 0);
	udelay(1);
	mmpll_update_bits(fhctl + MT6755_FHCTL_RST_CON, mask, mask);
	writel(0, fhctl + MT6755_FHCTL_CFG(MT6755_MMPLL_FHCTL_ID));
	writel(0, fhctl + MT6755_FHCTL_UPDNLMT(MT6755_MMPLL_FHCTL_ID));
	writel(0, fhctl + MT6755_FHCTL_DDS(MT6755_MMPLL_FHCTL_ID));
	spin_unlock_irqrestore(&mt6755_fhctl_lock, flags);
}

static int mt6755_mmpll_set_dds(struct mt6755_mmpll *mmpll, u32 dds)
{
	const unsigned int pll = MT6755_MMPLL_FHCTL_ID;
	void __iomem *cfg, *mon;
	unsigned long flags;
	u32 con1, val = 0;
	int i;

	if (!mmpll->fhctl)
		return -EIO;

	cfg = mmpll->fhctl + MT6755_FHCTL_CFG(pll);
	mon = mmpll->fhctl + MT6755_FHCTL_MON(pll);

	spin_lock_irqsave(&mt6755_fhctl_lock, flags);

	/* Sync the current NCPO value into FHCTL first. */
	con1 = readl(mmpll->base + MT6755_MMPLL_CON1);
	writel((con1 & MT6755_DDS_MASK) | MT6755_PLL_CHG,
	       mmpll->fhctl + MT6755_FHCTL_DDS(pll));

	mmpll_update_bits(cfg,
			  MT6755_FHCTL_SFSTRX_EN | MT6755_FHCTL_FHCTLX_EN,
			  MT6755_FHCTL_SFSTRX_EN | MT6755_FHCTL_FHCTLX_EN);
	writel(0x06003c97, mmpll->fhctl + MT6755_FHCTL_SLOPE0);
	mmpll_update_bits(mmpll->fhctl + MT6755_FHCTL_HP_EN,
			  BIT(pll), BIT(pll));
	/* Order HP_EN before the DVFS request. */
	mb();

	writel((dds & MT6755_DDS_MASK) | MT6755_PLL_CHG,
	       mmpll->fhctl + MT6755_FHCTL_DVFS(pll));
	for (i = 0; i < 100; i++) {
		val = readl(mon) & MT6755_DDS_MASK;
		if (val == (dds & MT6755_DDS_MASK))
			break;
		udelay(10);
	}
	if (i == 100) {
		mmpll_update_bits(mmpll->fhctl + MT6755_FHCTL_HP_EN,
				  BIT(pll), 0);
		mmpll_update_bits(cfg,
				  MT6755_FHCTL_SFSTRX_EN |
				  MT6755_FHCTL_FHCTLX_EN, 0);
		writel(0, mmpll->fhctl + MT6755_FHCTL_DVFS(pll));
		spin_unlock_irqrestore(&mt6755_fhctl_lock, flags);
		pr_err("mt6755-clk: MMPLL did not reach DDS 0x%x (MON 0x%x)\n",
		       dds & MT6755_DDS_MASK, val);
		return -ETIMEDOUT;
	}

	/* Write the result back into the PLL's NCPO register. */
	con1 = readl(mmpll->base + MT6755_MMPLL_CON1);
	writel(val | (con1 & 0xffe00000) | MT6755_PLL_CHG,
	       mmpll->base + MT6755_MMPLL_CON1);

	mmpll_update_bits(mmpll->fhctl + MT6755_FHCTL_HP_EN, BIT(pll), 0);
	/* Order the HP_EN clear before unlocking FHCTL. */
	mb();

	spin_unlock_irqrestore(&mt6755_fhctl_lock, flags);
	return 0;
}

static unsigned long mt6755_mmpll_recalc_rate(struct clk_hw *hw,
					      unsigned long parent_rate)
{
	struct mt6755_mmpll *mmpll = to_mt6755_mmpll(hw);
	u32 dds = readl(mmpll->base + MT6755_MMPLL_CON1) & MT6755_DDS_MASK;

	return mmpll_dds_to_rate(dds);
}

static int mt6755_mmpll_determine_rate(struct clk_hw *hw,
				       struct clk_rate_request *req)
{
	u32 dds = mmpll_rate_to_dds(req->rate);

	req->rate = mmpll_dds_to_rate(dds);
	return 0;
}

static int mt6755_mmpll_set_rate(struct clk_hw *hw, unsigned long rate,
				 unsigned long parent_rate)
{
	struct mt6755_mmpll *mmpll = to_mt6755_mmpll(hw);
	u32 dds = mmpll_rate_to_dds(rate);

	return mt6755_mmpll_set_dds(mmpll, dds);
}

static const struct clk_ops mt6755_mmpll_ops = {
	.recalc_rate = mt6755_mmpll_recalc_rate,
	.determine_rate = mt6755_mmpll_determine_rate,
	.set_rate = mt6755_mmpll_set_rate,
};

static const char * const mt6755_mmpll_parents[] = { "clk26m" };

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
	struct mt6755_mmpll *mmpll;
	struct clk_hw *mmpll_hw = NULL;
	void __iomem *fhctl, *base;
	int i, ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	fhctl = devm_ioremap(dev, MT6755_FHCTL_PHYS, MT6755_FHCTL_SIZE);
	if (!fhctl) {
		dev_warn(dev, "failed to map FHCTL, MMPLL rate changes disabled\n");
	} else {
		mt6755_mmpll_fhctl_init(fhctl);
	}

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

	mmpll = devm_kzalloc(dev, sizeof(*mmpll), GFP_KERNEL);
	if (!mmpll) {
		ret = -ENOMEM;
		goto err_unregister;
	}
	mmpll->base = base;
	mmpll->fhctl = fhctl;

	{
		struct clk_init_data init = {
			.name = "mmpll",
			.ops = &mt6755_mmpll_ops,
			.parent_names = mt6755_mmpll_parents,
			.num_parents = ARRAY_SIZE(mt6755_mmpll_parents),
		};

		mmpll->hw.init = &init;
		ret = clk_hw_register(dev, &mmpll->hw);
	}
	if (ret) {
		dev_err_probe(dev, ret, "failed to register mmpll\n");
		goto err_unregister;
	}
	mmpll_hw = &mmpll->hw;
	clk_data->hws[CLK_APMIXED_MMPLL] = mmpll_hw;

	/*
	 * The bootloader normally leaves MMPLL at 520 MHz.  If it was left
	 * unprogrammed, Panfrost would see a zero rate when it picks the
	 * initial OPP; program a safe value through FHCTL instead.
	 */
	if (!(readl(base + MT6755_MMPLL_CON1) & MT6755_DDS_MASK)) {
		ret = mt6755_mmpll_set_dds(mmpll, mmpll_rate_to_dds(520000000));
		if (ret)
			dev_warn(dev, "failed to initialise MMPLL: %d\n", ret);
	}

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto err_unregister;

	platform_set_drvdata(pdev, clk_data);
	return 0;

err_unregister:
	if (mmpll_hw) {
		clk_hw_unregister(mmpll_hw);
		clk_data->hws[CLK_APMIXED_MMPLL] = ERR_PTR(-ENOENT);
	}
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

	if (!IS_ERR_OR_NULL(clk_data->hws[CLK_APMIXED_MMPLL]))
		clk_hw_unregister(clk_data->hws[CLK_APMIXED_MMPLL]);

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
