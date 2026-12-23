// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 topckgen audio clocks (factors + muxes).
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mt6755-clk.h>

#include "clk-mtk.h"
#include "clk-mux.h"

static DEFINE_SPINLOCK(mt6755_top_clk_lock);

static const char * const audio_parents[] = {
	"clk26m",
	"syspll3_d4",
	"syspll4_d4",
	"syspll1_d16",
};

static const char * const aud_intbus_parents[] = {
	"clk26m",
	"syspll1_d4",
	"syspll4_d2",
};

static const char * const aud_1_parents[] = {
	"clk26m",
	"apll1_ck",
};

static const char * const aud_2_parents[] = {
	"clk26m",
	"apll2_ck",
};

/*
 * MFG uses clk26m or MMPLL.  The remaining two mux positions exist in
 * hardware (univpll_d3/syspll_d3) but are not modelled here; map them to
 * clk26m so an unexpected bootloader value cannot produce an invalid
 * parent index.  Panfrost always selects the MMPLL parent.
 */
static const char * const mfg_parents[] = {
	"clk26m",
	"mmpll_ck",
	"clk26m",
	"clk26m",
};

static const struct mtk_fixed_factor top_factors[] = {
	FACTOR_FLAGS(CLK_TOP_SYSPLL_CK, "syspll_ck", "mainpll", 1, 1, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL1_CK, "syspll1_ck", "mainpll", 1, 2, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL1_D4, "syspll1_d4", "syspll1_ck", 1, 4, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL1_D16, "syspll1_d16", "syspll1_ck", 1, 16, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL3_CK, "syspll3_ck", "mainpll", 1, 5, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL3_D4, "syspll3_d4", "syspll3_ck", 1, 4, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL4_CK, "syspll4_ck", "mainpll", 1, 7, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL4_D2, "syspll4_d2", "syspll4_ck", 1, 2, 0),
	FACTOR_FLAGS(CLK_TOP_SYSPLL4_D4, "syspll4_d4", "syspll4_ck", 1, 4, 0),
	FACTOR(CLK_TOP_AD_APLL1_CK, "apll1_ck", "apll1", 1, 1),
	FACTOR(CLK_TOP_AD_APLL2_CK, "apll2_ck", "apll2", 1, 1),
	FACTOR(CLK_TOP_MMPLL_CK, "mmpll_ck", "mmpll", 1, 1),
};

static const struct mtk_mux top_muxes[] = {
	/* CLK_CFG_4 */
	GATE_CLR_SET_UPD_FLAGS(CLK_TOP_AUDIO_SEL, "audio_sel", audio_parents,
			       0x0080, 0, 0, 16, 2, 23, 0x0004, 17,
			       CLK_SET_RATE_PARENT, mtk_mux_gate_upd_ops),
	GATE_CLR_SET_UPD_FLAGS(CLK_TOP_AUD_INTBUS_SEL, "aud_intbus_sel",
			       aud_intbus_parents, 0x0080, 0, 0, 24, 2,
			       31, 0x0004, 18, 0,
			       mtk_mux_gate_upd_ops),
	/* CLK_CFG_6 */
	GATE_CLR_SET_UPD_FLAGS(CLK_TOP_AUD_1_SEL, "aud_1_sel", aud_1_parents,
			       0x00a0, 0, 0, 16, 1, 23, 0x0004, 25,
			       CLK_SET_RATE_PARENT, mtk_mux_gate_upd_ops),
	GATE_CLR_SET_UPD_FLAGS(CLK_TOP_AUD_2_SEL, "aud_2_sel", aud_2_parents,
			       0x00a0, 0, 0, 24, 1, 31, 0x0004, 26,
			       CLK_SET_RATE_PARENT, mtk_mux_gate_upd_ops),
	/* CLK_CFG_1 */
	GATE_CLR_SET_UPD_FLAGS(CLK_TOP_MFG_SEL, "mfg_sel", mfg_parents,
			       0x0050, 0, 0, 24, 2, 31, 0x0004, 7,
			       CLK_SET_RATE_PARENT, mtk_mux_gate_upd_ops),
};

static const struct mtk_clk_desc topck_desc = {
	.factor_clks = top_factors,
	.num_factor_clks = ARRAY_SIZE(top_factors),
	.mux_clks = top_muxes,
	.num_mux_clks = ARRAY_SIZE(top_muxes),
	.clk_lock = &mt6755_top_clk_lock,
};

static const struct of_device_id of_match_clk_mt6755_topckgen[] = {
	{ .compatible = "mediatek,mt6755-topckgen", .data = &topck_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6755_topckgen);

static struct platform_driver clk_mt6755_topckgen_drv = {
	.probe = mtk_clk_simple_probe,
	.remove_new = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6755-topckgen",
		.of_match_table = of_match_clk_mt6755_topckgen,
	},
};
module_platform_driver(clk_mt6755_topckgen_drv);

MODULE_DESCRIPTION("MediaTek MT6755 topckgen audio clock driver");
MODULE_LICENSE("GPL");
