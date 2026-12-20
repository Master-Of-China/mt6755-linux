// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 audiosys gate clocks (AUDIO_TOP_CON0 / AUDIO_TOP_CON0_2).
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mt6755-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs audio0_cg_regs = {
	.set_ofs = 0x0000,
	.clr_ofs = 0x0000,
	.sta_ofs = 0x0000,
};

static const struct mtk_gate_regs audio_div0_cg_regs = {
	.set_ofs = 0x05a0,
	.clr_ofs = 0x05a0,
	.sta_ofs = 0x05a0,
};

#define GATE_AUDIO0(_id, _name, _parent, _shift)		\
	GATE_MTK(_id, _name, _parent, &audio0_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_no_setclr)

#define GATE_AUDIO0_INV(_id, _name, _parent, _shift)		\
	GATE_MTK(_id, _name, _parent, &audio0_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_no_setclr_inv)

static const struct mtk_gate audio_clks[] = {
	/* AUDIO_TOP_CON0 bit 14 is active-high bus clock enable */
	GATE_AUDIO0_INV(CLK_AUDIO_BUS, "audio_bus", "clk26m", 14),

	/* AUDIO_TOP_CON0 bits are active-high power-down bits */
	GATE_AUDIO0(CLK_AUDIO_AFE, "audio_afe", "audio_sel", 2),
	GATE_AUDIO0(CLK_AUDIO_I2S, "audio_i2s", "audio_sel", 6),
	GATE_AUDIO0(CLK_AUDIO_22M, "audio_22m", "aud_1_sel", 8),
	GATE_AUDIO0(CLK_AUDIO_24M, "audio_24m", "aud_2_sel", 9),
	GATE_AUDIO0(CLK_AUDIO_APLL2_TUNER, "audio_apll2_tuner",
		    "aud_2_sel", 18),
	GATE_AUDIO0(CLK_AUDIO_APLL_TUNER, "audio_apll_tuner",
		    "aud_1_sel", 19),
	GATE_AUDIO0(CLK_AUDIO_ADC, "audio_adc", "audio_sel", 24),
	GATE_AUDIO0(CLK_AUDIO_DAC, "audio_dac", "audio_sel", 25),
	GATE_AUDIO0(CLK_AUDIO_DAC_PREDIS, "audio_dac_predis",
		    "audio_sel", 26),
	GATE_AUDIO0(CLK_AUDIO_TML, "audio_tml", "audio_sel", 27),

	/* AUDIO_TOP_CON0_2 bits are APLL div0 power-down bits */
	GATE_MTK(CLK_AUDIO_APLL1_DIV0, "audio_apll1div0", "clk26m",
		 &audio_div0_cg_regs, 0, &mtk_clk_gate_ops_no_setclr),
	GATE_MTK(CLK_AUDIO_APLL2_DIV0, "audio_apll2div0", "clk26m",
		 &audio_div0_cg_regs, 1, &mtk_clk_gate_ops_no_setclr),
};

static const struct mtk_clk_desc audio_desc = {
	.clks = audio_clks,
	.num_clks = ARRAY_SIZE(audio_clks),
};

static const struct of_device_id of_match_clk_mt6755_audiosys[] = {
	{ .compatible = "mediatek,mt6755-audiosys", .data = &audio_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6755_audiosys);

static struct platform_driver clk_mt6755_audiosys_drv = {
	.probe = mtk_clk_simple_probe,
	.remove_new = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6755-audiosys",
		.of_match_table = of_match_clk_mt6755_audiosys,
	},
};
module_platform_driver(clk_mt6755_audiosys_drv);

MODULE_DESCRIPTION("MediaTek MT6755 audiosys clock driver");
MODULE_LICENSE("GPL");
