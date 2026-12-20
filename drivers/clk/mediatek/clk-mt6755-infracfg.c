// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 infracfg audio bus gates.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mt6755-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs infra0_cg_regs = {
	.set_ofs = 0x0080,
	.clr_ofs = 0x0084,
	.sta_ofs = 0x0090,
};

static const struct mtk_gate_regs infra1_cg_regs = {
	.set_ofs = 0x0088,
	.clr_ofs = 0x008c,
	.sta_ofs = 0x0094,
};

static const struct mtk_gate_regs infra2_cg_regs = {
	.set_ofs = 0x00a4,
	.clr_ofs = 0x00a8,
	.sta_ofs = 0x00ac,
};

static const struct mtk_gate infra_gates[] = {
	GATE_MTK(CLK_INFRA_AUDIO, "infra_audio", "aud_intbus_sel",
		 &infra1_cg_regs, 25, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_AUDIO_26M_BCLK, "infra_audio26mbclk", "clk26m",
		 &infra2_cg_regs, 4, &mtk_clk_gate_ops_setclr),
	/*
	 * The topckgen parent muxes for THERM/AUXADC are left as the
	 * bootloader configured them; the gate bit is all the thermal
	 * driver needs to toggle.
	 */
	GATE_MTK(CLK_INFRA_THERM, "infra_therm", "clk26m",
		 &infra0_cg_regs, 10, &mtk_clk_gate_ops_setclr),
	GATE_MTK(CLK_INFRA_AUXADC, "infra_auxadc", "clk26m",
		 &infra1_cg_regs, 10, &mtk_clk_gate_ops_setclr),
};

static const struct mtk_clk_desc infra_desc = {
	.clks = infra_gates,
	.num_clks = ARRAY_SIZE(infra_gates),
};

static const struct of_device_id of_match_clk_mt6755_infracfg[] = {
	{ .compatible = "mediatek,mt6755-infracfg", .data = &infra_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6755_infracfg);

static struct platform_driver clk_mt6755_infracfg_drv = {
	.probe = mtk_clk_simple_probe,
	.remove_new = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6755-infracfg",
		.of_match_table = of_match_clk_mt6755_infracfg,
	},
};
module_platform_driver(clk_mt6755_infracfg_drv);

MODULE_DESCRIPTION("MediaTek MT6755 infracfg audio clock driver");
MODULE_LICENSE("GPL");
