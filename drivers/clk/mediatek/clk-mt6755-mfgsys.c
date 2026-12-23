// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 MFGSYS gate.
 *
 * MFG_BG3D gates the GPU core clock on the MFGSYS block at 0x13000000.
 * The parent is the topckgen mfg_sel mux, which selects MMPLL.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mt6755-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mfg_cg_regs = {
	.sta_ofs = 0x0000,
	.set_ofs = 0x0004,
	.clr_ofs = 0x0008,
};

static const struct mtk_gate mfg_gates[] = {
	GATE_MTK_FLAGS(CLK_MFG_BG3D, "mfg_bg3d", "mfg_sel", &mfg_cg_regs, 0,
		       &mtk_clk_gate_ops_setclr, CLK_SET_RATE_PARENT),
};

static const struct mtk_clk_desc mfg_desc = {
	.clks = mfg_gates,
	.num_clks = ARRAY_SIZE(mfg_gates),
};

static const struct of_device_id of_match_clk_mt6755_mfgsys[] = {
	{ .compatible = "mediatek,mt6755-mfgsys", .data = &mfg_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6755_mfgsys);

static struct platform_driver clk_mt6755_mfgsys_drv = {
	.probe = mtk_clk_simple_probe,
	.remove_new = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6755-mfgsys",
		.of_match_table = of_match_clk_mt6755_mfgsys,
	},
};
module_platform_driver(clk_mt6755_mfgsys_drv);

MODULE_DESCRIPTION("MediaTek MT6755 MFGSYS clock driver");
MODULE_LICENSE("GPL");
