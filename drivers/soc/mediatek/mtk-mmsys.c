// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2014 MediaTek Inc.
 * Author: James Liao <jamesjj.liao@mediatek.com>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset-controller.h>
#include <linux/soc/mediatek/mtk-mmsys.h>

#include "mtk-mmsys.h"
#include "mt6755-mmsys.h"
#include "mt8167-mmsys.h"
#include "mt8173-mmsys.h"
#include "mt8183-mmsys.h"
#include "mt8186-mmsys.h"
#include "mt8188-mmsys.h"
#include "mt8192-mmsys.h"
#include "mt8195-mmsys.h"
#include "mt8365-mmsys.h"

/*
 * Runtime PM is enabled from the first CRTC enable, so the DIS domain
 * powers off only after the display pipeline is stopped.  Keep it off by
 * default: on the M5 Note the current gate/save-restore path leaves the
 * panel black when the compositor starts, so this remains opt-in until the
 * full display state restore is implemented.
 */
static bool disp_power_rpm;
module_param(disp_power_rpm, bool, 0644);
MODULE_PARM_DESC(disp_power_rpm, "Allow mmsys runtime PM to gate the DIS power domain (default off)");

#define MMSYS_SW_RESET_PER_REG 32

static const struct mtk_mmsys_driver_data mt2701_mmsys_driver_data = {
	.clk_driver = "clk-mt2701-mm",
	.routes = mmsys_default_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_default_routing_table),
};

static const struct mtk_mmsys_driver_data mt2712_mmsys_driver_data = {
	.clk_driver = "clk-mt2712-mm",
	.routes = mmsys_default_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_default_routing_table),
};

static const struct mtk_mmsys_driver_data mt6779_mmsys_driver_data = {
	.clk_driver = "clk-mt6779-mm",
};

static const struct mtk_mmsys_driver_data mt6795_mmsys_driver_data = {
	.clk_driver = "clk-mt6795-mm",
	.routes = mt8173_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8173_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt6797_mmsys_driver_data = {
	.clk_driver = "clk-mt6797-mm",
};

static const struct mtk_mmsys_driver_data mt8167_mmsys_driver_data = {
	.clk_driver = "clk-mt8167-mm",
	.routes = mt8167_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8167_mmsys_routing_table),
};

static const struct mtk_mmsys_driver_data mt8173_mmsys_driver_data = {
	.clk_driver = "clk-mt8173-mm",
	.routes = mt8173_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8173_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt8183_mmsys_driver_data = {
	.clk_driver = "clk-mt8183-mm",
	.routes = mmsys_mt8183_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8183_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8186_mmsys_driver_data = {
	.clk_driver = "clk-mt8186-mm",
	.routes = mmsys_mt8186_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8186_routing_table),
	.sw0_rst_offset = MT8186_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8188_vdosys0_driver_data = {
	.clk_driver = "clk-mt8188-vdo0",
	.routes = mmsys_mt8188_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8188_routing_table),
};

static const struct mtk_mmsys_driver_data mt8192_mmsys_driver_data = {
	.clk_driver = "clk-mt8192-mm",
	.routes = mmsys_mt8192_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8192_routing_table),
	.sw0_rst_offset = MT8186_MMSYS_SW0_RST_B,
	.num_resets = 32,
};

static const struct mtk_mmsys_driver_data mt8195_vdosys0_driver_data = {
	.clk_driver = "clk-mt8195-vdo0",
	.routes = mmsys_mt8195_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8195_routing_table),
};

static const struct mtk_mmsys_driver_data mt8195_vdosys1_driver_data = {
	.clk_driver = "clk-mt8195-vdo1",
	.routes = mmsys_mt8195_vdo1_routing_table,
	.num_routes = ARRAY_SIZE(mmsys_mt8195_vdo1_routing_table),
	.sw0_rst_offset = MT8195_VDO1_SW0_RST_B,
	.num_resets = 64,
};

static const struct mtk_mmsys_driver_data mt8195_vppsys0_driver_data = {
	.clk_driver = "clk-mt8195-vpp0",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8195_vppsys1_driver_data = {
	.clk_driver = "clk-mt8195-vpp1",
	.is_vppsys = true,
};

static const struct mtk_mmsys_driver_data mt8365_mmsys_driver_data = {
	.clk_driver = "clk-mt8365-mm",
	.routes = mt8365_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt8365_mmsys_routing_table),
};

static const struct mtk_mmsys_driver_data mt6755_mmsys_driver_data = {
	.clk_driver = "clk-mt6755-mm",	/* no such driver yet: the device stays unbound, we use fixed-clock stubs */
	.routes = mt6755_mmsys_routing_table,
	.num_routes = ARRAY_SIZE(mt6755_mmsys_routing_table),
	.sw0_rst_offset = MT8183_MMSYS_SW0_RST_B,	/* 0x140, same layout as mt8173/mt6795 (two 32-bit registers) */
	.num_resets = 64,
	.has_disp_power = true,
};

struct mtk_mmsys {
	void __iomem *regs;
	void __iomem *larb0_regs;
	const struct mtk_mmsys_driver_data *data;
	struct platform_device *clks_pdev;
	struct platform_device *drm_pdev;
	spinlock_t lock; /* protects mmsys_sw_rst_b reg */
	struct reset_controller_dev rcdev;
	struct cmdq_client_reg cmdq_base;
	bool rpm_enabled;
	u32 saved_cg0;
	u32 saved_cg1;
	u32 saved_larb0[6];
};

/*
 * SMI LARB0 lives in the DIS power domain on MT6755 but mainline has no
 * MT6755 SMI/IOMMU driver.  The bootloader leaves the display ports in
 * physical-address mode (MMU_EN bit cleared); power-on resets the register
 * to all-MMU-enabled, which makes OVL/RDMA reads return zero.  Keep the
 * LARB0 MMU/security/domain configuration across DIS power cycles.
 */
#define MT6755_SMI_LARB0_BASE		0x14015000
#define MT6755_SMI_LARB0_SIZE		0x1000
static const u16 mt6755_larb0_offsets[] = {
	0xfc0,	/* SMI_LARB_MMU_EN */
	0xfc4,	/* SMI_LARB_SEC_EN */
	0xfd0,	/* SMI_LARB_DOMN_0 */
	0xfd4,	/* SMI_LARB_DOMN_1 */
	0xfd8,	/* SMI_LARB_DOMN_2 */
	0xfdc,	/* SMI_LARB_DOMN_3 */
};

/*
 * The MT6755 DIS MTCMOS domain resets the whole MMSYS register block when it
 * is powered off.  The mainline tree has no MT6755 display clock driver yet,
 * so the DISP clock gates are never programmed by the DRM clock ops.  The
 * mainline primary path uses OVL0(10) RDMA0(12) COLOR0(15) CCORR(16)
 * AAL(17) GAMMA(18) DITHER(19) OVL0_MOUT(25) and DSI engine(0)/digital(1),
 * but the reset value of the other gates is unknown.  Snapshot the complete
 * gate state before power-off and restore it exactly afterwards.
 */
#define MTK_MMSYS_DISP_CG_CON0		0x100
#define MTK_MMSYS_DISP_CG_SET0		0x104
#define MTK_MMSYS_DISP_CG_CLR0		0x108
#define MTK_MMSYS_DISP_CG_CON1		0x110
#define MTK_MMSYS_DISP_CG_SET1		0x114
#define MTK_MMSYS_DISP_CG_CLR1		0x118
#define MTK_MMSYS_DISP_CG0_MASK		0xffffffff
#define MTK_MMSYS_DISP_CG1_MASK		0x0000003f

static void mtk_mmsys_update_bits(struct mtk_mmsys *mmsys, u32 offset, u32 mask, u32 val,
				  struct cmdq_pkt *cmdq_pkt)
{
	int ret;
	u32 tmp;

	if (mmsys->cmdq_base.size && cmdq_pkt) {
		ret = cmdq_pkt_write_mask(cmdq_pkt, mmsys->cmdq_base.subsys,
					  mmsys->cmdq_base.offset + offset, val,
					  mask);
		if (ret)
			pr_debug("CMDQ unavailable: using CPU write\n");
		else
			return;
	}
	tmp = readl_relaxed(mmsys->regs + offset);
	tmp = (tmp & ~mask) | (val & mask);
	writel_relaxed(tmp, mmsys->regs + offset);
}

void mtk_mmsys_ddp_connect(struct device *dev,
			   enum mtk_ddp_comp_id cur,
			   enum mtk_ddp_comp_id next)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_routes *routes = mmsys->data->routes;
	int i;

	for (i = 0; i < mmsys->data->num_routes; i++)
		if (cur == routes[i].from_comp && next == routes[i].to_comp)
			mtk_mmsys_update_bits(mmsys, routes[i].addr, routes[i].mask,
					      routes[i].val, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_connect);

void mtk_mmsys_ddp_disconnect(struct device *dev,
			      enum mtk_ddp_comp_id cur,
			      enum mtk_ddp_comp_id next)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);
	const struct mtk_mmsys_routes *routes = mmsys->data->routes;
	int i;

	for (i = 0; i < mmsys->data->num_routes; i++)
		if (cur == routes[i].from_comp && next == routes[i].to_comp)
			mtk_mmsys_update_bits(mmsys, routes[i].addr, routes[i].mask, 0, NULL);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_disconnect);

void mtk_mmsys_merge_async_config(struct device *dev, int idx, int width, int height,
				  struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_MERGE0_ASYNC_CFG_WD + 0x10 * idx,
			      ~0, height << 16 | width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_merge_async_config);

void mtk_mmsys_hdr_config(struct device *dev, int be_width, int be_height,
			  struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_HDRBE_ASYNC_CFG_WD, ~0,
			      be_height << 16 | be_width, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_hdr_config);

void mtk_mmsys_mixer_in_config(struct device *dev, int idx, bool alpha_sel, u16 alpha,
			       u8 mode, u32 biwidth, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_MIXER_IN1_ALPHA + (idx - 1) * 4, ~0,
			      alpha << 16 | alpha, cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_HDR_TOP_CFG, BIT(19 + idx),
			      alpha_sel << (19 + idx), cmdq_pkt);
	mtk_mmsys_update_bits(mmsys, MT8195_VDO1_MIXER_IN1_PAD + (idx - 1) * 4,
			      GENMASK(31, 16) | GENMASK(1, 0), biwidth << 16 | mode, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mixer_in_config);

void mtk_mmsys_mixer_in_channel_swap(struct device *dev, int idx, bool channel_swap,
				     struct cmdq_pkt *cmdq_pkt)
{
	mtk_mmsys_update_bits(dev_get_drvdata(dev), MT8195_VDO1_MIXER_IN1_PAD + (idx - 1) * 4,
			      BIT(4), channel_swap << 4, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_mixer_in_channel_swap);

void mtk_mmsys_ddp_dpi_fmt_config(struct device *dev, u32 val)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	switch (val) {
	case MTK_DPI_RGB888_SDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB888_SDR_CON, NULL);
		break;
	case MTK_DPI_RGB565_SDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB565_SDR_CON, NULL);
		break;
	case MTK_DPI_RGB565_DDR_CON:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB565_DDR_CON, NULL);
		break;
	case MTK_DPI_RGB888_DDR_CON:
	default:
		mtk_mmsys_update_bits(mmsys, MT8186_MMSYS_DPI_OUTPUT_FORMAT,
				      MT8186_DPI_FORMAT_MASK, MT8186_DPI_RGB888_DDR_CON, NULL);
		break;
	}
}
EXPORT_SYMBOL_GPL(mtk_mmsys_ddp_dpi_fmt_config);

void mtk_mmsys_vpp_rsz_merge_config(struct device *dev, u32 id, bool enable,
				    struct cmdq_pkt *cmdq_pkt)
{
	u32 reg;

	switch (id) {
	case 2:
		reg = MT8195_SVPP2_BUF_BF_RSZ_SWITCH;
		break;
	case 3:
		reg = MT8195_SVPP3_BUF_BF_RSZ_SWITCH;
		break;
	default:
		dev_err(dev, "Invalid id %d\n", id);
		return;
	}

	mtk_mmsys_update_bits(dev_get_drvdata(dev), reg, ~0, enable, cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_vpp_rsz_merge_config);

void mtk_mmsys_vpp_rsz_dcm_config(struct device *dev, bool enable,
				  struct cmdq_pkt *cmdq_pkt)
{
	u32 client;

	client = MT8195_SVPP1_MDP_RSZ;
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_1ST_DIS0, client,
			      ((enable) ? client : 0), cmdq_pkt);
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_2ND_DIS0, client,
			      ((enable) ? client : 0), cmdq_pkt);

	client = MT8195_SVPP2_MDP_RSZ | MT8195_SVPP3_MDP_RSZ;
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_1ST_DIS1, client,
			      ((enable) ? client : 0), cmdq_pkt);
	mtk_mmsys_update_bits(dev_get_drvdata(dev),
			      MT8195_VPP1_HW_DCM_2ND_DIS1, client,
			      ((enable) ? client : 0), cmdq_pkt);
}
EXPORT_SYMBOL_GPL(mtk_mmsys_vpp_rsz_dcm_config);

static int mtk_mmsys_reset_update(struct reset_controller_dev *rcdev, unsigned long id,
				  bool assert)
{
	struct mtk_mmsys *mmsys = container_of(rcdev, struct mtk_mmsys, rcdev);
	unsigned long flags;
	u32 offset;
	u32 reg;

	offset = (id / MMSYS_SW_RESET_PER_REG) * sizeof(u32);
	id = id % MMSYS_SW_RESET_PER_REG;
	reg = mmsys->data->sw0_rst_offset + offset;

	spin_lock_irqsave(&mmsys->lock, flags);

	if (assert)
		mtk_mmsys_update_bits(mmsys, reg, BIT(id), 0, NULL);
	else
		mtk_mmsys_update_bits(mmsys, reg, BIT(id), BIT(id), NULL);

	spin_unlock_irqrestore(&mmsys->lock, flags);

	return 0;
}

static int mtk_mmsys_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mtk_mmsys_reset_update(rcdev, id, true);
}

static int mtk_mmsys_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mtk_mmsys_reset_update(rcdev, id, false);
}

static int mtk_mmsys_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	int ret;

	ret = mtk_mmsys_reset_assert(rcdev, id);
	if (ret)
		return ret;

	usleep_range(1000, 1100);

	return mtk_mmsys_reset_deassert(rcdev, id);
}

static const struct reset_control_ops mtk_mmsys_reset_ops = {
	.assert = mtk_mmsys_reset_assert,
	.deassert = mtk_mmsys_reset_deassert,
	.reset = mtk_mmsys_reset,
};

static void mtk_mmsys_save_cg(struct mtk_mmsys *mmsys)
{
	int i;

	mmsys->saved_cg0 = readl(mmsys->regs + MTK_MMSYS_DISP_CG_CON0);
	mmsys->saved_cg1 = readl(mmsys->regs + MTK_MMSYS_DISP_CG_CON1);

	if (!mmsys->larb0_regs)
		return;
	for (i = 0; i < ARRAY_SIZE(mt6755_larb0_offsets); i++)
		mmsys->saved_larb0[i] = readl(mmsys->larb0_regs +
					      mt6755_larb0_offsets[i]);
}

static void mtk_mmsys_restore_cg(struct mtk_mmsys *mmsys)
{
	u32 c0 = mmsys->saved_cg0 & MTK_MMSYS_DISP_CG0_MASK;
	u32 c1 = mmsys->saved_cg1 & MTK_MMSYS_DISP_CG1_MASK;

	writel(c0, mmsys->regs + MTK_MMSYS_DISP_CG_SET0);
	writel(~c0 & MTK_MMSYS_DISP_CG0_MASK,
	       mmsys->regs + MTK_MMSYS_DISP_CG_CLR0);
	writel(c1, mmsys->regs + MTK_MMSYS_DISP_CG_SET1);
	writel(~c1 & MTK_MMSYS_DISP_CG1_MASK,
	       mmsys->regs + MTK_MMSYS_DISP_CG_CLR1);
}

static void mtk_mmsys_restore_larb0(struct mtk_mmsys *mmsys)
{
	int i;

	if (!mmsys->larb0_regs)
		return;
	for (i = 0; i < ARRAY_SIZE(mt6755_larb0_offsets); i++)
		writel(mmsys->saved_larb0[i], mmsys->larb0_regs +
					     mt6755_larb0_offsets[i]);
}

static void mtk_mmsys_gate_clocks(struct mtk_mmsys *mmsys)
{
	/*
	 * Match the vendor power-down order: stop all DISP clock branches
	 * (including SMI common/LARB0) before the DIS MTCMOS domain is
	 * switched off.  Letting the module clocks run into a powered-off
	 * domain leaves the display blocks in an unusable state even though
	 * their registers are restored after power-on.
	 */
	writel(MTK_MMSYS_DISP_CG0_MASK,
	       mmsys->regs + MTK_MMSYS_DISP_CG_SET0);
	writel(MTK_MMSYS_DISP_CG1_MASK,
	       mmsys->regs + MTK_MMSYS_DISP_CG_SET1);
}

static int mtk_mmsys_runtime_suspend(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	if (!mmsys)
		return 0;

	/*
	 * The DISP clock gate offsets below are MT6755-specific.  Other SoCs
	 * keep their clock tree under the clock driver and never get here
	 * because mtk_mmsys_rpm_enable() is a no-op for them.
	 */
	if (!mmsys->data->has_disp_power)
		return 0;

	/*
	 * Called by genpd before the DIS domain is actually powered off.
	 * All display engines have been stopped and the panel/DSI have been
	 * shut down by DRM by now.  Snapshot the complete gate state, then
	 * gate the DISP clocks before the power domain is removed.  The
	 * DIS power-off resets the MMSYS register block.
	 */
	mtk_mmsys_save_cg(mmsys);
	mtk_mmsys_gate_clocks(mmsys);

	return 0;
}

static int mtk_mmsys_runtime_resume(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	if (!mmsys)
		return 0;

	if (!mmsys->data->has_disp_power)
		return 0;

	/* The register block lost its state while DIS was off. */
	mtk_mmsys_restore_cg(mmsys);
	mtk_mmsys_restore_larb0(mmsys);

	return 0;
}

/*
 * System suspend also powers the DIS domain off through genpd, but it does
 * not call the runtime PM callbacks.  Save/restore the DISP gate state in
 * the system sleep callbacks so the DSI/panel re-init on resume works.
 * Device resume order is parent first, so mmsys restores its gates before
 * the child mediatek-drm device resumes the panel.
 */
static int mtk_mmsys_suspend(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	if (!mmsys || !mmsys->data->has_disp_power)
		return 0;
	mtk_mmsys_save_cg(mmsys);
	mtk_mmsys_gate_clocks(mmsys);
	return 0;
}

static int mtk_mmsys_resume(struct device *dev)
{
	struct mtk_mmsys *mmsys = dev_get_drvdata(dev);

	if (!mmsys || !mmsys->data->has_disp_power)
		return 0;
	mtk_mmsys_restore_cg(mmsys);
	mtk_mmsys_restore_larb0(mmsys);
	return 0;
}

static const struct dev_pm_ops mtk_mmsys_pm_ops = {
	.suspend = mtk_mmsys_suspend,
	.resume = mtk_mmsys_resume,
	.runtime_suspend = mtk_mmsys_runtime_suspend,
	.runtime_resume = mtk_mmsys_runtime_resume,
};

/*
 * Runtime PM must not be enabled at probe time: doing that lets genpd power
 * the DIS domain off before mtk-drm has bound and before the bootloader
 * display pipeline has been stopped (bus hang).  The first CRTC enable calls
 * this helper while the DRM device already holds a runtime-PM reference on
 * its parent (this device), so the domain stays on until the CRTC is disabled
 * and the DRM device drops that reference.
 */
void mtk_mmsys_rpm_enable(struct device *dev)
{
	struct mtk_mmsys *mmsys;

	if (!dev || !READ_ONCE(disp_power_rpm))
		return;

	mmsys = dev_get_drvdata(dev);
	if (!mmsys || mmsys->rpm_enabled || !mmsys->data->has_disp_power)
		return;

	/* Start with a valid snapshot in case the first runtime suspend is
	 * not preceded by a normal display-off sequence. */
	mmsys->saved_cg0 = readl(mmsys->regs + MTK_MMSYS_DISP_CG_CON0);
	mmsys->saved_cg1 = readl(mmsys->regs + MTK_MMSYS_DISP_CG_CON1);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	mmsys->rpm_enabled = true;
}
EXPORT_SYMBOL_GPL(mtk_mmsys_rpm_enable);

static int mtk_mmsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *clks;
	struct platform_device *drm;
	struct mtk_mmsys *mmsys;
	int ret;

	mmsys = devm_kzalloc(dev, sizeof(*mmsys), GFP_KERNEL);
	if (!mmsys)
		return -ENOMEM;

	mmsys->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mmsys->regs)) {
		ret = PTR_ERR(mmsys->regs);
		dev_err(dev, "Failed to ioremap mmsys registers: %d\n", ret);
		return ret;
	}

	mmsys->data = of_device_get_match_data(&pdev->dev);

	if (mmsys->data->has_disp_power) {
		mmsys->larb0_regs = devm_ioremap(dev, MT6755_SMI_LARB0_BASE,
						 MT6755_SMI_LARB0_SIZE);
		if (!mmsys->larb0_regs)
			dev_warn(dev, "failed to map SMI LARB0 registers\n");
	}

	if (mmsys->data->num_resets > 0) {
		spin_lock_init(&mmsys->lock);

		mmsys->rcdev.owner = THIS_MODULE;
		mmsys->rcdev.nr_resets = mmsys->data->num_resets;
		mmsys->rcdev.ops = &mtk_mmsys_reset_ops;
		mmsys->rcdev.of_node = pdev->dev.of_node;
		ret = devm_reset_controller_register(&pdev->dev, &mmsys->rcdev);
		if (ret) {
			dev_err(&pdev->dev, "Couldn't register mmsys reset controller: %d\n", ret);
			return ret;
		}
	}

	/* CMDQ is optional */
	ret = cmdq_dev_get_client_reg(dev, &mmsys->cmdq_base, 0);
	if (ret)
		dev_dbg(dev, "No mediatek,gce-client-reg!\n");

	platform_set_drvdata(pdev, mmsys);

	clks = platform_device_register_data(&pdev->dev, mmsys->data->clk_driver,
					     PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(clks))
		return PTR_ERR(clks);
	mmsys->clks_pdev = clks;

	if (mmsys->data->is_vppsys)
		goto out_probe_done;

	drm = platform_device_register_data(&pdev->dev, "mediatek-drm",
					    PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(drm)) {
		platform_device_unregister(clks);
		return PTR_ERR(drm);
	}
	mmsys->drm_pdev = drm;

out_probe_done:
	return 0;
}

static int mtk_mmsys_remove(struct platform_device *pdev)
{
	struct mtk_mmsys *mmsys = platform_get_drvdata(pdev);

	if (mmsys->rpm_enabled) {
		pm_runtime_disable(&pdev->dev);
		mmsys->rpm_enabled = false;
	}

	platform_device_unregister(mmsys->drm_pdev);
	platform_device_unregister(mmsys->clks_pdev);

	return 0;
}

static const struct of_device_id of_match_mtk_mmsys[] = {
	{ .compatible = "mediatek,mt2701-mmsys", .data = &mt2701_mmsys_driver_data },
	{ .compatible = "mediatek,mt2712-mmsys", .data = &mt2712_mmsys_driver_data },
	{ .compatible = "mediatek,mt6779-mmsys", .data = &mt6779_mmsys_driver_data },
	{ .compatible = "mediatek,mt6795-mmsys", .data = &mt6795_mmsys_driver_data },
	{ .compatible = "mediatek,mt6797-mmsys", .data = &mt6797_mmsys_driver_data },
	{ .compatible = "mediatek,mt8167-mmsys", .data = &mt8167_mmsys_driver_data },
	{ .compatible = "mediatek,mt8173-mmsys", .data = &mt8173_mmsys_driver_data },
	{ .compatible = "mediatek,mt8183-mmsys", .data = &mt8183_mmsys_driver_data },
	{ .compatible = "mediatek,mt8186-mmsys", .data = &mt8186_mmsys_driver_data },
	{ .compatible = "mediatek,mt8188-vdosys0", .data = &mt8188_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8192-mmsys", .data = &mt8192_mmsys_driver_data },
	/* "mediatek,mt8195-mmsys" compatible is deprecated */
	{ .compatible = "mediatek,mt8195-mmsys", .data = &mt8195_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8195-vdosys0", .data = &mt8195_vdosys0_driver_data },
	{ .compatible = "mediatek,mt8195-vdosys1", .data = &mt8195_vdosys1_driver_data },
	{ .compatible = "mediatek,mt8195-vppsys0", .data = &mt8195_vppsys0_driver_data },
	{ .compatible = "mediatek,mt8195-vppsys1", .data = &mt8195_vppsys1_driver_data },
	{ .compatible = "mediatek,mt8365-mmsys", .data = &mt8365_mmsys_driver_data },
	{ .compatible = "mediatek,mt6755-mmsys", .data = &mt6755_mmsys_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_mtk_mmsys);

static struct platform_driver mtk_mmsys_drv = {
	.driver = {
		.name = "mtk-mmsys",
		.of_match_table = of_match_mtk_mmsys,
		.pm = &mtk_mmsys_pm_ops,
	},
	.probe = mtk_mmsys_probe,
	.remove = mtk_mmsys_remove,
};
module_platform_driver(mtk_mmsys_drv);

MODULE_AUTHOR("Yongqiang Niu <yongqiang.niu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek SoC MMSYS driver");
MODULE_LICENSE("GPL");
