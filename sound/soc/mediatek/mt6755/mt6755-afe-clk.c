// SPDX-License-Identifier: GPL-2.0
//
// mt6755-afe-clk.c  --  Mediatek 6755 afe clock ctrl
//
// The mainline MT6755 tree has no full clock controller.  The AFE runtime
// PM callbacks use this file to power the SYS_AUD MTCMOS domain on/off via
// SPM and open/close the audio gates in INFRACFG and AUDIO_TOP_CON0,
// reproducing the vendor clk-mt6755.c / clk-mt6755-pg.c sequences.

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#include "mt6755-afe-common.h"
#include "mt6755-afe-clk.h"
#include "mt6755-reg.h"

/* SPM (scpsys syscon) registers, vendor spm_mtcmos_ctrl_audio() */
#define SPM_POWERON_CONFIG_EN	0x0000
#define SPM_PWR_STATUS		0x0180
#define SPM_PWR_STATUS_2ND	0x0184
#define SPM_AUDIO_PWR_CON	0x0314

#define SPM_PROJECT_CODE	0xb16
#define PWR_RST_B_BIT		BIT(0)
#define PWR_ISO_BIT		BIT(1)
#define PWR_ON_BIT		BIT(2)
#define PWR_ON_2ND_BIT		BIT(3)
#define PWR_CLK_DIS_BIT		BIT(4)
#define AUDIO_SRAM_PDN		GENMASK(11, 8)
#define AUDIO_SRAM_PDN_ACK	GENMASK(15, 12)
#define AUDIO_PWR_STA_MASK	BIT(24)

/* INFRACFG gate registers, vendor clk-mt6755.c (set=gate off, clr=gate on) */
#define INFRA1_CG_SET		0x0088
#define INFRA1_CG_CLR		0x008c
#define INFRA2_CG_SET		0x00a4
#define INFRA2_CG_CLR		0x00a8
#define INFRA_AUDIO_BIT		25
#define INFRA_AUDIO_26M_BIT	4

/* AUDIO_TOP_CON0 gates: bit set = clock powered down (PDN) */
#define AUDIO_TOP_CON0_AUDIO_CG	(BIT(2) | BIT(6) | BIT(8) | BIT(9) | \
				 BIT(24) | BIT(25) | BIT(26) | BIT(27))
#define AUDIO_TOP_CON0_BUS_CK	BIT(14)

static int mt6755_audio_power_on(struct mt6755_afe_private *priv,
				 struct device *dev)
{
	struct regmap *spm = priv->spm;
	u32 val;
	int ret;

	ret = regmap_write(spm, SPM_POWERON_CONFIG_EN,
			   (SPM_PROJECT_CODE << 16) | 1);
	if (ret)
		return ret;

	ret = regmap_read(spm, SPM_AUDIO_PWR_CON, &val);
	if (ret)
		return ret;

	if (!(val & PWR_ON_BIT)) {
		regmap_write(spm, SPM_AUDIO_PWR_CON,
			     val | PWR_ON_BIT | PWR_ON_2ND_BIT);

		ret = regmap_read_poll_timeout(spm, SPM_PWR_STATUS, val,
					       val & AUDIO_PWR_STA_MASK,
					       10, 100000);
		if (ret) {
			dev_err(dev, "audio power status timeout\n");
			return ret;
		}
		ret = regmap_read_poll_timeout(spm, SPM_PWR_STATUS_2ND, val,
					       val & AUDIO_PWR_STA_MASK,
					       10, 100000);
		if (ret) {
			dev_err(dev, "audio power status 2nd timeout\n");
			return ret;
		}

		regmap_update_bits(spm, SPM_AUDIO_PWR_CON,
				   PWR_CLK_DIS_BIT | PWR_ISO_BIT, 0);
		regmap_update_bits(spm, SPM_AUDIO_PWR_CON,
				   PWR_RST_B_BIT, PWR_RST_B_BIT);
		regmap_update_bits(spm, SPM_AUDIO_PWR_CON,
				   AUDIO_SRAM_PDN, 0);

		ret = regmap_read_poll_timeout(spm, SPM_AUDIO_PWR_CON, val,
					       !(val & AUDIO_SRAM_PDN_ACK),
					       10, 100000);
		if (ret) {
			dev_err(dev, "audio SRAM powerdown ack timeout\n");
			return ret;
		}
	}

	return 0;
}

static int mt6755_audio_power_off(struct mt6755_afe_private *priv,
				  struct device *dev)
{
	struct regmap *spm = priv->spm;
	u32 val;
	int ret;

	ret = regmap_write(spm, SPM_POWERON_CONFIG_EN,
			   (SPM_PROJECT_CODE << 16) | 1);
	if (ret)
		return ret;

	ret = regmap_read(spm, SPM_AUDIO_PWR_CON, &val);
	if (ret)
		return ret;

	if (!(val & PWR_ON_BIT))
		return 0;

	/* Vendor sequence: SRAM PDN -> ack -> isolation -> clock gate ->
	 * reset -> power off.  The 26M audio bus gate must stay enabled
	 * until SRAM PDN ack is back because the delay IP uses it. */
	ret = regmap_update_bits(spm, SPM_AUDIO_PWR_CON,
				 AUDIO_SRAM_PDN, AUDIO_SRAM_PDN);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(spm, SPM_AUDIO_PWR_CON, val,
				       (val & AUDIO_SRAM_PDN_ACK) ==
				       AUDIO_SRAM_PDN_ACK,
				       10, 100000);
	if (ret) {
		dev_err(dev, "audio SRAM powerdown ack timeout\n");
		return ret;
	}

	regmap_update_bits(spm, SPM_AUDIO_PWR_CON,
			   PWR_ISO_BIT | PWR_CLK_DIS_BIT,
			   PWR_ISO_BIT | PWR_CLK_DIS_BIT);
	regmap_update_bits(spm, SPM_AUDIO_PWR_CON, PWR_RST_B_BIT, 0);
	regmap_update_bits(spm, SPM_AUDIO_PWR_CON,
			   PWR_ON_BIT | PWR_ON_2ND_BIT, 0);

	ret = regmap_read_poll_timeout(spm, SPM_PWR_STATUS, val,
				       !(val & AUDIO_PWR_STA_MASK),
				       10, 100000);
	if (ret) {
		dev_err(dev, "audio power off status timeout\n");
		return ret;
	}
	ret = regmap_read_poll_timeout(spm, SPM_PWR_STATUS_2ND, val,
				       !(val & AUDIO_PWR_STA_MASK),
				       10, 100000);
	if (ret) {
		dev_err(dev, "audio power off status 2nd timeout\n");
		return ret;
	}

	return 0;
}

static int mt6755_afe_gates_on(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	int ret;

	/* Bus clock gates in INFRACFG: enable by writing to the CLR reg. */
	regmap_write(priv->infracfg, INFRA1_CG_CLR, BIT(INFRA_AUDIO_BIT));
	regmap_write(priv->infracfg, INFRA2_CG_CLR,
		     BIT(INFRA_AUDIO_26M_BIT));
	usleep_range(10, 20);

	/* AUDIO_TOP_CON0: bit14 is required for bus access, PDN bits are
	 * active-high and must be cleared to enable AFE/DAC/DAC_PREDIS/ADC/TML
	 * and the 22M/24M audio clocks. */
	ret = regmap_update_bits(afe->regmap, AUDIO_TOP_CON0,
				 AUDIO_TOP_CON0_BUS_CK,
				 AUDIO_TOP_CON0_BUS_CK);
	if (ret)
		return ret;

	ret = regmap_update_bits(afe->regmap, AUDIO_TOP_CON0,
				 AUDIO_TOP_CON0_AUDIO_CG, 0);
	if (ret)
		return ret;

	return 0;
}

static int mt6755_afe_gates_off(struct mtk_base_afe *afe)
{
	/* Stop all AFE audio clocks while the bus clock is still running. */
	return regmap_update_bits(afe->regmap, AUDIO_TOP_CON0,
				  AUDIO_TOP_CON0_AUDIO_CG,
				  AUDIO_TOP_CON0_AUDIO_CG);
}

int mt6755_init_clock(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	struct device *dev = afe->dev;
	struct regmap *spm, *infracfg;

	spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(spm)) {
		dev_err(dev, "failed to get mediatek,spm: %ld\n",
			PTR_ERR(spm));
		return PTR_ERR(spm);
	}
	infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "mediatek,infracfg");
	if (IS_ERR(infracfg)) {
		dev_err(dev, "failed to get mediatek,infracfg: %ld\n",
			PTR_ERR(infracfg));
		return PTR_ERR(infracfg);
	}
	priv->spm = spm;
	priv->infracfg = infracfg;

	return mt6755_afe_enable_clock(afe);
}

int mt6755_afe_enable_clock(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	int ret;

	if (!priv->spm || !priv->infracfg)
		return -EINVAL;

	/* f_f26M_aud_ck is needed by the SPM SRAM powerdown delay IP, so
	 * keep the 26M bus gate open across both power on and power off. */
	regmap_write(priv->infracfg, INFRA2_CG_CLR,
		     BIT(INFRA_AUDIO_26M_BIT));

	ret = mt6755_audio_power_on(priv, afe->dev);
	if (ret) {
		regmap_write(priv->infracfg, INFRA2_CG_SET,
			     BIT(INFRA_AUDIO_26M_BIT));
		return ret;
	}

	/* Give the newly powered audio subsystem a moment before touching
	 * its registers. */
	usleep_range(1000, 2000);

	ret = mt6755_afe_gates_on(afe);
	if (ret) {
		mt6755_audio_power_off(priv, afe->dev);
		regmap_write(priv->infracfg, INFRA2_CG_SET,
			     BIT(INFRA_AUDIO_26M_BIT));
		return ret;
	}

	return 0;
}

int mt6755_afe_disable_clock(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	int ret;

	if (!priv->spm || !priv->infracfg)
		return -EINVAL;

	ret = mt6755_afe_gates_off(afe);
	if (ret)
		return ret;

	/* Gate the audio bus after closing the AFE gates, then power down
	 * SYS_AUD while the 26M bus clock is still alive. */
	regmap_write(priv->infracfg, INFRA1_CG_SET,
		     BIT(INFRA_AUDIO_BIT));
	ret = mt6755_audio_power_off(priv, afe->dev);
	regmap_write(priv->infracfg, INFRA2_CG_SET,
		     BIT(INFRA_AUDIO_26M_BIT));

	return ret;
}
