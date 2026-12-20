// SPDX-License-Identifier: GPL-2.0
//
// mt6755-afe-clk.c  --  Mediatek 6755 afe clock ctrl
//
// The AFE runtime PM callbacks use the MT6755 CCF providers for the
// topckgen/audiosys/infracfg audio clocks and keep the SYS_AUD MTCMOS
// power/GD sequence here because SPM power gating is not a clock.

#include <linux/bitops.h>
#include <linux/clk.h>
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

static const char * const mt6755_afe_bulk_clk_names[] = {
	"audio_bus",
	"audio_afe",
	"audio_i2s",
	"audio_22m",
	"audio_24m",
	"audio_apll2_tuner",
	"audio_apll_tuner",
	"audio_adc",
	"audio_dac",
	"audio_dac_predis",
	"audio_tml",
};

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

int mt6755_init_clock(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	struct device *dev = afe->dev;
	struct regmap *spm;
	int i, ret;

	spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(spm)) {
		dev_err(dev, "failed to get mediatek,spm: %ld\n",
			PTR_ERR(spm));
		return PTR_ERR(spm);
	}
	priv->spm = spm;

	priv->clk_aud26m = devm_clk_get(dev, "aud_26m_bclk");
	if (IS_ERR(priv->clk_aud26m))
		return dev_err_probe(dev, PTR_ERR(priv->clk_aud26m),
				     "failed to get aud_26m_bclk\n");

	priv->clk_infra_audio = devm_clk_get(dev, "aud_infra");
	if (IS_ERR(priv->clk_infra_audio))
		return dev_err_probe(dev, PTR_ERR(priv->clk_infra_audio),
				     "failed to get aud_infra\n");

	priv->num_bulk_clks = ARRAY_SIZE(mt6755_afe_bulk_clk_names);
	priv->bulk_clks = devm_kcalloc(dev, priv->num_bulk_clks,
				       sizeof(*priv->bulk_clks), GFP_KERNEL);
	if (!priv->bulk_clks)
		return -ENOMEM;

	for (i = 0; i < priv->num_bulk_clks; i++)
		priv->bulk_clks[i].id = mt6755_afe_bulk_clk_names[i];

	ret = devm_clk_bulk_get(dev, priv->num_bulk_clks, priv->bulk_clks);
	if (ret)
		return ret;

	return mt6755_afe_enable_clock(afe);
}

int mt6755_afe_enable_clock(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	struct device *dev = afe->dev;
	int ret;

	if (!priv->spm || !priv->clk_aud26m || !priv->bulk_clks)
		return -EINVAL;

	/* f_f26M_aud_ck is needed by the SPM SRAM powerdown delay IP, so
	 * keep the 26M bus gate open across both power on and power off. */
	ret = clk_prepare_enable(priv->clk_aud26m);
	if (ret)
		return ret;

	ret = mt6755_audio_power_on(priv, dev);
	if (ret)
		goto err_aud26m;

	/* Give the newly powered audio subsystem a moment before touching
	 * its registers. */
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(priv->clk_infra_audio);
	if (ret)
		goto err_power;

	/* audio_bus is first in bulk_clks: it sets AUDIO_TOP_CON0 bit 14
	 * (bus clock enable) before the other audiosys gates are opened. */
	ret = clk_bulk_prepare_enable(priv->num_bulk_clks, priv->bulk_clks);
	if (ret)
		goto err_infra;

	return 0;

err_infra:
	clk_disable_unprepare(priv->clk_infra_audio);
err_power:
	mt6755_audio_power_off(priv, dev);
err_aud26m:
	clk_disable_unprepare(priv->clk_aud26m);
	return ret;
}

int mt6755_afe_disable_clock(struct mtk_base_afe *afe)
{
	struct mt6755_afe_private *priv = afe->platform_priv;
	int ret;

	if (!priv->spm || !priv->clk_aud26m || !priv->bulk_clks)
		return -EINVAL;

	/* Disables bulk_clks in reverse order, so all AFE gates are closed
	 * before the AUDIO_TOP_CON0 bus clock and infra bus gate. */
	clk_bulk_disable_unprepare(priv->num_bulk_clks, priv->bulk_clks);
	clk_disable_unprepare(priv->clk_infra_audio);

	/* Power down SYS_AUD while the 26M bus clock is still alive. */
	ret = mt6755_audio_power_off(priv, afe->dev);
	clk_disable_unprepare(priv->clk_aud26m);

	return ret;
}
