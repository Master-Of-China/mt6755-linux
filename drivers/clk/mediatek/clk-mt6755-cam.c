// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MT6755 camera MCLK provider.
 *
 * The mainline tree has no topckgen/PLL driver for MT6755, so the camera
 * sensors never get a valid MCLK.  This driver reproduces the vendor CCF
 * sequence for the two sensor clock outputs:
 *
 *   UNIVPLL -> 1248 MHz (postdiv 0, fbkdiv 48)
 *     univpll_d26 -> 48 MHz
 *       camtg_sel -> 48 MHz
 *         img_image_sen_cam
 *           ISP_MCLK1 / ISP_MCLK2
 *
 * The vendor MCLK pads are 24 MHz (the sensor drivers use .mclk = 24), but
 * the internal path runs at 48 MHz; the pad divider is outside this block.
 * The clocks are exposed as "mclk1" and "mclk2" so the sensor driver can
 * use the normal clk API instead of poking registers.
 */
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#define UNIVPLL_CON0			0x0230
#define UNIVPLL_CON1			0x0234
#define UNIVPLL_PWR_CON0		0x023c
#define UNIVPLL_CON0_1248M		0xff000011
#define UNIVPLL_CON1_1248M		0x80180000
#define UNIVPLL_PWR_ON			BIT(0)
#define UNIVPLL_ISO_EN			BIT(1)

/*
 * VENCPLL feeds mm_sel (285.7 MHz), which is the bus/clock parent of the
 * MM/ISP register block.  Without it the SENINF block at 0x15008000 reads
 * back as zero and all MCLK programming is lost.
 */
#define VENCPLL_CON0			0x0260
#define VENCPLL_CON1			0x0264
#define VENCPLL_PWR_CON0		0x026c
#define VENCPLL_CON0_286M		0x00000121
#define VENCPLL_CON1_286M		0x800e0000

#define TOP_CAMTG_MUX			0x0060
#define TOP_CAMTG_MUX_MASK		GENMASK(1, 0)
#define TOP_CAMTG_PARENT_UNIVPLL_D26	1
#define TOP_CAMTG_GATE			BIT(7)
#define TOP_MUX_UPD			0x0004
#define TOP_MUX_UPD_BIT			BIT(8)

#define IMGSYS_CG_CLR			0x0008
#define IMGSYS_CG_ALL			GENMASK(11, 0)

/*
 * SENINF lives at ISP base + 0x4000 (physical 0x15008000).  The vendor
 * HAL's "SENINF+x" offsets are therefore "ISP+0x4000+x" here.
 *
 * PER-TG control (+0x100/+0x500/...) bit 0 must be set, otherwise the
 * SENINF output stage never enables the sensor clock/interface: the
 * sensor powers up but never ACKs I2C.
 */
#define ISP_SENINF_CTRL			0x4000
#define ISP_SENINF_CTRL_BITS		(BIT(10) | BIT(11))
#define ISP_SENINF_TG_CTRL(idx)		(0x4100 + (idx) * 0x400)
#define ISP_SENINF_TG_CTRL_EN		BIT(0)
#define ISP_SENINF_TG(idx)		(0x4120 + (idx) * 0x400)
#define ISP_SENINF_TG_EN		BIT(31)

#define ISP_MCLK1			0x4200
#define ISP_MCLK2			0x4600
#define ISP_MCLK_BITS			(BIT(31) | BIT(29) | BIT(0))
/*
 * SENINF MCLK generator (offset +0x4 from the MCLK enable register).
 * The vendor HAL (SeninfDrvImp::setMclk1/2) is called with
 * mclkFreq = 1 ("48 MHz CAMTG group"), which produces:
 *   bits [5:0]   = (mclkFreq + 1) / 2 = 1
 *   bits [21:16] = mclkFreq          = 1
 * i.e. 0x00010001.  This is also the value read back on stock with the
 * camera running (0x15008204 = 0x00010001).
 */
#define ISP_MCLK_CFG_MASK		(GENMASK(5, 0) | GENMASK(13, 8) | GENMASK(21, 16))
#define ISP_MCLK_CFG_24M		0x00010001

struct mt6755_camclk_chip {
	struct device *dev;
	struct regmap *topckgen;
	struct regmap *apmixed;
	struct regmap *imgsys;
	struct regmap *isp;
};

struct mt6755_camclk {
	struct clk_hw hw;
	struct clk_init_data init;
	struct mt6755_camclk_chip *chip;
	int idx;
};

static u32 camclk_isp_reg(int idx)
{
	return idx ? ISP_MCLK2 : ISP_MCLK1;
}

/*
 * Program UNIVPLL to 1248 MHz using the same VCO/divider split as the
 * vendor clock driver: fbkdiv 96 (VCO 2496 MHz), postdiv /2.  The camera
 * clock is the only user here.  The stock kernel also powers the PLL up
 * explicitly (UNIVPLL_PWR_CON0 = 0x80000001); without it the registers
 * read back as programmed but the PLL is held isolated.
 */
static int mt6755_camclk_set_pll(struct mt6755_camclk_chip *chip)
{
	u32 con0, con1, pwr;
	int ret;

	ret = regmap_update_bits(chip->apmixed, UNIVPLL_PWR_CON0,
				 UNIVPLL_PWR_ON, UNIVPLL_PWR_ON);
	if (ret)
		return ret;
	udelay(1);
	ret = regmap_update_bits(chip->apmixed, UNIVPLL_PWR_CON0,
				 UNIVPLL_ISO_EN, 0);
	if (ret)
		return ret;
	udelay(1);

	ret = regmap_write(chip->apmixed, UNIVPLL_CON0, UNIVPLL_CON0_1248M);
	if (ret)
		return ret;
	ret = regmap_write(chip->apmixed, UNIVPLL_CON1, UNIVPLL_CON1_1248M);
	if (ret)
		return ret;
	udelay(20);

	regmap_read(chip->apmixed, UNIVPLL_CON0, &con0);
	regmap_read(chip->apmixed, UNIVPLL_CON1, &con1);
	regmap_read(chip->apmixed, UNIVPLL_PWR_CON0, &pwr);
	dev_info(chip->dev, "UNIVPLL con0=%08x con1=%08x pwr=%08x\n",
		 con0, con1, pwr);

	return 0;
}

/*
 * VENCPLL = 285.7 MHz, stock value (CON0=0x121, CON1=0x800e0000).
 * It is selected as mm_sel and must run before the SENINF block can be
 * accessed; the stock clock tree has it on whenever the camera is used.
 */
static int mt6755_camclk_set_vencpll(struct mt6755_camclk_chip *chip)
{
	u32 con0, con1, pwr;
	int ret;

	ret = regmap_update_bits(chip->apmixed, VENCPLL_PWR_CON0,
				 UNIVPLL_PWR_ON, UNIVPLL_PWR_ON);
	if (ret)
		return ret;
	udelay(1);
	ret = regmap_update_bits(chip->apmixed, VENCPLL_PWR_CON0,
				 UNIVPLL_ISO_EN, 0);
	if (ret)
		return ret;
	udelay(1);

	ret = regmap_write(chip->apmixed, VENCPLL_CON1, VENCPLL_CON1_286M);
	if (ret)
		return ret;
	ret = regmap_write(chip->apmixed, VENCPLL_CON0, VENCPLL_CON0_286M);
	if (ret)
		return ret;
	udelay(20);

	regmap_read(chip->apmixed, VENCPLL_CON0, &con0);
	regmap_read(chip->apmixed, VENCPLL_CON1, &con1);
	regmap_read(chip->apmixed, VENCPLL_PWR_CON0, &pwr);
	dev_dbg(chip->dev, "VENCPLL con0=%08x con1=%08x pwr=%08x\n",
		con0, con1, pwr);

	return 0;
}

static int mt6755_camclk_set_path(struct mt6755_camclk_chip *chip, int idx)
{
	int ret;

	/* CAMTG parent = univpll_d26, gate bit clear, latch update bit. */
	ret = regmap_update_bits(chip->topckgen, TOP_CAMTG_MUX,
				 TOP_CAMTG_MUX_MASK,
				 TOP_CAMTG_PARENT_UNIVPLL_D26);
	if (ret)
		return ret;
	ret = regmap_update_bits(chip->topckgen, TOP_CAMTG_MUX,
				 TOP_CAMTG_GATE, 0);
	if (ret)
		return ret;
	ret = regmap_write(chip->topckgen, TOP_MUX_UPD, TOP_MUX_UPD_BIT);
	if (ret)
		return ret;

	/* IMG gate block is clear-to-enable (vendor mtk_clk_gate_ops). */
	ret = regmap_write(chip->imgsys, IMGSYS_CG_CLR, IMGSYS_CG_ALL);
	if (ret)
		return ret;

	/* Match the vendor HAL SeninfDrvImp::init/setMclk1 sequence. */
	ret = regmap_update_bits(chip->isp, ISP_SENINF_CTRL,
				 ISP_SENINF_CTRL_BITS, ISP_SENINF_CTRL_BITS);
	if (ret)
		return ret;
	/* Per-TG control: bit 0 enables the SENINF output stage. */
	ret = regmap_update_bits(chip->isp, ISP_SENINF_TG_CTRL(idx),
				 ISP_SENINF_TG_CTRL_EN,
				 ISP_SENINF_TG_CTRL_EN);
	if (ret)
		return ret;
	ret = regmap_write(chip->isp, ISP_SENINF_TG(idx), 0x9eff8080);
	if (ret)
		return ret;

	/* Program the MCLK generator divider (24 MHz from 48 MHz CAMTG). */
	ret = regmap_update_bits(chip->isp, camclk_isp_reg(idx) + 4,
				 ISP_MCLK_CFG_MASK, ISP_MCLK_CFG_24M);
	if (ret)
		return ret;

	/* SENINF_TOP MCLK output enable. */
	ret = regmap_update_bits(chip->isp, camclk_isp_reg(idx),
				 ISP_MCLK_BITS, ISP_MCLK_BITS);
	if (ret)
		return ret;

	return 0;
}

static int mt6755_camclk_enable(struct clk_hw *hw)
{
	struct mt6755_camclk *ck = container_of(hw, struct mt6755_camclk, hw);
	struct mt6755_camclk_chip *chip = ck->chip;
	u32 val = 0;
	int ret;

	ret = mt6755_camclk_set_vencpll(chip);
	if (ret)
		return ret;

	ret = mt6755_camclk_set_pll(chip);
	if (ret)
		return ret;

	ret = mt6755_camclk_set_path(chip, ck->idx);
	if (ret)
		return ret;

	regmap_read(chip->isp, camclk_isp_reg(ck->idx), &val);
	dev_info(chip->dev, "mclk%d on, ISP_MCLK=0x%08x\n", ck->idx + 1, val);

	return 0;
}

static void mt6755_camclk_disable(struct clk_hw *hw)
{
	struct mt6755_camclk *ck = container_of(hw, struct mt6755_camclk, hw);

	regmap_update_bits(ck->chip->isp, camclk_isp_reg(ck->idx),
			   ISP_MCLK_BITS, 0);
}

static int mt6755_camclk_is_enabled(struct clk_hw *hw)
{
	struct mt6755_camclk *ck = container_of(hw, struct mt6755_camclk, hw);
	u32 val = 0;

	regmap_read(ck->chip->isp, camclk_isp_reg(ck->idx), &val);
	return !!(val & BIT(29));
}

static unsigned long mt6755_camclk_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	/* The sensor-side MCLK pad is 24 MHz (vendor .mclk = 24). */
	return 24000000;
}

static const struct clk_ops mt6755_camclk_ops = {
	.enable = mt6755_camclk_enable,
	.disable = mt6755_camclk_disable,
	.is_enabled = mt6755_camclk_is_enabled,
	.recalc_rate = mt6755_camclk_recalc_rate,
};

static const char * const mt6755_camclk_names[] = { "mclk1", "mclk2" };

static int mt6755_camclk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6755_camclk_chip *chip;
	struct clk_hw_onecell_data *data;
	int i, ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;

	chip->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mediatek,topckgen");
	if (IS_ERR(chip->topckgen))
		return dev_err_probe(dev, PTR_ERR(chip->topckgen),
				     "no topckgen syscon\n");
	chip->apmixed = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,apmixed");
	if (IS_ERR(chip->apmixed))
		return dev_err_probe(dev, PTR_ERR(chip->apmixed),
				     "no apmixed syscon\n");
	chip->imgsys = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "mediatek,imgsys");
	if (IS_ERR(chip->imgsys))
		return dev_err_probe(dev, PTR_ERR(chip->imgsys),
				     "no imgsys syscon\n");
	chip->isp = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "mediatek,isp");
	if (IS_ERR(chip->isp))
		return dev_err_probe(dev, PTR_ERR(chip->isp),
				     "no isp syscon\n");

	data = devm_kzalloc(dev, struct_size(data, hws, ARRAY_SIZE(mt6755_camclk_names)),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = ARRAY_SIZE(mt6755_camclk_names);

	for (i = 0; i < data->num; i++) {
		struct mt6755_camclk *ck;

		ck = devm_kzalloc(dev, sizeof(*ck), GFP_KERNEL);
		if (!ck)
			return -ENOMEM;
		ck->chip = chip;
		ck->idx = i;
		ck->init.name = mt6755_camclk_names[i];
		ck->init.ops = &mt6755_camclk_ops;
		ck->init.num_parents = 0;
		ck->hw.init = &ck->init;

		ret = devm_clk_hw_register(dev, &ck->hw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register %s\n",
					     mt6755_camclk_names[i]);
		data->hws[i] = &ck->hw;
	}

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add clock provider\n");

	dev_info(dev, "MT6755 camera MCLK provider registered\n");
	return 0;
}

static const struct of_device_id mt6755_camclk_of_match[] = {
	{ .compatible = "mediatek,mt6755-camclk" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6755_camclk_of_match);

static struct platform_driver mt6755_camclk_driver = {
	.driver = {
		.name = "mt6755-camclk",
		.of_match_table = mt6755_camclk_of_match,
	},
	.probe = mt6755_camclk_probe,
};
module_platform_driver(mt6755_camclk_driver);

MODULE_DESCRIPTION("MediaTek MT6755 camera MCLK provider");
MODULE_LICENSE("GPL");
