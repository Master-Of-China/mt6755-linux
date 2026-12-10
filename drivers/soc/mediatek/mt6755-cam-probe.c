// SPDX-License-Identifier: GPL-2.0
/*
 * Meizu M5 Note camera bring-up probe.
 *
 * Minimal I2C driver for the two Meizu M5 Note camera sensors:
 * main S5K3L8 (QTECH, 0x2d, MCLK1, VCAMD 1.2 V) and front S5K5E8YX
 * (KERR2, 0x10, MCLK2, VGP3 1.22 V).  It does not implement V4L2
 * streaming yet: the only goal is to reproduce the power sequence
 * measured on a working stock phone and read the sensor ID.
 *
 * Measured reference (stock 3.18, main camera):
 *   MCLK1 -> VCAMA +1.0 ms -> VCAMD +1.5 ms -> VCAMIO +1.5 ms ->
 *   PDN high +2.7 ms -> AF_EN high +5.9 ms -> first I2C +17 ms
 *   (about 23 ms after PDN release).
 *
 * Sensor ID: reg 0x0000 = 0x30, reg 0x0001 = 0xC8 -> 0x30C8.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define S5K3L8_ID		0x30c8
#define S5K5E8_ID		0x5e80
#define SENSOR_REG_ID_HI	0x0000
#define SENSOR_REG_ID_LO	0x0001

struct mt6755_cam_data {
	const char *name;
	u32 sensor_id;
	u32 mclk_reg;
	u32 vdd_uv;		/* VCAMD for S5K3L8, VGP3 for S5K5E8 */
};

/* MT6755 camera clock registers (physical addresses from the vendor tree). */
#define TOPCKGEN_CAMTG_SEL	0x0060
#define TOPCKGEN_CAMTG_MASK	GENMASK(1, 0)
#define TOPCKGEN_CAMTG_UNIVPLL_D26	1	/* 48 MHz */
#define TOPCKGEN_CAMTG_GATE_SET	0x0004
#define TOPCKGEN_CAMTG_GATE_BIT	BIT(8)
#define IMGSYS_CG_CLR		0x0008
#define IMGSYS_CG_ALL		GENMASK(11, 0)
#define ISP_MCLK1_EN		0x4200
#define ISP_MCLK2_EN		0x4600
#define ISP_MCLK_EN_BIT		(BIT(29) | BIT(0))

/* SPM (MTCMOS) registers, offsets inside scpsys@10006000. */
#define SPM_POWERON_CONFIG_EN	0x0000
#define SPM_PWR_STATUS		0x0180
#define SPM_PWR_STATUS_2ND	0x0184
#define SPM_ISP_PWR_CON		0x0308
#define SPM_PROJECT_CODE	0xb16
#define ISP_PWR_STA_MASK	BIT(5)
#define PWR_RST_B		BIT(0)
#define PWR_ISO			BIT(1)
#define PWR_ON			BIT(2)
#define PWR_ON_2ND		BIT(3)
#define PWR_CLK_DIS		BIT(4)
#define ISP_SRAM_PDN		(BIT(8) | BIT(9))
#define ISP_SRAM_PDN_ACK	(BIT(12) | BIT(13))

/* Delays from the measured stock sequence. */
#define T_MCLK_TO_VCAMA_US	1000
#define T_VCAMA_TO_VCAMD_US	1500
#define T_VCAMD_TO_VCAMIO_US	1500
#define T_VCAMIO_TO_PDN_US	2700
#define T_PDN_TO_AFEN_US	5900
#define T_AFEN_TO_I2C_US	20000

struct mt6755_cam {
	struct i2c_client *client;
	const struct mt6755_cam_data *data;
	struct regmap *regmap;
	struct regmap *topckgen;
	struct regmap *imgsys;
	struct regmap *isp;
	struct regmap *spm;
	struct regulator *vcama;
	struct regulator *vcamd;
	struct regulator *vcamio;
	struct gpio_desc *pwdn;
	struct gpio_desc *af_en;
	bool mclk_enabled;
};

static bool keep_power;
module_param(keep_power, bool, 0644);
MODULE_PARM_DESC(keep_power, "Leave the sensor powered after probing");

static int mt6755_spm_wait(struct regmap *spm, u32 reg, u32 mask, bool set)
{
	u32 val;
	int i;

	for (i = 0; i < 1000; i++) {
		regmap_read(spm, reg, &val);
		if (set ? ((val & mask) == mask) : !(val & mask))
			return 0;
		usleep_range(10, 20);
	}

	return -ETIMEDOUT;
}

/* Turn on the ISP MTCMOS domain (vendor spm_mtcmos_ctrl_isp()). */
static int mt6755_isp_power_on(struct mt6755_cam *cam)
{
	struct regmap *spm = cam->spm;
	u32 val;
	int ret;

	regmap_write(spm, SPM_POWERON_CONFIG_EN,
		     (SPM_PROJECT_CODE << 16) | BIT(0));

	regmap_read(spm, SPM_ISP_PWR_CON, &val);
	regmap_write(spm, SPM_ISP_PWR_CON, val | PWR_ON | PWR_ON_2ND);

	ret = mt6755_spm_wait(spm, SPM_PWR_STATUS, ISP_PWR_STA_MASK, true);
	if (ret)
		return ret;
	ret = mt6755_spm_wait(spm, SPM_PWR_STATUS_2ND, ISP_PWR_STA_MASK, true);
	if (ret)
		return ret;

	regmap_read(spm, SPM_ISP_PWR_CON, &val);
	regmap_write(spm, SPM_ISP_PWR_CON,
		     (val & ~(PWR_CLK_DIS | PWR_ISO)) | PWR_RST_B);

	regmap_read(spm, SPM_ISP_PWR_CON, &val);
	regmap_write(spm, SPM_ISP_PWR_CON, val & ~ISP_SRAM_PDN);

	return mt6755_spm_wait(spm, SPM_ISP_PWR_CON, ISP_SRAM_PDN_ACK, false);
}

static int mt6755_cam_mclk(struct mt6755_cam *cam, bool on)
{
	int ret;

	if (on) {
		ret = mt6755_isp_power_on(cam);
		if (ret)
			return ret;

		ret = regmap_update_bits(cam->topckgen, TOPCKGEN_CAMTG_SEL,
					 TOPCKGEN_CAMTG_MASK,
					 TOPCKGEN_CAMTG_UNIVPLL_D26);
		if (ret)
			return ret;
		/* Mux update gate in topckgen (set-to-enable). */
		ret = regmap_write(cam->topckgen, TOPCKGEN_CAMTG_GATE_SET,
				   TOPCKGEN_CAMTG_GATE_BIT);
		if (ret)
			return ret;
		/* MTK gate blocks are clear-to-enable. */
		ret = regmap_write(cam->imgsys, IMGSYS_CG_CLR, IMGSYS_CG_ALL);
		if (ret)
			return ret;
		ret = regmap_update_bits(cam->isp, cam->data->mclk_reg,
					 ISP_MCLK_EN_BIT, ISP_MCLK_EN_BIT);
		if (ret)
			return ret;
		cam->mclk_enabled = true;
	} else {
		ret = regmap_update_bits(cam->isp, cam->data->mclk_reg,
					 ISP_MCLK_EN_BIT, 0);
		if (ret)
			return ret;
		cam->mclk_enabled = false;
	}

	return 0;
}

static void mt6755_cam_power_off(struct mt6755_cam *cam)
{
	if (cam->af_en)
		gpiod_set_value_cansleep(cam->af_en, 0);
	if (cam->pwdn)
		gpiod_set_value_cansleep(cam->pwdn, 0);
	udelay(800);
	if (cam->vcamio && regulator_is_enabled(cam->vcamio))
		regulator_disable(cam->vcamio);
	udelay(1000);
	if (cam->vcamd && regulator_is_enabled(cam->vcamd))
		regulator_disable(cam->vcamd);
	udelay(1000);
	if (cam->vcama && regulator_is_enabled(cam->vcama))
		regulator_disable(cam->vcama);
	if (cam->mclk_enabled)
		mt6755_cam_mclk(cam, false);
}

static int mt6755_cam_power_on(struct mt6755_cam *cam)
{
	int ret;

	/* MCLK first, then VCAMA -> VCAMD -> VCAMIO. */
	ret = mt6755_cam_mclk(cam, true);
	if (ret)
		return ret;

	ret = regulator_set_voltage(cam->vcama, 2800000, 2800000);
	if (ret)
		goto err;
	ret = regulator_enable(cam->vcama);
	if (ret)
		goto err;
	usleep_range(T_MCLK_TO_VCAMA_US, T_MCLK_TO_VCAMA_US + 200);

	ret = regulator_set_voltage(cam->vcamd, cam->data->vdd_uv,
				    cam->data->vdd_uv);
	if (ret)
		goto err;
	ret = regulator_enable(cam->vcamd);
	if (ret)
		goto err;
	usleep_range(T_VCAMA_TO_VCAMD_US, T_VCAMA_TO_VCAMD_US + 200);

	ret = regulator_set_voltage(cam->vcamio, 1800000, 1800000);
	if (ret)
		goto err;
	ret = regulator_enable(cam->vcamio);
	if (ret)
		goto err;
	usleep_range(T_VCAMD_TO_VCAMIO_US, T_VCAMD_TO_VCAMIO_US + 200);

	usleep_range(T_VCAMIO_TO_PDN_US, T_VCAMIO_TO_PDN_US + 200);
	gpiod_set_value_cansleep(cam->pwdn, 1);

	usleep_range(T_PDN_TO_AFEN_US, T_PDN_TO_AFEN_US + 300);
	if (cam->af_en)
		gpiod_set_value_cansleep(cam->af_en, 1);

	usleep_range(T_AFEN_TO_I2C_US, T_AFEN_TO_I2C_US + 5000);

	return 0;

err:
	mt6755_cam_power_off(cam);
	return ret;
}

static const struct regmap_config s5k3l8_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
};

static int mt6755_cam_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct mt6755_cam *cam;
	const struct mt6755_cam_data *data;
	u32 hi = 0, lo = 0, id;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->client = client;
	cam->data = data;
	i2c_set_clientdata(client, cam);

	cam->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,topckgen");
	if (IS_ERR(cam->topckgen))
		return dev_err_probe(dev, PTR_ERR(cam->topckgen),
				     "no topckgen syscon\n");
	cam->imgsys = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "mediatek,imgsys");
	if (IS_ERR(cam->imgsys))
		return dev_err_probe(dev, PTR_ERR(cam->imgsys),
				     "no imgsys syscon\n");
	cam->isp = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "mediatek,isp");
	if (IS_ERR(cam->isp))
		return dev_err_probe(dev, PTR_ERR(cam->isp),
				     "no isp syscon\n");
	cam->spm = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "mediatek,spm");
	if (IS_ERR(cam->spm))
		return dev_err_probe(dev, PTR_ERR(cam->spm),
				     "no spm syscon\n");

	cam->vcama = devm_regulator_get(dev, "vcama");
	if (IS_ERR(cam->vcama))
		return dev_err_probe(dev, PTR_ERR(cam->vcama),
				     "no vcama supply\n");
	cam->vcamd = devm_regulator_get(dev, "vcamd");
	if (IS_ERR(cam->vcamd))
		return dev_err_probe(dev, PTR_ERR(cam->vcamd),
				     "no vcamd supply\n");
	cam->vcamio = devm_regulator_get(dev, "vcamio");
	if (IS_ERR(cam->vcamio))
		return dev_err_probe(dev, PTR_ERR(cam->vcamio),
				     "no vcamio supply\n");

	cam->pwdn = devm_gpiod_get(dev, "pwdn", GPIOD_OUT_LOW);
	if (IS_ERR(cam->pwdn))
		return dev_err_probe(dev, PTR_ERR(cam->pwdn),
				     "no pwdn gpio\n");
	cam->af_en = devm_gpiod_get_optional(dev, "af-en", GPIOD_OUT_LOW);
	if (IS_ERR(cam->af_en))
		return dev_err_probe(dev, PTR_ERR(cam->af_en),
				     "no af-en gpio\n");

	cam->regmap = devm_regmap_init_i2c(client, &s5k3l8_regmap_config);
	if (IS_ERR(cam->regmap))
		return dev_err_probe(dev, PTR_ERR(cam->regmap),
				     "failed to init regmap\n");

	ret = mt6755_cam_power_on(cam);
	if (ret) {
		dev_err(dev, "power-on failed: %d\n", ret);
		return ret;
	}

	dev_info(dev, "%s rails: vcama=%d uV, vdd=%d uV, vcamio=%d uV\n",
		 cam->data->name,
		 regulator_get_voltage(cam->vcama),
		 regulator_get_voltage(cam->vcamd),
		 regulator_get_voltage(cam->vcamio));
	{
		u32 mclk;
		regmap_read(cam->isp, cam->data->mclk_reg, &mclk);
		dev_info(dev, "%s MCLK register = 0x%08x\n",
			 cam->data->name, mclk);
	}

	ret = regmap_read(cam->regmap, SENSOR_REG_ID_HI, &hi);
	if (ret) {
		dev_err(dev, "%s: I2C read 0x0000 failed: %d (no ACK?)\n",
			cam->data->name, ret);
		goto out_power_off;
	}
	ret = regmap_read(cam->regmap, SENSOR_REG_ID_LO, &lo);
	if (ret) {
		dev_err(dev, "%s: I2C read 0x0001 failed: %d\n",
			cam->data->name, ret);
		goto out_power_off;
	}

	id = (hi << 8) | lo;
	if (id == cam->data->sensor_id)
		dev_info(dev, "%s detected, ID=0x%04x\n",
			 cam->data->name, id);
	else
		dev_warn(dev, "%s: unexpected ID 0x%04x (want 0x%04x)\n",
			 cam->data->name, id, cam->data->sensor_id);

out_power_off:
	if (!keep_power)
		mt6755_cam_power_off(cam);
	else
		dev_info(dev, "keep_power=1: sensor left powered\n");
	return 0;
}

static void mt6755_cam_remove(struct i2c_client *client)
{
	struct mt6755_cam *cam = i2c_get_clientdata(client);

	mt6755_cam_power_off(cam);
}

static const struct mt6755_cam_data mt6755_s5k3l8_data = {
	.name = "S5K3L8",
	.sensor_id = S5K3L8_ID,
	.mclk_reg = ISP_MCLK1_EN,
	.vdd_uv = 1200000,
};

static const struct mt6755_cam_data mt6755_s5k5e8_data = {
	.name = "S5K5E8",
	.sensor_id = S5K5E8_ID,
	.mclk_reg = ISP_MCLK2_EN,
	.vdd_uv = 1220000,
};

static const struct of_device_id mt6755_cam_of_match[] = {
	{ .compatible = "samsung,s5k3l8", .data = &mt6755_s5k3l8_data },
	{ .compatible = "samsung,s5k5e8", .data = &mt6755_s5k5e8_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6755_cam_of_match);

static struct i2c_driver mt6755_cam_driver = {
	.driver = {
		.name = "s5k3l8-probe",
		.of_match_table = mt6755_cam_of_match,
	},
	.probe_new = mt6755_cam_probe,
	.remove = mt6755_cam_remove,
};
module_i2c_driver(mt6755_cam_driver);

MODULE_DESCRIPTION("Meizu M5 Note S5K3L8 bring-up probe");
MODULE_LICENSE("GPL");
