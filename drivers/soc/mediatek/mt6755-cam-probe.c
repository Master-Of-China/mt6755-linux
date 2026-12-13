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
#include <linux/clk.h>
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

struct mt6755_reg {
	u16 reg;
	u16 val;
};

struct mt6755_cam_data {
	const char *name;
	u32 sensor_id;
	u32 vdd_uv;		/* VCAMD for S5K3L8, VGP3 for S5K5E8 */
	u8 index;		/* 0 = rear, 1 = front */
	u8 val_bits;		/* 16 for S5K3L8, 8 for S5K5E8 */
	const struct mt6755_reg *init;
	unsigned int n_init;
	const struct mt6755_reg *mode;
	unsigned int n_mode;
	u32 width, height;	/* mode used by the capture bridge */
};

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
	struct regmap *spm;
	struct clk *mclk;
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

/* Indexed 0 = rear (S5K3L8), 1 = front (S5K5E8).  Used by the CAMSV bridge. */
static struct mt6755_cam *mt6755_cams[2];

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
	if (cam->mclk_enabled) {
		clk_disable_unprepare(cam->mclk);
		cam->mclk_enabled = false;
	}
}

static int mt6755_cam_power_on(struct mt6755_cam *cam)
{
	int ret;

	/* ISP MTCMOS + MCLK first, then VCAMA -> VCAMD -> VCAMIO. */
	ret = mt6755_isp_power_on(cam);
	if (ret)
		return ret;
	ret = clk_prepare_enable(cam->mclk);
	if (ret)
		return ret;
	cam->mclk_enabled = true;
	usleep_range(T_MCLK_TO_VCAMA_US, T_MCLK_TO_VCAMA_US + 200);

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

	cam->spm = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "mediatek,spm");
	if (IS_ERR(cam->spm))
		return dev_err_probe(dev, PTR_ERR(cam->spm),
				     "no spm syscon\n");

	cam->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(cam->mclk))
		return dev_err_probe(dev, PTR_ERR(cam->mclk),
				     "no mclk\n");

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

	{
		struct regmap_config cfg = s5k3l8_regmap_config;

		cfg.val_bits = data->val_bits;
		cam->regmap = devm_regmap_init_i2c(client, &cfg);
	}
	if (IS_ERR(cam->regmap))
		return dev_err_probe(dev, PTR_ERR(cam->regmap),
				     "failed to init regmap\n");
	mt6755_cams[data->index] = cam;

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
	dev_info(dev, "%s mclk rate = %lu Hz\n",
		 cam->data->name, clk_get_rate(cam->mclk));

	if (cam->data->val_bits == 16) {
		ret = regmap_read(cam->regmap, SENSOR_REG_ID_HI, &id);
		if (ret) {
			dev_err(dev, "%s: I2C read 0x0000 failed: %d (no ACK?)\n",
				cam->data->name, ret);
			goto out_power_off;
		}
	} else {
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
	}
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

	if (cam->data->index < ARRAY_SIZE(mt6755_cams) &&
	    mt6755_cams[cam->data->index] == cam)
		mt6755_cams[cam->data->index] = NULL;
	mt6755_cam_power_off(cam);
}

static int mt6755_cam_write_table(struct mt6755_cam *cam,
				  const struct mt6755_reg *table,
				  unsigned int count)
{
	unsigned int i;
	int ret;

	for (i = 0; i < count; i++) {
		if (table[i].reg == 0xffff) {
			msleep(table[i].val);
			continue;
		}
		ret = regmap_write(cam->regmap, table[i].reg, table[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

/* Called by the CAMSV bridge (drivers/media/platform/mediatek). */
int mt6755_cam_power_on_idx(int idx)
{
	if (idx < 0 || idx >= ARRAY_SIZE(mt6755_cams) || !mt6755_cams[idx])
		return -ENODEV;
	return mt6755_cam_power_on(mt6755_cams[idx]);
}
EXPORT_SYMBOL_GPL(mt6755_cam_power_on_idx);

void mt6755_cam_power_off_idx(int idx)
{
	if (idx >= 0 && idx < ARRAY_SIZE(mt6755_cams) && mt6755_cams[idx])
		mt6755_cam_power_off(mt6755_cams[idx]);
}
EXPORT_SYMBOL_GPL(mt6755_cam_power_off_idx);

int mt6755_cam_stream_on_idx(int idx)
{
	struct mt6755_cam *cam;
	int ret;

	if (idx < 0 || idx >= ARRAY_SIZE(mt6755_cams) || !mt6755_cams[idx])
		return -ENODEV;
	cam = mt6755_cams[idx];
	if (!cam->data->mode)
		return -EOPNOTSUPP;

	ret = mt6755_cam_write_table(cam, cam->data->init,
				     cam->data->n_init);
	if (ret)
		return ret;
	ret = mt6755_cam_write_table(cam, cam->data->mode,
				     cam->data->n_mode);
	if (ret)
		return ret;
	/*
	 * S5K3L8 needs an explicit stream-on after its mode table.
	 * The S5K5E8 preview table already ends with 0x0100=1 followed by
	 * the vendor 0x3C0D/0x3C22 MIPI-PLL sequence; writing 0x0100
	 * again here restarts the sensor without that sequence.
	 */
	if (cam->data->val_bits == 16) {
		ret = regmap_write(cam->regmap, 0x0601, 0x0080);
		if (ret)
			return ret;
		return regmap_write(cam->regmap, 0x0100, 0x0001);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(mt6755_cam_stream_on_idx);

int mt6755_cam_stream_off_idx(int idx)
{
	struct mt6755_cam *cam;

	if (idx < 0 || idx >= ARRAY_SIZE(mt6755_cams) || !mt6755_cams[idx])
		return -ENODEV;
	cam = mt6755_cams[idx];
	return regmap_write(cam->regmap, 0x0100, 0x0000);
}
EXPORT_SYMBOL_GPL(mt6755_cam_stream_off_idx);

int mt6755_cam_mode_idx(int idx, u32 *width, u32 *height)
{
	if (idx < 0 || idx >= ARRAY_SIZE(mt6755_cams) || !mt6755_cams[idx])
		return -ENODEV;
	*width = mt6755_cams[idx]->data->width;
	*height = mt6755_cams[idx]->data->height;
	return 0;
}
EXPORT_SYMBOL_GPL(mt6755_cam_mode_idx);

/*
 * S5K3L8 1280x720 mode (4-lane, link 562 MHz), from the mainline
 * msm8953 S5K3L8 tables.  This is small enough for the MT6755 CAMSV
 * IMGO engine (max 3264 pixels wide) and is used only for bring-up.
 */
static const struct mt6755_reg s5k3l8_init[] = {
	{ 0xfcfc, 0x4000 }, { 0x6028, 0x2000 }, { 0x0100, 0x0000 },
	{ 0x0344, 0x0008 }, { 0x0348, 0x1077 },
	{ 0x0380, 0x0001 }, { 0x0382, 0x0001 }, { 0x0384, 0x0001 },
	{ 0x0136, 0x1800 }, { 0x0300, 0x0005 }, { 0x0302, 0x0001 },
	{ 0x0304, 0x0006 }, { 0x030c, 0x0006 },
	{ 0x0200, 0x00c6 }, { 0x0204, 0x0020 },
	{ 0x0114, 0x0100 }, { 0x3052, 0x0000 },
};

static const struct mt6755_reg s5k3l8_mode_720p[] = {
	{ 0x6028, 0x4000 }, { 0x0100, 0x0000 }, { 0x6028, 0x2000 },
	{ 0x602a, 0x0f74 }, { 0x6f12, 0x0040 }, { 0x6f12, 0x0040 },
	{ 0x6028, 0x4000 }, { 0x0344, 0x00c0 }, { 0x0346, 0x01e8 },
	{ 0x0348, 0x0fbf }, { 0x034a, 0x0a57 }, { 0x034c, 0x0500 },
	{ 0x034e, 0x02d0 }, { 0x0900, 0x0113 },
	{ 0x0380, 0x0001 }, { 0x0382, 0x0001 }, { 0x0384, 0x0001 },
	{ 0x0386, 0x0005 }, { 0x0400, 0x0001 }, { 0x0404, 0x0030 },
	{ 0x0114, 0x0100 }, { 0x0110, 0x0002 }, { 0x0136, 0x1800 },
	{ 0x0304, 0x0006 }, { 0x0306, 0x00b1 }, { 0x0302, 0x0001 },
	{ 0x0300, 0x0005 }, { 0x030c, 0x0006 }, { 0x030e, 0x0119 },
	{ 0x030a, 0x0001 }, { 0x0308, 0x0008 },
	{ 0x0342, 0x16b0 }, { 0x0340, 0x032c },
	{ 0x0202, 0x0200 }, { 0x0200, 0x00c6 },
	{ 0x0b04, 0x0101 }, { 0x0b08, 0x0000 }, { 0x0b00, 0x0007 },
	{ 0x316a, 0x00a0 }, { 0x6028, 0x4000 }, { 0x30c0, 0x0300 },
};

static const struct mt6755_cam_data mt6755_s5k3l8_data = {
	.name = "S5K3L8",
	.sensor_id = S5K3L8_ID,
	.vdd_uv = 1200000,
	.index = 0,
	.val_bits = 16,
	.init = s5k3l8_init,
	.n_init = ARRAY_SIZE(s5k3l8_init),
	.mode = s5k3l8_mode_720p,
	.n_mode = ARRAY_SIZE(s5k3l8_mode_720p),
	.width = 1280,
	.height = 720,
};

/*
 * S5K5E8YX 1296x972 preview (2-lane, 836 Mbps/lane), from the vendor
 * s5k5e8yxmipiraw_Sensor.c preview_setting().  Register 0xffff is a
 * delay in milliseconds for the table writer.
 */
/*
 * S5K5E8YX sensor_init(): the vendor imgsensor driver always runs this
 * before preview_setting().  Without it the sensor answers I2C and enters
 * streaming, but never produces valid MIPI data.
 */
static const struct mt6755_reg s5k5e8_init[] = {
	{ 0x0100, 0x00 },
	{ 0x3906, 0x7e }, { 0x3c01, 0x0f }, { 0x3c14, 0x00 },
	{ 0x3235, 0x08 }, { 0x3063, 0x2e }, { 0x307a, 0x10 },
	{ 0x307b, 0x0e }, { 0x3079, 0x20 }, { 0x3070, 0x05 },
	{ 0x3067, 0x06 }, { 0x3071, 0x62 }, { 0x3203, 0x43 },
	{ 0x3205, 0x43 }, { 0x320b, 0x42 }, { 0x3007, 0x00 },
	{ 0x3008, 0x14 }, { 0x3020, 0x58 }, { 0x300d, 0x34 },
	{ 0x300e, 0x17 }, { 0x3021, 0x02 }, { 0x3010, 0x59 },
	{ 0x3002, 0x01 }, { 0x3005, 0x01 }, { 0x3008, 0x04 },
	{ 0x300f, 0x70 }, { 0x3010, 0x69 }, { 0x3017, 0x10 },
	{ 0x3019, 0x19 }, { 0x300c, 0x62 }, { 0x3064, 0x10 },
	{ 0x3c08, 0x0e }, { 0x3c09, 0x10 }, { 0x3c31, 0x0d },
	{ 0x3c32, 0xac }, { 0x323b, 0x02 }, { 0x3303, 0x02 },
	{ 0x3400, 0x01 },
};

static const struct mt6755_reg s5k5e8_preview[] = {
	{ 0x0100, 0x00 }, { 0xffff, 33 },
	{ 0x0136, 0x18 }, { 0x0137, 0x00 },
	{ 0x0305, 0x06 }, { 0x0306, 0x18 }, { 0x0307, 0xa8 },
	{ 0x0308, 0x34 }, { 0x0309, 0x42 },
	{ 0x3c1f, 0x00 }, { 0x3c17, 0x00 }, { 0x3c0b, 0x04 },
	{ 0x3c1c, 0x47 }, { 0x3c1d, 0x15 }, { 0x3c14, 0x04 },
	{ 0x3c16, 0x00 },
	{ 0x0820, 0x03 }, { 0x0821, 0x44 },
	{ 0x0114, 0x01 },	/* 2-lane CSI */
	{ 0x0344, 0x00 }, { 0x0345, 0x08 },
	{ 0x0346, 0x00 }, { 0x0347, 0x08 },
	{ 0x0348, 0x0a }, { 0x0349, 0x27 },
	{ 0x034a, 0x07 }, { 0x034b, 0x9f },
	{ 0x034c, 0x05 }, { 0x034d, 0x10 },	/* 1296 */
	{ 0x034e, 0x03 }, { 0x034f, 0xcc },	/* 972 */
	{ 0x0900, 0x01 }, { 0x0901, 0x22 },
	{ 0x0381, 0x01 }, { 0x0383, 0x01 },
	{ 0x0385, 0x01 }, { 0x0387, 0x03 },
	{ 0x0340, 0x04 }, { 0x0341, 0x26 },
	{ 0x0342, 0x14 }, { 0x0343, 0x50 },
	{ 0x0200, 0x00 }, { 0x0201, 0x00 },
	{ 0x0202, 0x03 }, { 0x0203, 0xde },
	{ 0x3303, 0x02 },
	{ 0x3c0d, 0x04 }, { 0x0100, 0x01 },
	{ 0x3c22, 0x00 }, { 0x3c22, 0x00 }, { 0x3c0d, 0x00 },
};

/* S5K5E8YX full-res 2592x1944, 2-lane, 836 Mbps (vendor 24 fps PIP). */
static const struct mt6755_reg s5k5e8_full[] = {
	{ 0x0100, 0x00 }, { 0xffff, 33 },
	{ 0x0136, 0x18 }, { 0x0137, 0x00 },
	{ 0x0305, 0x06 }, { 0x0306, 0x18 }, { 0x0307, 0xa8 },
	{ 0x0308, 0x34 }, { 0x0309, 0x42 },
	{ 0x3c1f, 0x00 }, { 0x3c17, 0x00 }, { 0x3c0b, 0x04 },
	{ 0x3c1c, 0x47 }, { 0x3c1d, 0x15 }, { 0x3c14, 0x04 },
	{ 0x3c16, 0x00 },
	{ 0x0820, 0x03 }, { 0x0821, 0x44 },
	{ 0x0114, 0x01 },
	{ 0x0344, 0x00 }, { 0x0345, 0x08 },
	{ 0x0346, 0x00 }, { 0x0347, 0x08 },
	{ 0x0348, 0x0a }, { 0x0349, 0x27 },
	{ 0x034a, 0x07 }, { 0x034b, 0x9f },
	{ 0x034c, 0x0a }, { 0x034d, 0x20 },
	{ 0x034e, 0x07 }, { 0x034f, 0x98 },
	{ 0x0900, 0x00 }, { 0x0901, 0x00 },
	{ 0x0381, 0x01 }, { 0x0383, 0x01 },
	{ 0x0385, 0x01 }, { 0x0387, 0x01 },
	{ 0x0340, 0x17 }, { 0x0341, 0x00 },
	{ 0x0342, 0x0b }, { 0x0343, 0x28 },
	{ 0x0200, 0x00 }, { 0x0201, 0x00 },
	{ 0x0202, 0x03 }, { 0x0203, 0xde },
	{ 0x3303, 0x02 },
	{ 0x3c0d, 0x04 }, { 0x0100, 0x01 },
	{ 0x3c22, 0x00 }, { 0x3c22, 0x00 }, { 0x3c0d, 0x00 },
};

static const struct mt6755_cam_data mt6755_s5k5e8_data = {
	.name = "S5K5E8",
	.sensor_id = S5K5E8_ID,
	.vdd_uv = 1220000,
	.index = 1,
	.val_bits = 8,
	.init = s5k5e8_init,
	.n_init = ARRAY_SIZE(s5k5e8_init),
	.mode = s5k5e8_full,
	.n_mode = ARRAY_SIZE(s5k5e8_full),
	.width = 2592,
	.height = 1944,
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
