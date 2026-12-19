// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Lite-On LTR-579ALS ambient light and proximity sensor.
 *
 * Register map and conversion follow the LTR-578ALS-02/LTR-579ALS family
 * datasheet: 3-byte ALS result (0x0d..0x0f), 11-bit PS result (0x08..0x09),
 * lux = 0.8 * ALS_DATA / (GAIN * INT).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <linux/iio/iio.h>

#define LTR579_DRV_NAME		"ltr579"

#define LTR579_REG_MAIN_CTRL	0x00
#define LTR579_REG_PS_LED	0x01
#define LTR579_REG_PS_PULSES	0x02
#define LTR579_REG_PS_MEAS_RATE	0x03
#define LTR579_REG_ALS_MEAS_RATE	0x04
#define LTR579_REG_ALS_GAIN	0x05
#define LTR579_REG_PART_ID	0x06
#define LTR579_REG_MAIN_STATUS	0x07
#define LTR579_REG_PS_DATA_0	0x08
#define LTR579_REG_PS_DATA_1	0x09
#define LTR579_REG_ALS_DATA_0	0x0d
#define LTR579_REG_PS_THRES_UP_0	0x1b
#define LTR579_REG_PS_THRES_UP_1	0x1c
#define LTR579_REG_PS_THRES_LOW_0	0x1d
#define LTR579_REG_PS_THRES_LOW_1	0x1e

#define LTR579_PART_NUMBER_MASK	0xf0
#define LTR579_PART_NUMBER	0xb0

#define LTR579_MAIN_CTRL_PS_EN	BIT(0)
#define LTR579_MAIN_CTRL_ALS_EN	BIT(1)

/*
 * PS: 11-bit resolution, 50 ms measurement rate, 48 pulses, 60 kHz LED at
 * 50 mA. ALS: 17-bit / 50 ms, gain x18 (INT = 0.5, GAIN = 18). These are the
 * settings the stock driver uses on this board.
 */
#define LTR579_PS_LED_VAL	0x34
#define LTR579_PS_PULSES_VAL	48
#define LTR579_PS_MEAS_RATE_VAL	0x5c
#define LTR579_ALS_MEAS_RATE_VAL	0x31
#define LTR579_ALS_GAIN_VAL	0x04

#define LTR579_ALS_GAIN		18
/*
 * Lux = 0.8 * ALS_DATA / (GAIN * INT), INT = 0.5 for 17-bit/50 ms:
 * 0.8 / (18 * 0.5) = 4 / 45.
 */
#define LTR579_LUX_NUM		4
#define LTR579_LUX_DEN		45

#define LTR579_PS_MASK		0x07ff

struct ltr579_data {
	struct i2c_client *client;
	struct mutex lock;
	u32 near_level;
};

static int ltr579_read_regs(struct ltr579_data *data, u8 reg, u8 *buf, int len)
{
	struct i2c_client *client = data->client;
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		}, {
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	return 0;
}

static int ltr579_write_reg(struct ltr579_data *data, u8 reg, u8 val)
{
	struct i2c_client *client = data->client;
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EIO;

	return 0;
}

static int ltr579_write_ps_threshold(struct ltr579_data *data, u8 reg,
				     unsigned int val)
{
	int ret;

	ret = ltr579_write_reg(data, reg, val & 0xff);
	if (ret)
		return ret;

	return ltr579_write_reg(data, reg + 1, (val >> 8) & 0x07);
}

static int ltr579_read_als_raw(struct ltr579_data *data, u32 *raw)
{
	u8 buf[3];
	int ret;

	ret = ltr579_read_regs(data, LTR579_REG_ALS_DATA_0, buf, sizeof(buf));
	if (ret)
		return ret;

	*raw = buf[0] | (buf[1] << 8) | ((buf[2] & 0x0f) << 16);
	return 0;
}

static int ltr579_read_ps_raw(struct ltr579_data *data, u32 *raw)
{
	u8 buf[2];
	int ret;

	ret = ltr579_read_regs(data, LTR579_REG_PS_DATA_0, buf, sizeof(buf));
	if (ret)
		return ret;

	*raw = (buf[0] | ((buf[1] & 0x07) << 8)) & LTR579_PS_MASK;
	return 0;
}

static ssize_t ltr579_read_near_level(struct iio_dev *indio_dev,
				      uintptr_t priv,
				      const struct iio_chan_spec *chan,
				      char *buf)
{
	struct ltr579_data *data = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info ltr579_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = ltr579_read_near_level,
	},
	{ /* sentinel */ }
};

static const struct iio_chan_spec ltr579_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index = -1,
	},
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.ext_info = ltr579_ext_info,
		.scan_index = -1,
	},
};

static int ltr579_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct ltr579_data *data = iio_priv(indio_dev);
	u32 raw;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_PROCESSED:
		if (chan->type != IIO_LIGHT)
			return -EINVAL;

		mutex_lock(&data->lock);
		ret = ltr579_read_als_raw(data, &raw);
		mutex_unlock(&data->lock);
		if (ret)
			return ret;

		/*
		 * Lux_Calc = 0.8 * ALS_DATA / (GAIN * INT); with the fixed
		 * 17-bit/50ms, gain x18 configuration this is ALS_DATA * 4/45.
		 */
		*val = DIV_ROUND_CLOSEST(raw * LTR579_LUX_NUM,
					 LTR579_LUX_DEN);
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_RAW:
		if (chan->type != IIO_PROXIMITY)
			return -EINVAL;

		mutex_lock(&data->lock);
		ret = ltr579_read_ps_raw(data, &raw);
		mutex_unlock(&data->lock);
		if (ret)
			return ret;

		*val = raw;
		return IIO_VAL_INT;

	default:
		return -EINVAL;
	}
}

static const struct iio_info ltr579_info = {
	.read_raw = ltr579_read_raw,
};

static int ltr579_chip_init(struct ltr579_data *data)
{
	u8 status;
	int ret;

	ret = ltr579_write_reg(data, LTR579_REG_PS_LED,
			       LTR579_PS_LED_VAL);
	if (ret)
		return ret;

	ret = ltr579_write_reg(data, LTR579_REG_PS_PULSES,
			       LTR579_PS_PULSES_VAL);
	if (ret)
		return ret;

	ret = ltr579_write_reg(data, LTR579_REG_PS_MEAS_RATE,
			       LTR579_PS_MEAS_RATE_VAL);
	if (ret)
		return ret;

	ret = ltr579_write_reg(data, LTR579_REG_ALS_MEAS_RATE,
			       LTR579_ALS_MEAS_RATE_VAL);
	if (ret)
		return ret;

	ret = ltr579_write_reg(data, LTR579_REG_ALS_GAIN,
			       LTR579_ALS_GAIN_VAL);
	if (ret)
		return ret;

	ret = ltr579_write_ps_threshold(data, LTR579_REG_PS_THRES_UP_0,
					data->near_level);
	if (ret)
		return ret;

	ret = ltr579_write_ps_threshold(data, LTR579_REG_PS_THRES_LOW_0,
					data->near_level / 2);
	if (ret)
		return ret;

	/* Clear any latched status flags from power-on. */
	ret = ltr579_read_regs(data, LTR579_REG_MAIN_STATUS, &status, 1);
	if (ret)
		return ret;

	ret = ltr579_write_reg(data, LTR579_REG_MAIN_CTRL,
			       LTR579_MAIN_CTRL_ALS_EN |
			       LTR579_MAIN_CTRL_PS_EN);
	if (ret)
		return ret;

	/* First ALS conversion (50 ms) and PS conversion (50 ms). */
	msleep(100);

	return 0;
}

static int ltr579_probe(struct i2c_client *client)
{
	struct ltr579_data *data;
	struct iio_dev *indio_dev;
	u8 part_id;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, indio_dev);

	ret = ltr579_read_regs(data, LTR579_REG_PART_ID, &part_id, 1);
	if (ret) {
		dev_err(&client->dev, "failed to read part id: %d\n", ret);
		return ret;
	}

	if ((part_id & LTR579_PART_NUMBER_MASK) != LTR579_PART_NUMBER) {
		dev_err(&client->dev, "unexpected part id 0x%02x\n", part_id);
		return -ENODEV;
	}

	if (device_property_read_u32(&client->dev, "proximity-near-level",
				     &data->near_level))
		data->near_level = 200;
	if (data->near_level > LTR579_PS_MASK)
		data->near_level = LTR579_PS_MASK;

	ret = ltr579_chip_init(data);
	if (ret) {
		dev_err(&client->dev, "failed to initialize sensor: %d\n",
			ret);
		return ret;
	}

	indio_dev->name = LTR579_DRV_NAME;
	indio_dev->info = &ltr579_info;
	indio_dev->channels = ltr579_channels;
	indio_dev->num_channels = ARRAY_SIZE(ltr579_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_device_register(&client->dev, indio_dev);
	if (ret)
		return ret;

	dev_info(&client->dev, "LTR-579ALS ready (part id 0x%02x)\n",
		 part_id);

	return 0;
}

static const struct of_device_id ltr579_of_match[] = {
	{ .compatible = "liteon,ltr579" },
	{ }
};
MODULE_DEVICE_TABLE(of, ltr579_of_match);

static const struct i2c_device_id ltr579_id[] = {
	{ "ltr579", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ltr579_id);

static struct i2c_driver ltr579_driver = {
	.driver = {
		.name = LTR579_DRV_NAME,
		.of_match_table = ltr579_of_match,
	},
	.probe = ltr579_probe,
	.id_table = ltr579_id,
};
module_i2c_driver(ltr579_driver);

MODULE_DESCRIPTION("Lite-On LTR-579ALS ALS/PS driver");
MODULE_LICENSE("GPL");
