// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for the Senodia ST480 3-axis magnetometer found in the
 * Meizu M5 Note.
 *
 * The chip uses a command-based I2C protocol rather than a plain register
 * map: a command write is followed by a separate read transaction (the stock
 * driver generates a STOP between them).  The measurement response is 7 bytes:
 *   [0] status (bit 4 set means invalid/no new data)
 *   [1..2] Y axis (big endian, positive)
 *   [3..4] X axis (big endian, negated)
 *   [5..6] Z axis (big endian, positive)
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <linux/iio/iio.h>

#define ST480_DRV_NAME		"st480"

#define ST480_DEVICE_ID		0x7c

#define ST480_CMD_READ_REG	0x50
#define ST480_CMD_WRITE_REG	0x60
#define ST480_CMD_READ_MEAS	0x4e
#define ST480_CMD_SINGLE_MEAS	0x3e

#define ST480_RETRIES		4
#define ST480_MEAS_DELAY_MS	50

struct st480_data {
	struct i2c_client *client;
	struct mutex lock;
};

/*
 * Send a command and (optionally) read the response as two independent
 * I2C transactions.  The ST480 needs a STOP between the command and the
 * response; a repeated START yields garbage.
 */
static int st480_xfer(struct st480_data *data, const u8 *tx, int txlen,
		      u8 *rx, int rxlen)
{
	struct i2c_client *client = data->client;
	struct i2c_msg msg;
	int ret;

	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = txlen;
	msg.buf = (u8 *)tx;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EIO;

	if (!rx || !rxlen)
		return 0;

	msg.addr = client->addr;
	msg.flags = I2C_M_RD;
	msg.len = rxlen;
	msg.buf = rx;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EIO;

	return 0;
}

static int st480_xfer_retry(struct st480_data *data, const u8 *tx, int txlen,
			    u8 *rx, int rxlen)
{
	int ret, i;

	for (i = 0; i < ST480_RETRIES; i++) {
		ret = st480_xfer(data, tx, txlen, rx, rxlen);
		if (!ret)
			return 0;
		msleep(1);
	}

	return ret;
}

static int st480_write_reg(struct st480_data *data, u8 reg, u8 val_hi,
			   u8 val_lo)
{
	u8 tx[4] = { ST480_CMD_WRITE_REG, val_hi, val_lo, reg };
	u8 ack;

	return st480_xfer_retry(data, tx, sizeof(tx), &ack, 1);
}

static int st480_trigger(struct st480_data *data)
{
	u8 tx = ST480_CMD_SINGLE_MEAS;
	u8 ack;

	return st480_xfer_retry(data, &tx, 1, &ack, 1);
}

static int st480_init(struct st480_data *data)
{
	u8 tx[2] = { ST480_CMD_READ_REG, 0x00 };
	u8 rx[3];
	int ret;

	ret = st480_xfer_retry(data, tx, sizeof(tx), rx, sizeof(rx));
	if (ret)
		return ret;

	if (rx[2] != ST480_DEVICE_ID) {
		dev_err(&data->client->dev,
			"unexpected device id 0x%02x (expected 0x%02x)\n",
			rx[2], ST480_DEVICE_ID);
		return -ENODEV;
	}

	/* Same register sequence as the stock driver. */
	ret = st480_write_reg(data, 0x00, 0x00, 0x7c);
	if (ret)
		return ret;

	ret = st480_write_reg(data, 0x08, 0x00, 0x00);
	if (ret)
		return ret;

	ret = st480_write_reg(data, 0x08, 0x00, 0x1c);
	if (ret)
		return ret;

	return 0;
}

static int st480_read_sample(struct st480_data *data, s16 *x, s16 *y, s16 *z)
{
	u8 tx = ST480_CMD_READ_MEAS;
	u8 buf[7];
	int ret, i;
	s32 val;

	for (i = 0; i < ST480_RETRIES; i++) {
		ret = st480_trigger(data);
		if (ret)
			return ret;

		msleep(ST480_MEAS_DELAY_MS);

		ret = st480_xfer(data, &tx, 1, buf, sizeof(buf));
		if (ret)
			return ret;

		if (!(buf[0] & 0x10))
			break;
	}

	if (buf[0] & 0x10)
		return -EAGAIN;

	/*
	 * Axis mapping matches the stock driver for this board:
	 * X = -(buf[3..4]), Y = +(buf[1..2]), Z = +(buf[5..6]).
	 */
	val = (buf[3] << 8) | buf[4];
	*x = -val;
	*y = (s16)((buf[1] << 8) | buf[2]);
	*z = (s16)((buf[5] << 8) | buf[6]);

	return 0;
}

#define ST480_CHANNEL(axis, idx) { \
	.type = IIO_MAGN, \
	.modified = 1, \
	.channel2 = IIO_MOD_##axis, \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.address = idx, \
	.scan_index = -1, \
}

static const struct iio_chan_spec st480_channels[] = {
	ST480_CHANNEL(X, 0),
	ST480_CHANNEL(Y, 1),
	ST480_CHANNEL(Z, 2),
};

static int st480_read_raw(struct iio_dev *indio_dev,
			  struct iio_chan_spec const *chan,
			  int *val, int *val2, long mask)
{
	struct st480_data *data = iio_priv(indio_dev);
	s16 x, y, z;
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = st480_read_sample(data, &x, &y, &z);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	switch (chan->address) {
	case 0:
		*val = x;
		break;
	case 1:
		*val = y;
		break;
	case 2:
		*val = z;
		break;
	default:
		return -EINVAL;
	}

	return IIO_VAL_INT;
}

static const struct iio_info st480_info = {
	.read_raw = st480_read_raw,
};

static int st480_probe(struct i2c_client *client)
{
	struct st480_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(&client->dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, indio_dev);

	ret = st480_init(data);
	if (ret) {
		dev_err(&client->dev, "failed to initialize ST480: %d\n", ret);
		return ret;
	}

	indio_dev->name = ST480_DRV_NAME;
	indio_dev->info = &st480_info;
	indio_dev->channels = st480_channels;
	indio_dev->num_channels = ARRAY_SIZE(st480_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_device_register(&client->dev, indio_dev);
	if (ret)
		return ret;

	dev_info(&client->dev, "ST480 magnetometer ready\n");

	return 0;
}

static const struct of_device_id st480_of_match[] = {
	{ .compatible = "senodia,st480" },
	{ }
};
MODULE_DEVICE_TABLE(of, st480_of_match);

static const struct i2c_device_id st480_id[] = {
	{ ST480_DRV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st480_id);

static struct i2c_driver st480_driver = {
	.driver = {
		.name = ST480_DRV_NAME,
		.of_match_table = st480_of_match,
	},
	.probe = st480_probe,
	.id_table = st480_id,
};
module_i2c_driver(st480_driver);

MODULE_DESCRIPTION("Senodia ST480 3-axis magnetometer driver");
MODULE_LICENSE("GPL");
