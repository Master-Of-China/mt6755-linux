// SPDX-License-Identifier: GPL-2.0
/*
 * Goodix GF516M/GFx16M fingerprint sensor (SPI) - identification driver.
 *
 * The sensor is driven through spi-gpio on this board because the SoC
 * DEVAPC blocks AP access to the hardware SPI0 controller (module 72 has
 * SEC_RW_ONLY permission in ATF's DAPC table).  The chip still speaks the
 * normal Goodix register protocol:
 *
 *   write address:  0xF0 <addr_hi> <addr_lo>       (one SPI message)
 *   read response:  0xF1 <dummy...>                (second SPI message)
 *
 * With spi-gpio the read data is sampled one bit late (mode-0 bit-bang
 * samples after the rising edge used by the sensor to launch the next
 * bit); the first real data bit therefore ends up in bit 0 of the F1 byte
 * and each following byte contains the rest of the stream.  Reconstruct
 * the byte stream with gf516m_shift_rx().
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/of_irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>

#define GF516M_SPI_WRITE	0xF0
#define GF516M_SPI_READ		0xF1
#define GF516M_REG_ID		0x8000
#define GF516M_REG_9P_VER	0x4220

struct gf516m {
	struct spi_device *spi;
	struct gpio_desc *reset;
	u8 id[10];
	u32 version;
	atomic_t irq_count;
};

static int gf516m_read(struct gf516m *g, u16 addr, u8 *out, size_t len)
{
	struct spi_transfer xfer;
	struct spi_message msg;
	u8 cmd[3] = { GF516M_SPI_WRITE, addr >> 8, addr & 0xff };
	u8 *tx, *rx;
	size_t i;
	int ret;

	spi_message_init(&msg);
	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = cmd;
	xfer.len = sizeof(cmd);
	xfer.speed_hz = g->spi->max_speed_hz;
	xfer.delay.value = 5;
	xfer.delay.unit = SPI_DELAY_UNIT_USECS;
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(g->spi, &msg);
	if (ret)
		return ret;

	tx = kzalloc(len + 1, GFP_KERNEL);
	rx = kzalloc(len + 1, GFP_KERNEL);
	if (!tx || !rx) {
		kfree(tx);
		kfree(rx);
		return -ENOMEM;
	}
	tx[0] = GF516M_SPI_READ;

	spi_message_init(&msg);
	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = tx;
	xfer.rx_buf = rx;
	xfer.len = len + 1;
	xfer.speed_hz = g->spi->max_speed_hz;
	xfer.delay.value = 5;
	xfer.delay.unit = SPI_DELAY_UNIT_USECS;
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(g->spi, &msg);
	if (!ret) {
		/*
		 * Undo the one-bit spi-gpio sampling skew: bit0 of rx[i] is
		 * data bit0 of byte i, bits 7..1 of rx[i+1] are its bits 1..7.
		 * (For i == 0 this is the bit carried from the F1 byte.)
		 */
		for (i = 0; i < len; i++)
			out[i] = ((rx[i] & 1) << 7) | (rx[i + 1] >> 1);
	}
	kfree(tx);
	kfree(rx);
	return ret;
}

static irqreturn_t gf516m_irq(int irq, void *data)
{
	struct gf516m *g = data;

	atomic_inc(&g->irq_count);
	return IRQ_HANDLED;
}

static ssize_t product_id_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct gf516m *g = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%*phN\n", (int)sizeof(g->id), g->id);
}
static DEVICE_ATTR_RO(product_id);

static ssize_t chip_version_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct gf516m *g = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%08x\n", g->version);
}
static DEVICE_ATTR_RO(chip_version);

static ssize_t irq_count_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct gf516m *g = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&g->irq_count));
}
static DEVICE_ATTR_RO(irq_count);

static struct attribute *gf516m_attrs[] = {
	&dev_attr_product_id.attr,
	&dev_attr_chip_version.attr,
	&dev_attr_irq_count.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gf516m);

static int gf516m_probe(struct spi_device *spi)
{
	struct gf516m *g;
	u8 ver[4] = {0};
	int ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	if (!spi->max_speed_hz || spi->max_speed_hz > 100000)
		spi->max_speed_hz = 100000;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "spi_setup failed\n");

	g = devm_kzalloc(&spi->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->spi = spi;
	spi_set_drvdata(spi, g);

	g->reset = devm_gpiod_get_optional(&spi->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(g->reset))
		return dev_err_probe(&spi->dev, PTR_ERR(g->reset),
				     "failed to get reset GPIO\n");
	if (g->reset) {
		/* Reset pulse: low 5 ms, then high; wait for MCU boot. */
		gpiod_set_value_cansleep(g->reset, 0);
		mdelay(5);
		gpiod_set_value_cansleep(g->reset, 1);
		msleep(80);
	}

	ret = gf516m_read(g, GF516M_REG_ID, g->id, sizeof(g->id));
	if (ret)
		return dev_err_probe(&spi->dev, ret, "failed to read chip ID\n");
	if (strncmp((char *)g->id, "GFx16M", 6) &&
	    strncmp((char *)g->id, "GFx18M", 6)) {
		dev_err(&spi->dev, "unexpected Goodix ID: %*phN\n",
			(int)sizeof(g->id), g->id);
		return -ENODEV;
	}

	ret = gf516m_read(g, GF516M_REG_9P_VER, ver, sizeof(ver));
	if (!ret)
		g->version = ver[0] | (ver[1] << 8) | (ver[2] << 16) |
			     ((u32)ver[3] << 24);

	{
		int irq = of_irq_get(spi->dev.of_node, 0);

		if (irq > 0) {
			ret = devm_request_irq(&spi->dev, irq, gf516m_irq,
					       IRQF_TRIGGER_RISING,
					       dev_name(&spi->dev), g);
			if (ret)
				dev_warn(&spi->dev, "failed to request IRQ %d: %d\n",
					 irq, ret);
		}
	}

	dev_info(&spi->dev,
		 "Goodix GF516M detected: product %*phN, 9P version 0x%08x\n",
		 (int)sizeof(g->id), g->id, g->version);
	return 0;
}

static void gf516m_remove(struct spi_device *spi)
{
}

static const struct of_device_id gf516m_of_match[] = {
	{ .compatible = "goodix,gf516m" },
	{ }
};
MODULE_DEVICE_TABLE(of, gf516m_of_match);

static const struct spi_device_id gf516m_spi_ids[] = {
	{ "gf516m", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, gf516m_spi_ids);

static struct spi_driver gf516m_driver = {
	.driver = {
		.name = "gf516m",
		.of_match_table = gf516m_of_match,
		.dev_groups = gf516m_groups,
	},
	.probe = gf516m_probe,
	.remove = gf516m_remove,
	.id_table = gf516m_spi_ids,
};
module_spi_driver(gf516m_driver);

MODULE_DESCRIPTION("Goodix GF516M/GFx16M fingerprint sensor identification");
MODULE_LICENSE("GPL");
