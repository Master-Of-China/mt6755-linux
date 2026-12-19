// SPDX-License-Identifier: GPL-2.0
/*
 * Silergy SY7806 dual-channel flash/torch LED driver.
 *
 * The Meizu M5 Note has a dual-LED camera flash driven by an SY7806 at
 * I2C address 0x63 on I2C1.  A hardware-enable GPIO (active high) powers
 * the chip up and makes it accessible on I2C; the FLEN pin triggers flash
 * mode and the TX pin enables torch mode.  Register map and the current
 * DAC limits are taken from the stock MT6755 flashlight driver
 * (strobe_main_sid1_part2.c).
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/led-class-flash.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define SY7806_REG_ENABLE		0x01
#define SY7806_REG_FLASH_LED1		0x04
#define SY7806_REG_TORCH_LED1		0x06
#define SY7806_REG_FLASH_LED2		0x03
#define SY7806_REG_TORCH_LED2		0x05
#define SY7806_REG_TIMING		0x08
#define SY7806_REG_DEVICE_ID		0x0c

#define SY7806_ENABLE_BIT		BIT(7)
#define SY7806_TORCH_MODE		0x08
#define SY7806_FLASH_MODE		0x0c
#define SY7806_FLEN_ON			0x20
#define SY7806_LED1_ON			BIT(1)
#define SY7806_LED2_ON			BIT(0)
#define SY7806_LED_BOTH_ON		(SY7806_LED1_ON | SY7806_LED2_ON)
#define SY7806_TIMING_FLASH		0x1f	/* 1 ms ramp, 0xf timeout */
#define SY7806_TIMING_TORCH_HIGH	0x0f	/* no ramp, 0xf timeout */

/*
 * Current DAC characteristics (SY7806 / AW3644-compatible):
 *   torch mode: 128 levels, 2.55 mA + code * 2.91 mA  (max 372 mA/LED)
 *   flash mode: 128 levels, 11.35 mA + code * 11.72 mA (max 1.5 A/LED)
 * The stock driver caps flash at code 67 (~797 mA/LED, ~1.6 A total) to stay
 * within the 2 A total LED limit.  Torch mode cannot reach that current on
 * its own, so high torch brightness is driven through flash mode and kept
 * alive by refreshing the Enable register before the hardware timeout.
 */
#define SY7806_TORCH_MIN_UA		2550
#define SY7806_TORCH_STEP_UA		2910
#define SY7806_TORCH_MAX_CODE		127
#define SY7806_FLASH_MIN_UA		11350
#define SY7806_FLASH_STEP_UA		11720
#define SY7806_FLASH_MAX_CODE		67
#define SY7806_TORCH_MAX_UA		(SY7806_TORCH_MIN_UA + \
					 SY7806_TORCH_MAX_CODE * \
					 SY7806_TORCH_STEP_UA)
#define SY7806_FLASH_MAX_UA		(SY7806_FLASH_MIN_UA + \
					 SY7806_FLASH_MAX_CODE * \
					 SY7806_FLASH_STEP_UA)
/* Hardware flash timeout with TIMING=0x1f is only ~450 ms. */
#define SY7806_TORCH_REFRESH_MS		200

#define SY7806_TIMEOUT_MIN_US		10000
#define SY7806_TIMEOUT_MAX_US		1000000
#define SY7806_TIMEOUT_STEP_US		1000
#define SY7806_TIMEOUT_DEFAULT_US	300000

struct sy7806 {
	struct device *dev;
	struct i2c_client *client;
	struct mutex lock;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *strobe_gpio;
	struct gpio_desc *torch_gpio;
	struct led_classdev_flash fled;
	struct delayed_work flash_work;
	struct delayed_work torch_work;
	bool chip_enabled;
	bool flash_active;
	bool torch_on;
	bool torch_high;
	unsigned int flash_code;
	unsigned int torch_code;
	unsigned int torch_flash_code;
	unsigned long flash_deadline;
	unsigned int timeout_us;
};

static int sy7806_write(struct sy7806 *priv, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(priv->client, reg, val);

	if (ret < 0)
		dev_err(priv->dev, "I2C write 0x%02x=0x%02x failed: %d\n",
			reg, val, ret);
	return ret;
}

static int sy7806_chip_on(struct sy7806 *priv)
{
	if (priv->chip_enabled)
		return 0;

	gpiod_set_value_cansleep(priv->strobe_gpio, 0);
	gpiod_set_value_cansleep(priv->torch_gpio, 0);
	gpiod_set_value_cansleep(priv->enable_gpio, 1);
	usleep_range(1000, 2000);
	priv->chip_enabled = true;
	return 0;
}

static void sy7806_chip_off(struct sy7806 *priv)
{
	gpiod_set_value_cansleep(priv->strobe_gpio, 0);
	gpiod_set_value_cansleep(priv->torch_gpio, 0);
	if (priv->chip_enabled) {
		sy7806_write(priv, SY7806_REG_ENABLE, SY7806_ENABLE_BIT);
		priv->chip_enabled = false;
	}
	gpiod_set_value_cansleep(priv->enable_gpio, 0);
}

static int sy7806_program_flash(struct sy7806 *priv, unsigned int code)
{
	int ret;

	ret = sy7806_write(priv, SY7806_REG_TORCH_LED1, 0);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_TORCH_LED2, 0);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_FLASH_LED1, code);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_FLASH_LED2, code);
	if (ret)
		return ret;
	return sy7806_write(priv, SY7806_REG_ENABLE,
			    SY7806_ENABLE_BIT | SY7806_FLASH_MODE |
			    SY7806_FLEN_ON | SY7806_LED_BOTH_ON);
}

static int sy7806_program_torch(struct sy7806 *priv, unsigned int code)
{
	int ret;

	ret = sy7806_write(priv, SY7806_REG_FLASH_LED1, 0);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_FLASH_LED2, 0);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_TORCH_LED1, code);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_TORCH_LED2, code);
	if (ret)
		return ret;
	ret = sy7806_write(priv, SY7806_REG_ENABLE,
			   SY7806_ENABLE_BIT | SY7806_TORCH_MODE |
			   SY7806_LED_BOTH_ON);
	if (ret)
		return ret;
	return 0;
}

static int sy7806_update(struct sy7806 *priv)
{
	int ret;

	if (!priv->flash_active && !priv->torch_on) {
		sy7806_chip_off(priv);
		return 0;
	}

	ret = sy7806_chip_on(priv);
	if (ret)
		return ret;

	/* Make sure both hardware trigger pins start inactive. */
	gpiod_set_value_cansleep(priv->strobe_gpio, 0);
	gpiod_set_value_cansleep(priv->torch_gpio, 0);

	ret = sy7806_write(priv, SY7806_REG_TIMING,
			   priv->torch_high && !priv->flash_active ?
			   SY7806_TIMING_TORCH_HIGH : SY7806_TIMING_FLASH);
	if (ret)
		return ret;

	if (priv->flash_active) {
		ret = sy7806_program_flash(priv, priv->flash_code);
		if (ret)
			return ret;
		gpiod_set_value_cansleep(priv->strobe_gpio, 1);
	} else if (priv->torch_high) {
		ret = sy7806_program_flash(priv, priv->torch_flash_code);
		if (ret)
			return ret;
		gpiod_set_value_cansleep(priv->strobe_gpio, 1);
		schedule_delayed_work(&priv->torch_work,
			msecs_to_jiffies(SY7806_TORCH_REFRESH_MS));
	} else {
		ret = sy7806_program_torch(priv, priv->torch_code);
		if (ret)
			return ret;
		gpiod_set_value_cansleep(priv->torch_gpio, 1);
	}

	return 0;
}

static void sy7806_torch_work(struct work_struct *work)
{
	struct sy7806 *priv = container_of(to_delayed_work(work),
					   struct sy7806, torch_work);

	mutex_lock(&priv->lock);
	if (priv->chip_enabled && priv->torch_on && priv->torch_high &&
	    !priv->flash_active) {
		/* Hardware flash timeout is ~437 ms (TIMING low nibble 0xf).
		 * Changing the Timing register restarts the timeout counter
		 * without dropping flash mode, so toggle the low nibble to
		 * 0 and back to 0xf: the LED stays on without flicker. */
		sy7806_write(priv, SY7806_REG_TIMING, 0x00);
		sy7806_write(priv, SY7806_REG_TIMING,
			     SY7806_TIMING_TORCH_HIGH);
		if (priv->torch_on && priv->torch_high && !priv->flash_active)
			schedule_delayed_work(&priv->torch_work,
				msecs_to_jiffies(SY7806_TORCH_REFRESH_MS));
	}
	mutex_unlock(&priv->lock);
}

static void sy7806_flash_work(struct work_struct *work)
{
	struct sy7806 *priv = container_of(to_delayed_work(work),
					   struct sy7806, flash_work);
	unsigned long remaining;

	mutex_lock(&priv->lock);
	if (!priv->flash_active)
		goto unlock;

	if (time_after_eq(jiffies, priv->flash_deadline)) {
		priv->flash_active = false;
		sy7806_update(priv);
	} else {
		remaining = priv->flash_deadline - jiffies;
		schedule_delayed_work(&priv->flash_work, remaining);
	}
unlock:
	mutex_unlock(&priv->lock);
}

static int sy7806_torch_brightness_set(struct led_classdev *lcdev,
				       enum led_brightness level)
{
	struct sy7806 *priv = container_of(lcdev, struct sy7806,
					   fled.led_cdev);
	u64 span = SY7806_FLASH_MAX_UA - SY7806_TORCH_MIN_UA;
	unsigned int target, code;
	int ret;

	mutex_lock(&priv->lock);
	if (!level) {
		priv->torch_on = false;
		priv->torch_high = false;
		priv->torch_code = 0;
		priv->torch_flash_code = 0;
	} else {
		target = SY7806_TORCH_MIN_UA +
			 div_u64((u64)(level - 1) * span,
				 lcdev->max_brightness - 1);
		priv->torch_on = true;
		if (target <= SY7806_TORCH_MAX_UA) {
			code = DIV_ROUND_CLOSEST(target -
						SY7806_TORCH_MIN_UA,
						SY7806_TORCH_STEP_UA);
			priv->torch_high = false;
			priv->torch_code = clamp_val(code, 0,
						     SY7806_TORCH_MAX_CODE);
			priv->torch_flash_code = 0;
		} else {
			code = DIV_ROUND_CLOSEST(target -
						SY7806_FLASH_MIN_UA,
						SY7806_FLASH_STEP_UA);
			priv->torch_high = true;
			priv->torch_code = 0;
			priv->torch_flash_code = clamp_val(code, 1,
							SY7806_FLASH_MAX_CODE);
		}
	}
	ret = sy7806_update(priv);
	mutex_unlock(&priv->lock);

	return ret;
}

static int sy7806_flash_brightness_set(struct led_classdev_flash *fled,
				       u32 brightness)
{
	struct sy7806 *priv = container_of(fled, struct sy7806, fled);
	int ret = 0;

	mutex_lock(&priv->lock);
	priv->flash_code = clamp_val(brightness, 1, SY7806_FLASH_MAX_CODE);
	if (priv->flash_active)
		ret = sy7806_update(priv);
	mutex_unlock(&priv->lock);

	return ret;
}

static int sy7806_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct sy7806 *priv = container_of(fled, struct sy7806, fled);
	unsigned long delay;
	int ret = 0;

	cancel_delayed_work_sync(&priv->flash_work);

	mutex_lock(&priv->lock);
	if (state) {
		priv->flash_active = true;
		priv->flash_deadline = jiffies +
			usecs_to_jiffies(priv->timeout_us);
		ret = sy7806_update(priv);
		if (!ret) {
			delay = priv->flash_deadline - jiffies;
			schedule_delayed_work(&priv->flash_work, delay ?: 1);
		} else {
			priv->flash_active = false;
		}
	} else {
		priv->flash_active = false;
		ret = sy7806_update(priv);
	}
	mutex_unlock(&priv->lock);

	return ret;
}

static int sy7806_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct sy7806 *priv = container_of(fled, struct sy7806, fled);

	*state = priv->flash_active;
	return 0;
}

static int sy7806_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	struct sy7806 *priv = container_of(fled, struct sy7806, fled);

	cancel_delayed_work_sync(&priv->flash_work);

	mutex_lock(&priv->lock);
	priv->timeout_us = clamp_val(timeout, SY7806_TIMEOUT_MIN_US,
				     SY7806_TIMEOUT_MAX_US);
	if (priv->flash_active) {
		priv->flash_deadline = jiffies +
			usecs_to_jiffies(priv->timeout_us);
		schedule_delayed_work(&priv->flash_work,
			priv->flash_deadline - jiffies ?: 1);
	}
	mutex_unlock(&priv->lock);

	return 0;
}

static int sy7806_fault_get(struct led_classdev_flash *fled, u32 *fault)
{
	*fault = 0;
	return 0;
}

static const struct led_flash_ops sy7806_flash_ops = {
	.flash_brightness_set = sy7806_flash_brightness_set,
	.strobe_set = sy7806_strobe_set,
	.strobe_get = sy7806_strobe_get,
	.timeout_set = sy7806_timeout_set,
	.fault_get = sy7806_fault_get,
};

static int sy7806_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sy7806 *priv;
	struct led_init_data init_data = {};
	struct led_classdev *lcdev;
	int id, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->client = client;
	mutex_init(&priv->lock);
	INIT_DELAYED_WORK(&priv->flash_work, sy7806_flash_work);
	INIT_DELAYED_WORK(&priv->torch_work, sy7806_torch_work);

	priv->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->enable_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get enable gpio\n");

	priv->strobe_gpio = devm_gpiod_get(dev, "strobe", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->strobe_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get strobe gpio\n");

	priv->torch_gpio = devm_gpiod_get(dev, "torch", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->torch_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get torch gpio\n");

	i2c_set_clientdata(client, priv);

	/* Power the chip up briefly and verify the SY7806 device ID. */
	gpiod_set_value_cansleep(priv->enable_gpio, 1);
	usleep_range(1000, 2000);
	id = i2c_smbus_read_byte_data(client, SY7806_REG_DEVICE_ID);
	if (id < 0) {
		gpiod_set_value_cansleep(priv->enable_gpio, 0);
		return dev_err_probe(dev, id,
				     "failed to read device ID on I2C\n");
	}
	dev_info(dev, "SY7806 flash LED controller, ID 0x%02x\n", id & 0x3f);
	/* Leave the chip powered down until an LED is requested. */
	sy7806_write(priv, SY7806_REG_ENABLE, SY7806_ENABLE_BIT);
	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	priv->chip_enabled = false;

	priv->flash_code = SY7806_FLASH_MAX_CODE;
	priv->timeout_us = SY7806_TIMEOUT_DEFAULT_US;

	priv->fled.ops = &sy7806_flash_ops;
	priv->fled.brightness.min = 1;
	priv->fled.brightness.max = SY7806_FLASH_MAX_CODE;
	priv->fled.brightness.step = 1;
	priv->fled.brightness.val = SY7806_FLASH_MAX_CODE;
	priv->fled.timeout.min = SY7806_TIMEOUT_MIN_US;
	priv->fled.timeout.max = SY7806_TIMEOUT_MAX_US;
	priv->fled.timeout.step = SY7806_TIMEOUT_STEP_US;
	priv->fled.timeout.val = SY7806_TIMEOUT_DEFAULT_US;

	lcdev = &priv->fled.led_cdev;
	lcdev->max_brightness = 255;
	lcdev->brightness_set_blocking = sy7806_torch_brightness_set;
	lcdev->flags |= LED_DEV_CAP_FLASH;

	init_data.fwnode = dev_fwnode(dev);
	ret = devm_led_classdev_flash_register_ext(dev, &priv->fled,
						    &init_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register flash LED\n");

	return 0;
}

static void sy7806_remove(struct i2c_client *client)
{
	struct sy7806 *priv = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&priv->flash_work);
	cancel_delayed_work_sync(&priv->torch_work);
	mutex_lock(&priv->lock);
	priv->flash_active = false;
	priv->torch_on = false;
	priv->torch_high = false;
	priv->torch_code = 0;
	priv->torch_flash_code = 0;
	sy7806_update(priv);
	mutex_unlock(&priv->lock);
}

static const struct of_device_id sy7806_of_match[] = {
	{ .compatible = "silergy,sy7806" },
	{ }
};
MODULE_DEVICE_TABLE(of, sy7806_of_match);

static const struct i2c_device_id sy7806_id[] = {
	{ "sy7806", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sy7806_id);

static struct i2c_driver sy7806_driver = {
	.driver = {
		.name = "sy7806",
		.of_match_table = sy7806_of_match,
	},
	.probe = sy7806_probe,
	.remove = sy7806_remove,
	.id_table = sy7806_id,
};
module_i2c_driver(sy7806_driver);

MODULE_DESCRIPTION("Silergy SY7806 flash/torch LED driver");
MODULE_LICENSE("GPL");
