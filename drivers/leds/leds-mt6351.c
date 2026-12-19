// SPDX-License-Identifier: GPL-2.0
/*
 * LED driver for the MediaTek MT6351 PMIC ISINK current sinks.
 *
 * The Meizu M5 Note exposes its notification LED ("mx-led") on ISINK0.
 * The channel supports fixed PWM brightness, hardware PWM blinking (via the
 * LED class blink_set callback) and the PMIC's hardware breathing engine
 * (through the "breath" sysfs attribute).  Register offsets and bit
 * positions come from the MT6351 vendor header (upmu_hw.h).
 */
#include <linux/leds.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define MT6351_TOP_CKPDN_CON0		0x023a
#define MT6351_RG_DRV_32K_CK_PDN	BIT(3)
#define MT6351_TOP_CKSEL_CON0		0x025e
#define MT6351_ISINK_MODE_CTRL		0x0838
#define MT6351_ISINK_EN_CTRL		0x0836

#define MT6351_ISINK_FSEL_MASK		0xffff
#define MT6351_ISINK_DUTY_SHIFT		7
#define MT6351_ISINK_DUTY_MASK		GENMASK(11, 7)
#define MT6351_ISINK_STEP_SHIFT		12
#define MT6351_ISINK_STEP_MASK		GENMASK(14, 12)
#define MT6351_ISINK_MODE_MASK		0x3

/* Stock driver runs mx-led at 16 mA (step 3).  The 5-bit DIM_DUTY field
 * encodes an on-time of (value + 1)/32 of the PWM period, so 31 is 100%
 * and 15 is 50%. */
#define MT6351_ISINK_DEFAULT_STEP	3
#define MT6351_ISINK_DUTY_MAX		31
#define MT6351_ISINK_DUTY_STEPS		32

/* Default stock breathing pattern: 0.5 Hz, 16 mA, rise/fall=2,
 * on=2, off=3, duty=50%. */
#define MT6351_BREATH_FSEL		1999
#define MT6351_BREATH_DUTY		15
#define MT6351_BREATH_CON2		0x2222
#define MT6351_BREATH_CON3		0x0203
#define MT6351_BREATH_MODE		1

struct mt6351_isink_channel {
	u16 con0;
	u16 con1;
	u8 ck_pdn_bit;
	u8 ck_sel_bit;
	u8 en_bit;
	u8 chop_bit;
	u8 bias_bit;
	u8 mode_shift;
};

static const struct mt6351_isink_channel mt6351_isink_channels[] = {
	[0] = {
		.con0 = 0x0810,
		.con1 = 0x0812,
		.ck_pdn_bit = 4,
		.ck_sel_bit = 2,
		.en_bit = 0,
		.chop_bit = 4,
		.bias_bit = 8,
		.mode_shift = 14,
	},
	[1] = {
		.con0 = 0x0818,
		.con1 = 0x081a,
		.ck_pdn_bit = 5,
		.ck_sel_bit = 3,
		.en_bit = 1,
		.chop_bit = 5,
		.bias_bit = 9,
		.mode_shift = 12,
	},
};

struct mt6351_leds {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
};

enum mt6351_led_state {
	MT6351_LED_OFF,
	MT6351_LED_PWM,
	MT6351_LED_BLINK,
	MT6351_LED_BREATH,
};

struct mt6351_led {
	struct led_classdev cdev;
	struct mt6351_leds *parent;
	const struct mt6351_isink_channel *ch;
	enum mt6351_led_state state;
};

static int mt6351_led_hw_off(struct mt6351_led *led)
{
	struct mt6351_leds *leds = led->parent;
	const struct mt6351_isink_channel *ch = led->ch;
	unsigned int mask = BIT(ch->en_bit) | BIT(ch->chop_bit) |
			    BIT(ch->bias_bit);
	int ret;

	ret = regmap_update_bits(leds->regmap, MT6351_ISINK_EN_CTRL,
				 mask, 0);
	if (!ret)
		led->state = MT6351_LED_OFF;
	return ret;
}

static int mt6351_led_hw_enable(struct mt6351_led *led, bool breath)
{
	struct mt6351_leds *leds = led->parent;
	const struct mt6351_isink_channel *ch = led->ch;
	unsigned int mask = BIT(ch->en_bit) | BIT(ch->chop_bit) |
			    BIT(ch->bias_bit);
	unsigned int val = BIT(ch->en_bit);

	if (breath)
		val |= BIT(ch->chop_bit) | BIT(ch->bias_bit);

	return regmap_update_bits(leds->regmap, MT6351_ISINK_EN_CTRL,
				  mask, val);
}

static int mt6351_led_clocks_on(struct mt6351_led *led)
{
	struct mt6351_leds *leds = led->parent;
	const struct mt6351_isink_channel *ch = led->ch;
	int ret;

	ret = regmap_update_bits(leds->regmap, MT6351_TOP_CKPDN_CON0,
				 MT6351_RG_DRV_32K_CK_PDN | BIT(ch->ck_pdn_bit),
				 0);
	if (ret)
		return ret;

	return regmap_update_bits(leds->regmap, MT6351_TOP_CKSEL_CON0,
				  BIT(ch->ck_sel_bit), 0);
}

static int mt6351_led_hw_pwm(struct mt6351_led *led, unsigned int fsel,
			     unsigned int duty, enum mt6351_led_state state)
{
	struct mt6351_leds *leds = led->parent;
	const struct mt6351_isink_channel *ch = led->ch;
	int ret;

	ret = mt6351_led_clocks_on(led);
	if (ret)
		return ret;

	ret = regmap_update_bits(leds->regmap, MT6351_ISINK_MODE_CTRL,
				 MT6351_ISINK_MODE_MASK << ch->mode_shift, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(leds->regmap, ch->con0,
				 MT6351_ISINK_FSEL_MASK, fsel);
	if (ret)
		return ret;

	ret = regmap_update_bits(leds->regmap, ch->con1,
				 MT6351_ISINK_STEP_MASK | MT6351_ISINK_DUTY_MASK,
				 (MT6351_ISINK_DEFAULT_STEP <<
				  MT6351_ISINK_STEP_SHIFT) |
				 (duty << MT6351_ISINK_DUTY_SHIFT));
	if (ret)
		return ret;

	ret = mt6351_led_hw_enable(led, false);
	if (!ret)
		led->state = state;
	return ret;
}

static int mt6351_led_hw_on(struct mt6351_led *led,
			    enum led_brightness brightness)
{
	unsigned int duty;

	/* Map 1..255 onto the hardware's 32-step PWM duty. */
	duty = DIV_ROUND_UP(brightness * MT6351_ISINK_DUTY_STEPS,
			    led->cdev.max_brightness);
	duty = clamp_val(duty, 1, MT6351_ISINK_DUTY_STEPS) - 1;

	/* PWM mode, 1 kHz period, 16 mA, duty from brightness. */
	return mt6351_led_hw_pwm(led, 0, duty, MT6351_LED_PWM);
}

static int mt6351_led_hw_breath(struct mt6351_led *led)
{
	struct mt6351_leds *leds = led->parent;
	const struct mt6351_isink_channel *ch = led->ch;
	unsigned int mode = MT6351_BREATH_MODE;
	int ret;

	ret = mt6351_led_clocks_on(led);
	if (ret)
		return ret;

	ret = regmap_update_bits(leds->regmap, MT6351_ISINK_MODE_CTRL,
				 MT6351_ISINK_MODE_MASK << ch->mode_shift,
				 mode << ch->mode_shift);
	if (ret)
		return ret;

	ret = regmap_update_bits(leds->regmap, ch->con0,
				 MT6351_ISINK_FSEL_MASK, MT6351_BREATH_FSEL);
	if (ret)
		return ret;

	ret = regmap_update_bits(leds->regmap, ch->con1,
				 MT6351_ISINK_STEP_MASK | MT6351_ISINK_DUTY_MASK,
				 (MT6351_ISINK_DEFAULT_STEP <<
				  MT6351_ISINK_STEP_SHIFT) |
				 (MT6351_BREATH_DUTY <<
				  MT6351_ISINK_DUTY_SHIFT));
	if (ret)
		return ret;

	ret = regmap_write(leds->regmap, ch->con0 + 4, MT6351_BREATH_CON2);
	if (ret)
		return ret;

	ret = regmap_write(leds->regmap, ch->con0 + 6, MT6351_BREATH_CON3);
	if (ret)
		return ret;

	ret = mt6351_led_hw_enable(led, true);
	if (!ret)
		led->state = MT6351_LED_BREATH;
	return ret;
}

static int mt6351_led_brightness_set(struct led_classdev *cdev,
				     enum led_brightness brightness)
{
	struct mt6351_led *led = container_of(cdev, struct mt6351_led, cdev);
	int ret;

	mutex_lock(&led->parent->lock);
	if (brightness)
		ret = mt6351_led_hw_on(led, brightness);
	else
		ret = mt6351_led_hw_off(led);
	mutex_unlock(&led->parent->lock);

	return ret;
}

static int mt6351_led_blink_set(struct led_classdev *cdev,
				unsigned long *delay_on,
				unsigned long *delay_off)
{
	struct mt6351_led *led = container_of(cdev, struct mt6351_led, cdev);
	unsigned long period_ms, fsel;
	unsigned int duty;
	int ret;

	/* Same default as the stock/MT6323 LED class drivers: 1 Hz, 50%. */
	if (!*delay_on && !*delay_off) {
		*delay_on = 500;
		*delay_off = 500;
	}

	if (!*delay_on || !*delay_off)
		return -EINVAL;

	period_ms = *delay_on + *delay_off;
	if (!period_ms || period_ms > MT6351_ISINK_FSEL_MASK + 1)
		return -EINVAL;

	/* DIM_FSEL = period(ms) - 1 (32 kHz clock, 32 ticks per period). */
	fsel = period_ms - 1;
	duty = DIV_ROUND_CLOSEST((u64)*delay_on * MT6351_ISINK_DUTY_STEPS,
				 period_ms);
	/* Field encodes (value + 1)/32 of the period. */
	duty = clamp_val(duty, 1, MT6351_ISINK_DUTY_STEPS) - 1;

	mutex_lock(&led->parent->lock);
	ret = mt6351_led_hw_pwm(led, fsel, duty, MT6351_LED_BLINK);
	mutex_unlock(&led->parent->lock);

	return ret;
}

static ssize_t breath_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct mt6351_led *led = container_of(cdev, struct mt6351_led, cdev);
	bool enabled;

	mutex_lock(&led->parent->lock);
	enabled = led->state == MT6351_LED_BREATH;
	mutex_unlock(&led->parent->lock);

	return sysfs_emit(buf, "%d\n", enabled);
}

static ssize_t breath_store(struct device *dev,
			    struct device_attribute *attr, const char *buf,
			    size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct mt6351_led *led = container_of(cdev, struct mt6351_led, cdev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&led->parent->lock);
	if (enable) {
		ret = mt6351_led_hw_breath(led);
		if (!ret)
			cdev->brightness = LED_FULL;
	} else {
		ret = mt6351_led_hw_off(led);
		if (!ret)
			cdev->brightness = LED_OFF;
	}
	mutex_unlock(&led->parent->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(breath);

static struct attribute *mt6351_led_attrs[] = {
	&dev_attr_breath.attr,
	NULL,
};

static const struct attribute_group mt6351_led_group = {
	.attrs = mt6351_led_attrs,
};

static const struct attribute_group *mt6351_led_groups[] = {
	&mt6351_led_group,
	NULL,
};

static int mt6351_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *chip = dev_get_drvdata(dev->parent);
	struct device_node *child;
	struct mt6351_leds *leds;
	int ret = 0;

	if (!chip || !chip->regmap)
		return -ENODEV;

	leds = devm_kzalloc(dev, sizeof(*leds), GFP_KERNEL);
	if (!leds)
		return -ENOMEM;

	leds->dev = dev;
	leds->regmap = chip->regmap;
	mutex_init(&leds->lock);
	platform_set_drvdata(pdev, leds);

	for_each_available_child_of_node(dev->of_node, child) {
		struct led_init_data init_data = {};
		struct mt6351_led *led;
		u32 reg;

		if (of_property_read_u32(child, "reg", &reg)) {
			dev_err(dev, "missing reg property on %pOF\n", child);
			ret = -EINVAL;
			goto put_child;
		}

		if (reg >= ARRAY_SIZE(mt6351_isink_channels)) {
			dev_err(dev, "unsupported ISINK channel %u\n", reg);
			ret = -EINVAL;
			goto put_child;
		}

		led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
		if (!led) {
			ret = -ENOMEM;
			goto put_child;
		}

		led->parent = leds;
		led->ch = &mt6351_isink_channels[reg];
		led->cdev.max_brightness = 255;
		led->cdev.brightness_set_blocking = mt6351_led_brightness_set;
		led->cdev.blink_set = mt6351_led_blink_set;
		led->cdev.groups = mt6351_led_groups;

		mutex_lock(&leds->lock);
		mt6351_led_hw_off(led);
		mutex_unlock(&leds->lock);

		init_data.fwnode = of_fwnode_handle(child);
		ret = devm_led_classdev_register_ext(dev, &led->cdev,
						     &init_data);
		if (ret) {
			dev_err(dev, "failed to register LED %pOF: %d\n",
				child, ret);
			goto put_child;
		}
	}

	return 0;

put_child:
	of_node_put(child);
	return ret;
}

static void mt6351_led_shutdown(struct platform_device *pdev)
{
	struct mt6351_leds *leds = platform_get_drvdata(pdev);
	struct device_node *child;

	if (!leds)
		return;

	mutex_lock(&leds->lock);
	for_each_available_child_of_node(leds->dev->of_node, child) {
		const struct mt6351_isink_channel *ch;
		u32 reg;

		if (of_property_read_u32(child, "reg", &reg))
			continue;
		if (reg >= ARRAY_SIZE(mt6351_isink_channels))
			continue;
		ch = &mt6351_isink_channels[reg];
		regmap_update_bits(leds->regmap, MT6351_ISINK_EN_CTRL,
				   BIT(ch->en_bit) | BIT(ch->chop_bit) |
				   BIT(ch->bias_bit), 0);
	}
	mutex_unlock(&leds->lock);
}

static const struct platform_device_id mt6351_led_id[] = {
	{ .name = "mt6351-led" },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6351_led_id);

static struct platform_driver mt6351_led_driver = {
	.probe = mt6351_led_probe,
	.shutdown = mt6351_led_shutdown,
	.id_table = mt6351_led_id,
	.driver = {
		.name = "mt6351-led",
	},
};
module_platform_driver(mt6351_led_driver);

MODULE_DESCRIPTION("MediaTek MT6351 PMIC ISINK LED driver");
MODULE_LICENSE("GPL");
