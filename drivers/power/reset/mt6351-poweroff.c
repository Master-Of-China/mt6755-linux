// SPDX-License-Identifier: GPL-2.0
/*
 * Power-off through the RTC block of the MediaTek MT6351 PMIC, over pwrap.
 * The sequence was read from the stock Meizu M5 Note kernel (rtc_bbpu_pwrdown).
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/regmap.h>

#define MT6351_RTC_BBPU		0x4000
#define MT6351_RTC_PROT		0x4036
#define MT6351_RTC_WRTGR	0x403c
#define MT6351_BBPU_PWRDOWN	0x4309	/* key 0x43 | AUTO | PWREN */
#define MT6351_PROT_UNLOCK1	0x586a
#define MT6351_PROT_UNLOCK2	0x9136
#define MT6351_BBPU_CBUSY	BIT(6)

static struct regmap *mt6351_map;

static void mt6351_write_trigger(void)
{
	unsigned int val;

	regmap_write(mt6351_map, MT6351_RTC_WRTGR, 1);
	regmap_read_poll_timeout(mt6351_map, MT6351_RTC_BBPU, val,
				 !(val & MT6351_BBPU_CBUSY), 10, 100000);
}

static void mt6351_power_off(void)
{
	int i;

	/* The vendor unlocks the RTC write interface before touching BBPU. */
	regmap_write(mt6351_map, MT6351_RTC_PROT, MT6351_PROT_UNLOCK1);
	mt6351_write_trigger();
	regmap_write(mt6351_map, MT6351_RTC_PROT, MT6351_PROT_UNLOCK2);
	mt6351_write_trigger();

	/* Leave AUTO|PWREN set: this is what lets the PMIC RTC assert PWRBB
	 * when a power-on alarm matches while the AP is off. */
	for (i = 0; i < 10; i++) {
		regmap_write(mt6351_map, MT6351_RTC_BBPU, MT6351_BBPU_PWRDOWN);
		mt6351_write_trigger();
		mdelay(100);
	}
	/* the stock kernel restarts if the PMIC did not cut the power */
	machine_restart(NULL);
}

static int mt6351_poweroff_probe(struct platform_device *pdev)
{
	mt6351_map = dev_get_regmap(pdev->dev.parent, NULL);
	if (!mt6351_map)
		return dev_err_probe(&pdev->dev, -ENODEV, "no PMIC regmap\n");

	pm_power_off = mt6351_power_off;
	dev_info(&pdev->dev, "registered power-off handler\n");
	return 0;
}

static const struct of_device_id mt6351_poweroff_of_match[] = {
	{ .compatible = "mediatek,mt6351-poweroff" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6351_poweroff_of_match);

static struct platform_driver mt6351_poweroff_driver = {
	.probe = mt6351_poweroff_probe,
	.driver = {
		.name = "mt6351-poweroff",
		.of_match_table = mt6351_poweroff_of_match,
	},
};
builtin_platform_driver(mt6351_poweroff_driver);

MODULE_DESCRIPTION("MT6351 PMIC power-off handler");
MODULE_LICENSE("GPL");
