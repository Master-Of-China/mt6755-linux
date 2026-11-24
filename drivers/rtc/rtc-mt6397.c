// SPDX-License-Identifier: GPL-2.0-only
/*
* Copyright (c) 2014-2015 MediaTek Inc.
* Author: Tianping.Fang <tianping.fang@mediatek.com>
*/

#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/sysfs.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/mod_devicetable.h>

static int mtk_rtc_write_trigger(struct mt6397_rtc *rtc)
{
	int ret;
	u32 data;

	ret = regmap_write(rtc->regmap, rtc->addr_base + rtc->data->wrtgr, 1);
	if (ret < 0)
		return ret;

	ret = regmap_read_poll_timeout(rtc->regmap,
					rtc->addr_base + RTC_BBPU, data,
					!(data & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US,
					MTK_RTC_POLL_TIMEOUT);
	if (ret < 0)
		dev_err(rtc->rtc_dev->dev.parent,
			"failed to write WRTGR: %d\n", ret);

	return ret;
}

/* The vendor RTC requires a two-key write unlock before changing the
 * power-on alarm registers.  Each key write must be latched by WRTGR. */
static int mtk_rtc_writeif_unlock(struct mt6397_rtc *rtc)
{
	int ret;

	ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_PROT,
			   RTC_PROT_UNLOCK1);
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;
	ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_PROT,
			   RTC_PROT_UNLOCK2);
	if (ret)
		return ret;

	return mtk_rtc_write_trigger(rtc);
}

/* Program the power-on alarm the same way the vendor HAL does:
 *  - the AL comparators and IRQ_EN.ONESHOT_AL make the PMIC assert PWRBB
 *    when the time matches (this also works while AP is powered off);
 *  - PDN1.PWRON_TIME plus the time saved in PDN2/SPAR0/SPAR1 let the
 *    preloader recognise BR_RTC=2 on the next boot.
 * Must be called with rtc->lock held.  hw_tm is already in HW format
 * (year since 1968, month 1..12). */
static int mtk_rtc_program_poweron_alarm(struct mt6397_rtc *rtc,
					 const struct rtc_time *hw_tm,
					 bool enable)
{
	u32 pdn1, pdn2, spar0, spar1;
	int ret;

	ret = mtk_rtc_writeif_unlock(rtc);
	if (ret)
		return ret;

	ret = regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
				 RTC_AL_SEC_MASK, hw_tm->tm_sec);
	ret |= regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_AL_MIN,
				  RTC_AL_MIN_MASK, hw_tm->tm_min);
	ret |= regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_AL_HOU,
				  RTC_AL_HOU_MASK, hw_tm->tm_hour);
	ret |= regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_AL_DOM,
				  RTC_AL_DOM_MASK, hw_tm->tm_mday);
	ret |= regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_AL_MTH,
				  RTC_AL_MTH_MASK, hw_tm->tm_mon);
	ret |= regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_AL_YEA,
				  RTC_AL_YEA_MASK, hw_tm->tm_year);
	if (ret)
		return ret;

	ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_AL_MASK,
			   RTC_AL_MASK_DOW);
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	ret = regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_IRQ_EN,
				 RTC_IRQ_EN_ONESHOT_AL,
				 enable ? RTC_IRQ_EN_ONESHOT_AL : 0);
	if (ret)
		return ret;
	ret = mtk_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2, &pdn2);
	if (ret)
		return ret;
	pdn2 &= ~(RTC_PDN2_PWRON_MTH_MASK | RTC_PDN2_PWRON_YEA_MASK |
		  RTC_PDN2_PWRON_LOGO);
	pdn2 |= (hw_tm->tm_year << RTC_PDN2_PWRON_YEA_SHIFT) |
		(hw_tm->tm_mon & RTC_PDN2_PWRON_MTH_MASK);
	/* Arming a new alarm must clear the "already fired" flag; the same
	 * register was deliberately only read (never cleared) at probe. */
	pdn2 &= ~RTC_PDN2_PWRON_ALARM;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_SPAR0, &spar0);
	if (ret)
		return ret;
	spar0 = (spar0 & ~RTC_SPAR0_PWRON_SEC_MASK) | hw_tm->tm_sec;
	spar1 = (hw_tm->tm_mday << RTC_SPAR1_PWRON_DOM_SHIFT) |
		(hw_tm->tm_hour << RTC_SPAR1_PWRON_HOU_SHIFT) |
		(hw_tm->tm_min & RTC_SPAR1_PWRON_MIN_MASK);

	ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_PDN2, pdn2);
	ret |= regmap_write(rtc->regmap, rtc->addr_base + RTC_SPAR1, spar1);
	ret |= regmap_write(rtc->regmap, rtc->addr_base + RTC_SPAR0, spar0);
	if (ret)
		return ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN1, &pdn1);
	if (ret)
		return ret;
	pdn1 &= ~RTC_PDN1_PWRON_TIME;
	if (enable)
		pdn1 |= RTC_PDN1_PWRON_TIME;
	ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_PDN1, pdn1);
	if (ret)
		return ret;

	return mtk_rtc_write_trigger(rtc);
}

static irqreturn_t mtk_rtc_irq_handler_thread(int irq, void *data)
{
	struct mt6397_rtc *rtc = data;
	u32 irqsta, irqen;
	int ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_STA, &irqsta);
	if ((ret >= 0) && (irqsta & RTC_IRQ_STA_AL)) {
		rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
		irqen = irqsta & ~RTC_IRQ_EN_AL;
		mutex_lock(&rtc->lock);
		if (regmap_write(rtc->regmap, rtc->addr_base + RTC_IRQ_EN,
				 irqen) == 0)
			mtk_rtc_write_trigger(rtc);
		mutex_unlock(&rtc->lock);

		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

static int __mtk_rtc_read_time(struct mt6397_rtc *rtc,
			       struct rtc_time *tm, int *sec)
{
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	tm->tm_sec = data[RTC_OFFSET_SEC];
	tm->tm_min = data[RTC_OFFSET_MIN];
	tm->tm_hour = data[RTC_OFFSET_HOUR];
	tm->tm_mday = data[RTC_OFFSET_DOM];
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_TC_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR];

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC, sec);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	time64_t time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int days, sec, ret;

	do {
		ret = __mtk_rtc_read_time(rtc, tm, &sec);
		if (ret < 0)
			goto exit;
	} while (sec < tm->tm_sec);

	/* HW register use 7 bits to store year data, minus
	 * RTC_MIN_YEAR_OFFSET before write year data to register, and plus
	 * RTC_MIN_YEAR_OFFSET back after read year from register
	 */
	tm->tm_year += RTC_MIN_YEAR_OFFSET;

	/* HW register start mon from one, but tm_mon start from zero. */
	tm->tm_mon--;
	time = rtc_tm_to_time64(tm);

	/* rtc_tm_to_time64 covert Gregorian date to seconds since
	 * 01-01-1970 00:00:00, and this date is Thursday.
	 */
	days = div_s64(time, 86400);
	tm->tm_wday = (days + 4) % 7;

exit:
	return ret;
}

static int mtk_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_year -= RTC_MIN_YEAR_OFFSET;
	tm->tm_mon++;

	data[RTC_OFFSET_SEC] = tm->tm_sec;
	data[RTC_OFFSET_MIN] = tm->tm_min;
	data[RTC_OFFSET_HOUR] = tm->tm_hour;
	data[RTC_OFFSET_DOM] = tm->tm_mday;
	data[RTC_OFFSET_MTH] = tm->tm_mon;
	data[RTC_OFFSET_YEAR] = tm->tm_year;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_write(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
				data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	/* Time register write to hardware after call trigger function */
	ret = mtk_rtc_write_trigger(rtc);

exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	u32 irqen, pdn2;
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_EN, &irqen);
	if (ret < 0)
		goto err_exit;
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2, &pdn2);
	if (ret < 0)
		goto err_exit;

	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto err_exit;

	alm->enabled = !!(irqen & RTC_IRQ_EN_AL);
	alm->pending = !!(pdn2 & RTC_PDN2_PWRON_ALARM);
	mutex_unlock(&rtc->lock);

	tm->tm_sec = data[RTC_OFFSET_SEC] & RTC_AL_SEC_MASK;
	tm->tm_min = data[RTC_OFFSET_MIN] & RTC_AL_MIN_MASK;
	tm->tm_hour = data[RTC_OFFSET_HOUR] & RTC_AL_HOU_MASK;
	tm->tm_mday = data[RTC_OFFSET_DOM] & RTC_AL_DOM_MASK;
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_AL_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR] & RTC_AL_YEA_MASK;

	tm->tm_year += RTC_MIN_YEAR_OFFSET;
	tm->tm_mon--;

	return 0;
err_exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_year -= RTC_MIN_YEAR_OFFSET;
	tm->tm_mon++;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	data[RTC_OFFSET_SEC] = ((data[RTC_OFFSET_SEC] & ~(RTC_AL_SEC_MASK)) |
				(tm->tm_sec & RTC_AL_SEC_MASK));
	data[RTC_OFFSET_MIN] = ((data[RTC_OFFSET_MIN] & ~(RTC_AL_MIN_MASK)) |
				(tm->tm_min & RTC_AL_MIN_MASK));
	data[RTC_OFFSET_HOUR] = ((data[RTC_OFFSET_HOUR] & ~(RTC_AL_HOU_MASK)) |
				(tm->tm_hour & RTC_AL_HOU_MASK));
	data[RTC_OFFSET_DOM] = ((data[RTC_OFFSET_DOM] & ~(RTC_AL_DOM_MASK)) |
				(tm->tm_mday & RTC_AL_DOM_MASK));
	data[RTC_OFFSET_MTH] = ((data[RTC_OFFSET_MTH] & ~(RTC_AL_MTH_MASK)) |
				(tm->tm_mon & RTC_AL_MTH_MASK));
	data[RTC_OFFSET_YEAR] = ((data[RTC_OFFSET_YEAR] & ~(RTC_AL_YEA_MASK)) |
				(tm->tm_year & RTC_AL_YEA_MASK));

	if (alm->enabled) {
		ret = regmap_bulk_write(rtc->regmap,
					rtc->addr_base + RTC_AL_SEC,
					data, RTC_OFFSET_COUNT);
		if (ret < 0)
			goto exit;
		ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_AL_MASK,
				   RTC_AL_MASK_DOW);
		if (ret < 0)
			goto exit;
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + RTC_IRQ_EN,
					 RTC_IRQ_EN_ONESHOT_AL,
					 RTC_IRQ_EN_ONESHOT_AL);
		if (ret < 0)
			goto exit;
	} else {
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + RTC_IRQ_EN,
					 RTC_IRQ_EN_ONESHOT_AL, 0);
		if (ret < 0)
			goto exit;
	}

	/* All alarm time register write to hardware after calling
	 * mtk_rtc_write_trigger. This can avoid race condition if alarm
	 * occur happen during writing alarm time register.
	 */
	ret = mtk_rtc_write_trigger(rtc);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static const struct rtc_class_ops mtk_rtc_ops = {
	.read_time  = mtk_rtc_read_time,
	.set_time   = mtk_rtc_set_time,
	.read_alarm = mtk_rtc_read_alarm,
	.set_alarm  = mtk_rtc_set_alarm,
};

/* The MT6351 cell has no alarm IRQ: its PMIC IRQ domain is disabled in
 * this tree.  Keep wall-clock time working and only drop the alarm
 * callbacks in that case. */
static const struct rtc_class_ops mtk_rtc_ops_noirq = {
	.read_time = mtk_rtc_read_time,
	.set_time  = mtk_rtc_set_time,
};

/* ---- power-on alarm (wake the phone from a powered-off state) ---- */

static ssize_t poweron_alarm_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev->parent);
	struct rtc_time tm = {};
	u32 pdn1, pdn2, spar0, spar1;
	int ret;

	mutex_lock(&rtc->lock);
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN1, &pdn1);
	ret |= regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2, &pdn2);
	ret |= regmap_read(rtc->regmap, rtc->addr_base + RTC_SPAR0, &spar0);
	ret |= regmap_read(rtc->regmap, rtc->addr_base + RTC_SPAR1, &spar1);
	mutex_unlock(&rtc->lock);
	if (ret)
		return ret;

	if (!(pdn1 & RTC_PDN1_PWRON_TIME))
		return sysfs_emit(buf, "0\n");

	tm.tm_sec  = spar0 & RTC_SPAR0_PWRON_SEC_MASK;
	tm.tm_min  = spar1 & RTC_SPAR1_PWRON_MIN_MASK;
	tm.tm_hour = (spar1 & RTC_SPAR1_PWRON_HOU_MASK) >>
		     RTC_SPAR1_PWRON_HOU_SHIFT;
	tm.tm_mday = (spar1 & RTC_SPAR1_PWRON_DOM_MASK) >>
		     RTC_SPAR1_PWRON_DOM_SHIFT;
	tm.tm_mon  = (pdn2 & RTC_PDN2_PWRON_MTH_MASK) - 1;
	tm.tm_year = ((pdn2 & RTC_PDN2_PWRON_YEA_MASK) >>
		      RTC_PDN2_PWRON_YEA_SHIFT) + RTC_MIN_YEAR_OFFSET;

	return sysfs_emit(buf, "%lld\n",
			  (long long)rtc_tm_to_time64(&tm));
}

static ssize_t poweron_alarm_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t len)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev->parent);
	struct rtc_time tm;
	unsigned long long secs;
	int ret;

	ret = kstrtoull(buf, 0, &secs);
	if (ret)
		return ret;

	rtc_time64_to_tm((time64_t)secs, &tm);
	/* Convert to the MTK hardware format: year since 1968, month 1..12 */
	tm.tm_year -= RTC_MIN_YEAR_OFFSET;
	tm.tm_mon += 1;

	mutex_lock(&rtc->lock);
	ret = mtk_rtc_program_poweron_alarm(rtc, &tm, secs != 0);
	mutex_unlock(&rtc->lock);
	if (ret)
		return ret;

	return len;
}

static DEVICE_ATTR_RW(poweron_alarm);

static ssize_t boot_alarm_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev->parent);

	return sysfs_emit(buf, "%d\n", rtc->booted_by_alarm);
}

static DEVICE_ATTR_RO(boot_alarm);

static struct attribute *mtk_rtc_attrs[] = {
	&dev_attr_poweron_alarm.attr,
	&dev_attr_boot_alarm.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mtk_rtc);

static int mtk_rtc_probe(struct platform_device *pdev)
{
	struct resource *res;
	struct mt6397_chip *mt6397_chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6397_rtc *rtc;
	int ret;

	rtc = devm_kzalloc(&pdev->dev, sizeof(struct mt6397_rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	rtc->addr_base = res->start;

	rtc->data = of_device_get_match_data(&pdev->dev);

	/* Keep the optional fallback for configurations without a PMIC IRQ
	 * domain; with the MT6351 domain enabled this returns hwirq 9. */
	rtc->irq = platform_get_irq_optional(pdev, 0);

	rtc->regmap = mt6397_chip->regmap;
	mutex_init(&rtc->lock);

	platform_set_drvdata(pdev, rtc);

	/* The bootloader sets PDN2.PWRON_ALARM when it recognised a power-on
	 * alarm.  Capture it before we ever clear that bit ourselves. */
	{
		u32 pdn2;

		if (!regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2,
				 &pdn2) && (pdn2 & RTC_PDN2_PWRON_ALARM))
			rtc->booted_by_alarm = true;
	}

	rtc->rtc_dev = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(rtc->rtc_dev))
		return PTR_ERR(rtc->rtc_dev);

	if (rtc->irq >= 0) {
		ret = devm_request_threaded_irq(&pdev->dev, rtc->irq, NULL,
						mtk_rtc_irq_handler_thread,
						IRQF_ONESHOT | IRQF_TRIGGER_HIGH,
						"mt6397-rtc", rtc);
		if (ret) {
			dev_err(&pdev->dev,
				"Failed to request alarm IRQ: %d: %d\n",
				rtc->irq, ret);
			return ret;
		}

		device_init_wakeup(&pdev->dev, 1);
	}

	rtc->rtc_dev->ops = rtc->irq >= 0 ? &mtk_rtc_ops : &mtk_rtc_ops_noirq;

	ret = devm_rtc_register_device(rtc->rtc_dev);
	if (ret)
		return ret;

	ret = devm_device_add_groups(&rtc->rtc_dev->dev, mtk_rtc_groups);
	if (ret)
		return ret;

	if (rtc->booted_by_alarm)
		dev_info(&pdev->dev, "booted by RTC power-on alarm\n");

	return 0;
}

#ifdef CONFIG_PM_SLEEP
static int mt6397_rtc_suspend(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (rtc->irq >= 0 && device_may_wakeup(dev))
		enable_irq_wake(rtc->irq);

	return 0;
}

static int mt6397_rtc_resume(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (rtc->irq >= 0 && device_may_wakeup(dev))
		disable_irq_wake(rtc->irq);

	return 0;
}
#endif

static SIMPLE_DEV_PM_OPS(mt6397_pm_ops, mt6397_rtc_suspend,
			mt6397_rtc_resume);

static const struct mtk_rtc_data mt6358_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6358,
};

static const struct mtk_rtc_data mt6397_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6397,
};

/* MT6351 uses the same RTC register map (base 0x4000, WRTGR 0x3c). */
static const struct mtk_rtc_data mt6351_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6397,
};

static const struct of_device_id mt6397_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6323-rtc", .data = &mt6397_rtc_data },
	{ .compatible = "mediatek,mt6351-rtc", .data = &mt6351_rtc_data },
	{ .compatible = "mediatek,mt6358-rtc", .data = &mt6358_rtc_data },
	{ .compatible = "mediatek,mt6397-rtc", .data = &mt6397_rtc_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_rtc_of_match);

static struct platform_driver mtk_rtc_driver = {
	.driver = {
		.name = "mt6397-rtc",
		.of_match_table = mt6397_rtc_of_match,
		.pm = &mt6397_pm_ops,
	},
	.probe	= mtk_rtc_probe,
};

module_platform_driver(mtk_rtc_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Tianping Fang <tianping.fang@mediatek.com>");
MODULE_DESCRIPTION("RTC Driver for MediaTek MT6397 PMIC");
