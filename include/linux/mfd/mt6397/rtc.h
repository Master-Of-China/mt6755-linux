/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2014-2019 MediaTek Inc.
 *
 * Author: Tianping.Fang <tianping.fang@mediatek.com>
 *        Sean Wang <sean.wang@mediatek.com>
 */

#ifndef _LINUX_MFD_MT6397_RTC_H_
#define _LINUX_MFD_MT6397_RTC_H_

#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define RTC_BBPU               0x0000
#define RTC_BBPU_CBUSY         BIT(6)
#define RTC_BBPU_KEY            (0x43 << 8)

/* MT6351 power-on alarm registers (the RTC block is at PMIC offset 0x4000) */
#define RTC_PDN1                0x002c
#define RTC_PDN1_PWRON_TIME     BIT(7)
#define RTC_PDN2_PWRON_LOGO     BIT(15)
#define RTC_PDN2_PWRON_MTH_MASK 0x000f
#define RTC_PDN2_PWRON_YEA_MASK 0x7f00
#define RTC_PDN2_PWRON_YEA_SHIFT 8

#define RTC_SPAR0              0x0030
#define RTC_SPAR0_PWRON_SEC_MASK 0x003f
#define RTC_SPAR1              0x0032
#define RTC_SPAR1_PWRON_MIN_MASK 0x003f
#define RTC_SPAR1_PWRON_HOU_MASK 0x07c0
#define RTC_SPAR1_PWRON_HOU_SHIFT 6
#define RTC_SPAR1_PWRON_DOM_MASK 0xf800
#define RTC_SPAR1_PWRON_DOM_SHIFT 11

#define RTC_PROT               0x0036
#define RTC_PROT_UNLOCK1       0x586a
#define RTC_PROT_UNLOCK2       0x9136

#define RTC_WRTGR_MT6358       0x003a
#define RTC_WRTGR_MT6397       0x003c
#define RTC_WRTGR_MT6323       RTC_WRTGR_MT6397

#define RTC_IRQ_STA            0x0002
#define RTC_IRQ_STA_AL         BIT(0)
#define RTC_IRQ_STA_LP         BIT(3)

#define RTC_IRQ_EN             0x0004
#define RTC_IRQ_EN_AL          BIT(0)
#define RTC_IRQ_EN_ONESHOT     BIT(2)
#define RTC_IRQ_EN_LP          BIT(3)
#define RTC_IRQ_EN_ONESHOT_AL  (RTC_IRQ_EN_ONESHOT | RTC_IRQ_EN_AL)

#define RTC_AL_MASK            0x0008
#define RTC_AL_MASK_DOW                BIT(4)

#define RTC_TC_SEC             0x000a
#define RTC_TC_MTH_MASK        0x000f
/* Min, Hour, Dom... register offset to RTC_TC_SEC */
#define RTC_OFFSET_SEC         0
#define RTC_OFFSET_MIN         1
#define RTC_OFFSET_HOUR                2
#define RTC_OFFSET_DOM         3
#define RTC_OFFSET_DOW         4
#define RTC_OFFSET_MTH         5
#define RTC_OFFSET_YEAR                6
#define RTC_OFFSET_COUNT       7

#define RTC_AL_SEC             0x0018
/* The AL registers are 16-bit and stride 2 from RTC_AL_SEC */
#define RTC_AL_MIN             (RTC_AL_SEC + 2)
#define RTC_AL_HOU             (RTC_AL_SEC + 4)
#define RTC_AL_DOM             (RTC_AL_SEC + 6)
#define RTC_AL_DOW             (RTC_AL_SEC + 8)
#define RTC_AL_MTH             (RTC_AL_SEC + 10)
#define RTC_AL_YEA             (RTC_AL_SEC + 12)

#define RTC_AL_SEC_MASK        0x003f
#define RTC_AL_MIN_MASK        0x003f
#define RTC_AL_HOU_MASK        0x001f
#define RTC_AL_DOM_MASK        0x001f
#define RTC_AL_DOW_MASK        0x0007
#define RTC_AL_MTH_MASK        0x000f
#define RTC_AL_YEA_MASK        0x007f

#define RTC_PDN2               0x002e
#define RTC_PDN2_PWRON_ALARM   BIT(4)

#define RTC_MIN_YEAR           1968
#define RTC_BASE_YEAR          1900
#define RTC_NUM_YEARS          128
#define RTC_MIN_YEAR_OFFSET    (RTC_MIN_YEAR - RTC_BASE_YEAR)

#define MTK_RTC_POLL_DELAY_US  10
#define MTK_RTC_POLL_TIMEOUT   (jiffies_to_usecs(HZ))

struct mtk_rtc_data {
	u32                     wrtgr;
};

struct mt6397_rtc {
	struct rtc_device       *rtc_dev;

	/* Protect register access from multiple tasks */
	struct mutex            lock;
	struct regmap           *regmap;
	int                     irq;
	u32                     addr_base;
	const struct mtk_rtc_data *data;
	/* Captured at probe: set when the bootloader started us via RTC alarm */
	bool                    booted_by_alarm;
};

#endif /* _LINUX_MFD_MT6397_RTC_H_ */
