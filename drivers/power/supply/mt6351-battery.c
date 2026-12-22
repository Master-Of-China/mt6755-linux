// SPDX-License-Identifier: GPL-2.0
/*
 * MT6351 Battery Driver via internal AUXADC
 * Based on preloader PMIC_IMM_GetOneChannelValue()
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/of.h>
#include <linux/mod_devicetable.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/pm.h>
#include <linux/workqueue.h>

/* MT6351 AUXADC registers (from upmu_hw.h) */
#define MT6351_TOP_CKPDN_CON0          0x023A
#define MT6351_TOP_CKPDN_CON1          0x0240
#define MT6351_TOP_CKHWEN_CON0_CLR     0x0286
#define MT6351_AUXADC_CON0             0x0EA2  /* AUXADC control (CK_AON bit15) — было 0x0E00 (ошибка: это регистр результата ADC0) */
#define MT6351_AUXADC_RQST0_SET        0x0E98
#define MT6351_AUXADC_ADC23            0x0E2E  /* CH0_BY_AP (BATSNS) результат — было 0x0C2E (чужой блок, застывший мусор) */

/* Ёмкость батареи (мкАч) — у M5 Note 4000 мАч */
#define MT6351_BAT_CHARGE_FULL	((s64)charge_full_mah * 1000)	/* мкА·ч из мА·ч */

/* Field definitions */
#define MT6351_AUXADC_CK_AON_SHIFT         15
#define MT6351_RG_AUXADC_SMPS_CK_PDN_SHIFT 9
#define MT6351_RG_AUXADC_CK_PDN_SHIFT      10
#define MT6351_AUXADC_RQST_CH0             BIT(0)
#define MT6351_AUXADC_ADC_OUT_MASK         0x7FFF
#define MT6351_AUXADC_ADC_RDY_SHIFT        15
#define MT6351_POLL_INTERVAL	(10 * HZ)

/* Conversion: (raw * R_VAL * V_FULL) / 32768 — vendor: mV = raw × 3 × 1800 / 32768 (BY_AP-каналы 15-бит) */
#define VOLTAGE_FULL_RANGE  1800
#define R_VAL_TEMP_CH0      3
#define MT6351_BAT_SAMPLES 8

/* FGADC (fuel gauge): vendor-механика из battery_meter_hal.c (MT6351)
 * CON0=0x0CA4: бит10 LATCHDATA_ST (статус), старший байт = команда (0x02 READ,
 * 0x08 SW-clear); результат FG_CURRENT_OUT=CON11=0x0CBA, signed 16-bit.
 * Масштаб: UNIT_FGCURRENT=158122 -> uA = counts * 158.122 * (20 / R_FG_мОм).
 * Кросс-чеки 15.11 (мА против bq12/бюджета системы) дали R_FG ≈ 10 мОм. */
#define MT6351_FGADC_CON0          0x0CA4
#define MT6351_FGADC_CON1          0x0CA6  /* FG_CAR[34:19], bit15 = sign */
#define MT6351_FGADC_CON2          0x0CA8  /* FG_CAR[18:03] */
#define MT6351_FGADC_CON3          0x0CAA  /* FG_CAR[02:00] */
#define MT6351_FGADC_CON11         0x0CBA
#define MT6351_FG_LATCHDATA_ST     BIT(10)
#define MT6351_FG_UNIT_UA_x1000    158122ULL /* 158.122 uA на count, x1000 */
/* Vendor m681: CAR[30:14], LSB 359.86 uAh, затем /8 (OSR/выравнивание).
 * С 04.12 SOC интегрируется дельтами этого счётчика (см. mt6351_car_delta_uah). */
#define MT6351_FG_CAR_LSB_UAH_X1000 359860ULL /* 359.86 uAh */
#define MT6351_FG_CAR_OSR_DIV       8
#define MT6351_FG_OCV_REST_UA      5000      /* |I| < 5 мА -> считаем покоем */
#define MT6351_FG_OCV_REST_POLLS   3         /* покой подряд перед OCV-якорем */
/* FULL-якорь только при настоящей терминации. 150 мА было ошибкой: bq держит
 * статус Full в CV, а батарея при этом реально разряжается 140-155 мА
 * (04.12: за 10 мин -24 мА·ч при "Full" и SOC=100%). Терминация даёт |I| < 1 мА. */
#define MT6351_FG_FULL_ANCHOR_UA   20000

struct mt6351_bat {
    struct device *dev;
    struct regmap *regmap;
    struct power_supply *psy;
    struct power_supply *charger;   /* ссылка на bq25890 */
    struct mutex lock;
    bool init_done;
    int cached_mv;      /* последнее прочитанное напряжение */
    int cached_pct;
    int last_status;                /* для отслеживания изменений */
    /* кулон-счёт (SOC) */
    s64 charge_uah;     /* расчётный заряд, мкА·ч */
    int fg_ua;          /* последний ток FGADC, мкА (+ = заряд) */
    /* read-only телеметрия аппаратного CAR (для сверки с интегралом тока) */
    s32 car_raw;        /* знаковое 17-бит CAR[30:14], как у вендора */
    s64 car_uah;        /* CAR в мкА·ч по вендорскому масштабу, без SOC-влияния */
    u32 car_reg1;       /* сырые CON1/CON2/CON3 для отладки */
    u32 car_reg2;
    u32 car_reg3;
    s32 car_prev;       /* CAR на предыдущем опросе (для дельт) */
    bool car_prev_valid;
    int last_pct;
    int ui_pct;         /* отображаемый % от socd; -1 = авто (pseudo-маппинг) */
    int rest_count;     /* подряд идущие "покойные" опросы */
    int full_count;     /* подряд идущие подтверждения терминации */
    ktime_t last_ts;
    struct delayed_work poll_work;
    bool suspended;
};

/* R_FG (шунт платы) в мОм — переопределяется без пересборки */
static int fg_r_mohm = 10;
module_param(fg_r_mohm, int, 0644);
MODULE_PARM_DESC(fg_r_mohm, "FGADC sense resistor, mOhm (default 10)");

/* фактическая ёмкость банки, мА·ч — для SOC; калибруется на живой батарее */
static int charge_full_mah = 4000;
module_param(charge_full_mah, int, 0644);
MODULE_PARM_DESC(charge_full_mah, "battery full capacity, mAh (default 4000)");

/* Масштаб CAR. Вендорские конфиги m681: CAR_TUNE_VALUE=112 (R_FG=10).
 * Подтверждено полным циклом 05.12; socd тоже выставляет 112 при старте. */
static int car_tune_value = 112;
module_param(car_tune_value, int, 0644);
MODULE_PARM_DESC(car_tune_value, "CAR tune, percent (vendor m681: 112; default 112)");

/* Стоковый pseudo-маппинг показа процентов (libfgauge.so: 2..95 -> 0..100%).
 * Применяется в CAPACITY, когда userspace (socd) не задал ui_pct явно.
 * Нужен, в частности, в KPOC/initramfs, где socd не работает. */
static int pseudo1 = 2;
module_param(pseudo1, int, 0644);
MODULE_PARM_DESC(pseudo1, "display pseudo map low SOC, % (stock: 2)");
static int pseudo100 = 95;
module_param(pseudo100, int, 0644);
MODULE_PARM_DESC(pseudo100, "display pseudo map high SOC, % (stock: 95)");

/* Таблица разряда литий-ионной батареи (напряжение → процент) */
struct v2p_entry {
    int mv;
    int pct;
};

static const struct v2p_entry v2p_table[] = {
    { 4350, 100 },
    { 4280,  95 },
    { 4210,  90 },
    { 4150,  85 },
    { 4100,  80 },
    { 4050,  75 },
    { 4000,  70 },
    { 3960,  65 },
    { 3920,  60 },
    { 3885,  55 },
    { 3855,  50 },
    { 3830,  45 },
    { 3805,  40 },
    { 3785,  35 },
    { 3760,  30 },
    { 3735,  25 },
    { 3705,  20 },
    { 3660,  15 },
    { 3600,  10 },
    { 3500,   5 },
    { 3400,   0 },
};

static int mt6351_v2p(int mv)
{
    int i, n = ARRAY_SIZE(v2p_table);

    if (mv >= v2p_table[0].mv)
        return 100;
    if (mv <= v2p_table[n - 1].mv)
        return 0;

    for (i = 0; i < n - 1; i++) {
        if (mv <= v2p_table[i].mv && mv > v2p_table[i + 1].mv) {
            int dv = v2p_table[i].mv - v2p_table[i + 1].mv;
            int dp = v2p_table[i].pct - v2p_table[i + 1].pct;
            return v2p_table[i].pct -
            ((v2p_table[i].mv - mv) * dp + dv / 2) / dv;
        }
    }
    return 0;
}
/* Pseudo-маппинг дисплея как в стоковом libfgauge.so:
 * round(100*(soc-pseudo1)/(pseudo100-pseudo1)), крайние точки 0/100.
 * Если pseudo100 <= pseudo1 — маппинг выключен (линейный SOC). */
static int mt6351_pseudo_pct(int soc)
{
    int p1 = pseudo1, p100 = pseudo100, span;

    if (soc < 0)
        soc = 0;
    if (soc > 100)
        soc = 100;
    if (p100 <= p1)
        return soc;
    if (soc <= p1)
        return 0;
    if (soc >= p100)
        return 100;
    span = p100 - p1;
    return (100 * (soc - p1) + span / 2) / span;
}

/* Итоговый процент для CAPACITY: явный ui_pct от socd (сглаженный),
 * иначе авто-pseudo от линейного cached_pct (KPOC/без socd). */
static int mt6351_ui_pct(struct mt6351_bat *bat)
{
    if (bat->ui_pct >= 0 && bat->ui_pct <= 100)
        return bat->ui_pct;
    return mt6351_pseudo_pct(bat->cached_pct);
}

static int mt6351_auxadc_init(struct mt6351_bat *bat)
{
    int ret;

    if (bat->init_done)
        return 0;

    /* Enable AUXADC clock always-on */
    ret = regmap_update_bits(bat->regmap, MT6351_AUXADC_CON0,
                             BIT(MT6351_AUXADC_CK_AON_SHIFT),
                             BIT(MT6351_AUXADC_CK_AON_SHIFT));
    if (ret)
        return ret;

    /* Disable clock power-down */
    ret = regmap_update_bits(bat->regmap, MT6351_TOP_CKPDN_CON1,
                             BIT(MT6351_RG_AUXADC_CK_PDN_SHIFT), 0);
    if (ret)
        return ret;

    ret = regmap_update_bits(bat->regmap, MT6351_TOP_CKPDN_CON0,
                             BIT(MT6351_RG_AUXADC_SMPS_CK_PDN_SHIFT), 0);
    if (ret)
        return ret;

    /* Release HW clock gating */
    ret = regmap_write(bat->regmap, MT6351_TOP_CKHWEN_CON0_CLR, 0x818);
    if (ret)
        return ret;

    bat->init_done = true;
    dev_info(bat->dev, "AUXADC initialized\n");
    return 0;
}

static int mt6351_read_vbat(struct mt6351_bat *bat, int *mv)
{
    unsigned int val;
    int ret, loop = 0, raw;

    /* Request conversion on channel 0 */
    ret = regmap_write(bat->regmap, MT6351_AUXADC_RQST0_SET,
                       MT6351_AUXADC_RQST_CH0);
    if (ret)
        return ret;

    /* Poll for ready */
    do {
        ret = regmap_read(bat->regmap, MT6351_AUXADC_ADC23, &val);
        if (ret)
            return ret;

        if (val & BIT(MT6351_AUXADC_ADC_RDY_SHIFT))
            break;

        if (++loop > 200) {
            dev_err(bat->dev, "AUXADC timeout\n");
            return -ETIMEDOUT;
        }
        udelay(50);
    } while (1);

    raw = val & MT6351_AUXADC_ADC_OUT_MASK;

    /* (raw * 3 * 1800) / 32768 — без /2: BY_AP-канал 15-бит, RDY уже отрезан маской */
    *mv = (raw * R_VAL_TEMP_CH0 * VOLTAGE_FULL_RANGE) / 32768;

    /* Отладка на каждый опрос (~10 с) — забивает dmesg. Включить при нужде.
     * dev_info(bat->dev, "AUXADC raw=%d voltage=%d mV\n", raw, *mv);
     */
    return 0;
}

static struct power_supply *mt6351_get_charger(struct mt6351_bat *bat)
{
    if (bat->charger)
        return bat->charger;

    /* имя зависит от версии ядра: с суффиксом -0 или без */
    bat->charger = power_supply_get_by_name("bq25890-charger-0");
    if (!bat->charger)
        bat->charger = power_supply_get_by_name("bq25890-charger");

    return bat->charger;
}

static int mt6351_bat_status(struct mt6351_bat *bat)
{
    struct power_supply *chg = mt6351_get_charger(bat);
    union power_supply_propval v;
    int ret;

    if (!chg)
        return POWER_SUPPLY_STATUS_UNKNOWN;

    /* Сначала пробуем STATUS — bq25890 сам знает про Charging/Full */
    ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, &v);
    if (!ret && v.intval != POWER_SUPPLY_STATUS_UNKNOWN)
        return v.intval;

    /* Фолбэк: смотрим только наличие VBUS */
    ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_ONLINE, &v);
    if (ret)
        return POWER_SUPPLY_STATUS_UNKNOWN;

    return v.intval ? POWER_SUPPLY_STATUS_CHARGING :
    POWER_SUPPLY_STATUS_DISCHARGING;
}
/* Vendor-латч FGADC: READ-команда в старший байт CON0 (СОХРАНЯЯ младший!),
 * ждать бит10, читать CON11, SW-clear, ждать сброса, обнулить старший байт.
 * Возвращает ток в мкА: + = заряд, − = разряд. */
static int mt6351_fg_read_current(struct mt6351_bat *bat, int *ua)
{
    unsigned int con0 = 0, val = 0;
    unsigned int low;
    unsigned int mag;
    bool charging;
    int i, ret, r;
    s64 tmp;

    ret = regmap_read(bat->regmap, MT6351_FGADC_CON0, &con0);
    if (ret)
        return ret;
    low = con0 & 0x00ff;

    ret = regmap_write(bat->regmap, MT6351_FGADC_CON0, low | 0x0200);
    if (ret)
        return ret;

    for (i = 0; i < 20; i++) {
        regmap_read(bat->regmap, MT6351_FGADC_CON0, &con0);
        if (con0 & MT6351_FG_LATCHDATA_ST)
            break;
        usleep_range(500, 1000);
    }
    if (!(con0 & MT6351_FG_LATCHDATA_ST))
        return -ETIMEDOUT;

    ret = regmap_read(bat->regmap, MT6351_FGADC_CON11, &val);
    if (ret)
        goto restore;

    /* SW clear */
    regmap_write(bat->regmap, MT6351_FGADC_CON0, low | 0x0800);
    for (i = 0; i < 20; i++) {
        regmap_read(bat->regmap, MT6351_FGADC_CON0, &con0);
        if (!(con0 & MT6351_FG_LATCHDATA_ST))
            break;
        usleep_range(500, 1000);
    }
restore:
    regmap_write(bat->regmap, MT6351_FGADC_CON0, low);
    if (ret)
        return ret;

    /* uvalue16 > 0x7FFF -> разряд (дополнение до 2) */
    if ((val & 0xffff) > 32767) {
        mag = 65536 - (val & 0xffff);
        charging = false;
    } else {
        mag = val & 0xffff;
        charging = true;
    }

    /* uA = counts * 158.122 * (20 / R_FG) */
    tmp = (s64)mag * MT6351_FG_UNIT_UA_x1000 * 20;
    r = fg_r_mohm;
    if (r <= 0)
        r = 10;             /* защита от кривого module param */
    do_div(tmp, (u64)r * 1000);
    if (!charging)
        tmp = -tmp;

    *ua = (int)tmp;
    return 0;
}

/* Read-only CAR telemetry. Повторяет вендорскую последовательность READ/
 * SW-clear, но ничего не меняет в SOC. Нужен, чтобы на живом железе
 * С 04.12 дельты CAR — основной кулон-счёт SOC. */
static int mt6351_fg_read_car(struct mt6351_bat *bat)
{
    unsigned int con0 = 0, r1 = 0, r2 = 0, r3 = 0;
    unsigned int low;
    u32 raw;
    bool neg;
    s32 car;
    s64 uah;
    int i, ret, r;

    ret = regmap_read(bat->regmap, MT6351_FGADC_CON0, &con0);
    if (ret)
        return ret;
    low = con0 & 0x00ff;

    ret = regmap_write(bat->regmap, MT6351_FGADC_CON0, low | 0x0200);
    if (ret)
        return ret;

    for (i = 0; i < 20; i++) {
        regmap_read(bat->regmap, MT6351_FGADC_CON0, &con0);
        if (con0 & MT6351_FG_LATCHDATA_ST)
            break;
        usleep_range(500, 1000);
    }
    if (!(con0 & MT6351_FG_LATCHDATA_ST))
        return -ETIMEDOUT;

    ret = regmap_read(bat->regmap, MT6351_FGADC_CON1, &r1);
    if (!ret)
        ret = regmap_read(bat->regmap, MT6351_FGADC_CON2, &r2);
    if (!ret)
        ret = regmap_read(bat->regmap, MT6351_FGADC_CON3, &r3);

    /* SW clear + restore, как в mt6351_fg_read_current() */
    regmap_write(bat->regmap, MT6351_FGADC_CON0, low | 0x0800);
    for (i = 0; i < 20; i++) {
        regmap_read(bat->regmap, MT6351_FGADC_CON0, &con0);
        if (!(con0 & MT6351_FG_LATCHDATA_ST))
            break;
        usleep_range(500, 1000);
    }
    regmap_write(bat->regmap, MT6351_FGADC_CON0, low);
    if (ret)
        return ret;

    /* Vendor m681: CAR[30:14] + отдельный бит знака. */
    raw = ((r2 >> 11) & 0x1f) | ((r1 & 0x0fff) << 5);
    neg = !!(r1 & 0x8000);
    if (raw == 0)
        car = 0;
    else if (neg)
        car = (s32)raw - 0x1ffff;
    else
        car = (s32)raw;

    /* uAh = raw * 359.86 / 8 * 20/R_FG * car_tune/100 */
    r = fg_r_mohm;
    if (r <= 0)
        r = 10;
    uah = div_s64((s64)car * (s64)MT6351_FG_CAR_LSB_UAH_X1000 * 20,
                  (s64)1000 * MT6351_FG_CAR_OSR_DIV * r);
    uah = div_s64(uah * car_tune_value, 100);

    bat->car_reg1 = r1;
    bat->car_reg2 = r2;
    bat->car_reg3 = r3;
    bat->car_raw = car;
    bat->car_uah = uah;
    return 0;
}

/* Дельта CAR -> мкА·ч. Тот же масштаб, что car_uah: LSB 359.86 uAh, OSR /8,
 * автоподстройка 20/R_FG, car_tune. Валидация 04.12: на стабильном токе
 * CAR дал -144 мА против -141 мА по FG (2%); на пульсирующем idle-токе
 * FG-латч (раз в 10 с) даёт систематический сдвиг ~1.5x, CAR честный. */
static s64 mt6351_car_delta_uah(struct mt6351_bat *bat, s32 delta)
{
    int r = fg_r_mohm;
    s64 v;

    if (r <= 0)
        r = 10;
    v = div_s64((s64)delta * (s64)MT6351_FG_CAR_LSB_UAH_X1000 * 20,
                (s64)1000 * MT6351_FG_CAR_OSR_DIV * r);
    return div_s64(v * car_tune_value, 100);
}

static void mt6351_bat_poll(struct work_struct *work)
{
    struct mt6351_bat *bat = container_of(to_delayed_work(work),
                                          struct mt6351_bat, poll_work);
    int status, ua = 0, ret, pct;

    if (READ_ONCE(bat->suspended))
        return;

    mutex_lock(&bat->lock);
    status = mt6351_bat_status(bat);

    /* ток FGADC; при сбое держим предыдущее значение */
    ret = mt6351_fg_read_current(bat, &ua);
    if (!ret)
        bat->fg_ua = ua;

    /* CAR только для телеметрии; при сбое оставляем прошлое значение */
    ret = mt6351_fg_read_car(bat);
    if (ret)
        dev_dbg(bat->dev, "CAR read failed: %d\n", ret);

    /* Кулон-интегрирование переехало на аппаратный CAR (валидация 04.12:
     * масштаб и знак подтверждены; на пульсирующем idle-токе интеграл
     * по FG-латчу раз в 10 с систематически сдвинут ~1.5x, CAR — нет).
     * Дельта CAR с коррекцией 17-битного wrap; масштаб как у car_uah. */
    bat->last_ts = ktime_get();
    if (!ret) {
        s32 d = bat->car_raw - bat->car_prev;

        if (!bat->car_prev_valid) {
            /* Первое чтение после probe: счётчик стартует с ~0 на каждой
             * загрузке, поэтому дельту применяем как заряд с момента
             * старта. Если вдруг не обнулился (значение велико) —
             * ребейзимся без дельты, чтобы не впрыснуть мусор. */
            bat->car_prev_valid = true;
            if (bat->car_raw > 1000 || bat->car_raw < -1000)
                d = 0;
        } else {
            /* 17-бит signed: wrap 131071 <-> -131072 -> прыжок 262143 */
            if (d > 0x20000)
                d -= 0x40000;
            else if (d < -0x20000)
                d += 0x40000;
        }
        bat->car_prev = bat->car_raw;

        bat->charge_uah += mt6351_car_delta_uah(bat, d);
    }
    if (bat->charge_uah < 0)
        bat->charge_uah = 0;
    if (bat->charge_uah > MT6351_BAT_CHARGE_FULL)
        bat->charge_uah = MT6351_BAT_CHARGE_FULL;

    /* Якоря SOC:
     * 1) терминация (Full) -> 100%: только после 3 подряд опросов со статусом FULL
     *    и малым током (ложный FULL от bq на CV-переходах иначе прыгает в 100%);
     * 2) OCV в покое: |I| < 5 мА и не заряжаемся -> напряжение = OCV,
     *    таблица задаёт заряд. Поэтому при подключении зарядки % НЕ прыгает:
     *    живое (завышенное) напряжение никогда не попадает в таблицу. */
    if (status == POWER_SUPPLY_STATUS_FULL &&
        abs(bat->fg_ua) < MT6351_FG_FULL_ANCHOR_UA) {
        bat->full_count++;
        if (bat->full_count >= 3) {
            bat->charge_uah = MT6351_BAT_CHARGE_FULL;
            bat->ui_pct = -1;   /* авто -> pseudo(100) = 100% */
            bat->full_count = 0;
        }
        bat->rest_count = 0;
    } else if (status == POWER_SUPPLY_STATUS_FULL) {
        /* FULL при большом токе — не верим (CV-переход), якорь не ставим */
        bat->full_count = 0;
        bat->rest_count = 0;
    } else if (abs(bat->fg_ua) < MT6351_FG_OCV_REST_UA &&
           status != POWER_SUPPLY_STATUS_CHARGING) {
        int mv;

        bat->rest_count++;
        if (bat->rest_count >= MT6351_FG_OCV_REST_POLLS &&
            mt6351_read_vbat(bat, &mv) == 0) {
            pct = mt6351_v2p(mv);
            bat->charge_uah = (s64)pct * MT6351_BAT_CHARGE_FULL / 100;
            bat->cached_mv = mv;
        }
    } else {
        bat->rest_count = 0;
    }

    bat->cached_pct = (int)div64_s64(bat->charge_uah * 100,
                                     MT6351_BAT_CHARGE_FULL);
    pct = mt6351_ui_pct(bat);
    mutex_unlock(&bat->lock);

    if (status != bat->last_status) {
        bat->last_status = status;
        power_supply_changed(bat->psy);
    } else if (pct != bat->last_pct) {
        power_supply_changed(bat->psy);
    }
    bat->last_pct = pct;

    if (!READ_ONCE(bat->suspended))
        queue_delayed_work(system_freezable_wq, &bat->poll_work,
                           MT6351_POLL_INTERVAL);
}

static int mt6351_bat_suspend(struct device *dev)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);

    WRITE_ONCE(bat->suspended, true);
    cancel_delayed_work_sync(&bat->poll_work);
    return 0;
}

static int mt6351_bat_resume(struct device *dev)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);

    WRITE_ONCE(bat->suspended, false);
    /* Let bq25890 and the I2C adapter resume before touching them. */
    queue_delayed_work(system_freezable_wq, &bat->poll_work,
                       msecs_to_jiffies(500));
    return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6351_bat_pm_ops,
                                mt6351_bat_suspend, mt6351_bat_resume);

static int mt6351_bat_get_prop(struct power_supply *psy,
                               enum power_supply_property psp,
                               union power_supply_propval *val)
{
    struct mt6351_bat *bat = power_supply_get_drvdata(psy);
    int ret = 0, mv;

    mutex_lock(&bat->lock);

    switch (psp) {
        case POWER_SUPPLY_PROP_STATUS:
            val->intval = READ_ONCE(bat->suspended) ?
                          bat->last_status : mt6351_bat_status(bat);
            break;

        case POWER_SUPPLY_PROP_PRESENT:
            val->intval = 1;
            break;

        case POWER_SUPPLY_PROP_TECHNOLOGY:
            val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
            break;
        case POWER_SUPPLY_PROP_VOLTAGE_NOW:
            ret = mt6351_auxadc_init(bat);
            if (ret)
                break;
        ret = mt6351_read_vbat(bat, &mv);
        if (ret)
            break;
        bat->cached_mv = mv;
        val->intval = mv * 1000;
        break;

        case POWER_SUPPLY_PROP_CAPACITY:
            /* Показ: ui_pct от socd (сглаженный pseudo) либо авто-pseudo
             * от кулон-счёта. Напряжение участвует только через OCV-якорь. */
            val->intval = mt6351_ui_pct(bat);
            break;
        case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
        case POWER_SUPPLY_PROP_CHARGE_FULL:
            val->intval = MT6351_BAT_CHARGE_FULL;
            break;

        case POWER_SUPPLY_PROP_CHARGE_NOW:
            val->intval = (int)bat->charge_uah;
            break;

        case POWER_SUPPLY_PROP_CURRENT_NOW:
            /* мкА, + = заряд (знак FGADC vendor-а совпадает с конвенцией) */
            val->intval = bat->fg_ua;
            break;
        default:
            ret = -EINVAL;
    }

    mutex_unlock(&bat->lock);
    return ret;
}

static enum power_supply_property mt6351_bat_props[] = {
    POWER_SUPPLY_PROP_STATUS,
    POWER_SUPPLY_PROP_PRESENT,
    POWER_SUPPLY_PROP_TECHNOLOGY,
    POWER_SUPPLY_PROP_VOLTAGE_NOW,
    POWER_SUPPLY_PROP_CURRENT_NOW,
    POWER_SUPPLY_PROP_CAPACITY,
    POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
    POWER_SUPPLY_PROP_CHARGE_FULL,
    POWER_SUPPLY_PROP_CHARGE_NOW,
};

static const struct power_supply_desc mt6351_bat_desc = {
    .name = "mt6351-battery",
    .type = POWER_SUPPLY_TYPE_BATTERY,
    .properties = mt6351_bat_props,
    .num_properties = ARRAY_SIZE(mt6351_bat_props),
    .get_property = mt6351_bat_get_prop,
};

/* Заряд в мкА·ч — сохраняется/восстанавливается userspace-демоном
 * (SOC переживает перезагрузку). Запись клампится в [0, ёмкость]. */
static ssize_t charge_uah_show(struct device *dev,
                               struct device_attribute *attr, char *buf)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    s64 v;

    if (!bat)
        return -ENODEV;
    mutex_lock(&bat->lock);
    v = bat->charge_uah;
    mutex_unlock(&bat->lock);
    return sprintf(buf, "%lld\n", v);
}

static ssize_t charge_uah_store(struct device *dev,
                                struct device_attribute *attr,
                                const char *buf, size_t count)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    s64 v;
    int ret;

    if (!bat)
        return -ENODEV;
    ret = kstrtoll(buf, 10, &v);
    if (ret)
        return ret;
    if (v < 0)
        v = 0;
    if (v > MT6351_BAT_CHARGE_FULL)
        v = MT6351_BAT_CHARGE_FULL;
    mutex_lock(&bat->lock);
    bat->charge_uah = v;
    bat->cached_pct = (int)div64_s64(v * 100, MT6351_BAT_CHARGE_FULL);
    mutex_unlock(&bat->lock);
    return count;
}
static DEVICE_ATTR_RW(charge_uah);

/* Отображаемый процент: -1 = авто (pseudo-маппинг от charge_uah),
 * 0..100 = явное значение от socd (сглаженный UI_SOC2 как в стоке). */
static ssize_t ui_pct_show(struct device *dev,
                           struct device_attribute *attr, char *buf)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    int v;

    if (!bat)
        return -ENODEV;
    mutex_lock(&bat->lock);
    v = bat->ui_pct;
    mutex_unlock(&bat->lock);
    return sprintf(buf, "%d\n", v);
}

static ssize_t ui_pct_store(struct device *dev,
                            struct device_attribute *attr,
                            const char *buf, size_t count)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    int v, ret;
    bool changed = false;

    if (!bat)
        return -ENODEV;
    ret = kstrtoint(buf, 10, &v);
    if (ret)
        return ret;
    if (v < -1 || v > 100)
        return -EINVAL;
    mutex_lock(&bat->lock);
    if (bat->ui_pct != v) {
        bat->ui_pct = v;
        bat->last_pct = mt6351_ui_pct(bat);
        changed = true;
    }
    mutex_unlock(&bat->lock);
    if (changed && bat->psy)
        power_supply_changed(bat->psy);
    return count;
}
static DEVICE_ATTR_RW(ui_pct);

/* Read-only CAR telemetry. car_raw — в сырых 17-бит единицах (знак уже
 * раскодирован), car_uah — вендорский пересчёт для удобства, car_regs —
 * сырые CON1/CON2/CON3 на случай, если нужно проверить сборку бит. */
static ssize_t car_raw_show(struct device *dev,
                            struct device_attribute *attr, char *buf)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    s32 v;

    if (!bat)
        return -ENODEV;
    mutex_lock(&bat->lock);
    v = bat->car_raw;
    mutex_unlock(&bat->lock);
    return sprintf(buf, "%d\n", v);
}
static DEVICE_ATTR_RO(car_raw);

/* On-demand fresh CAR read (bypasses the 10 s poll cache). */
static ssize_t car_now_show(struct device *dev,
                            struct device_attribute *attr, char *buf)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    s32 v;
    int ret;

    if (!bat)
        return -ENODEV;
    mutex_lock(&bat->lock);
    ret = mt6351_fg_read_car(bat);
    v = bat->car_raw;
    mutex_unlock(&bat->lock);
    if (ret)
        return ret;
    return sprintf(buf, "%d\n", v);
}
static DEVICE_ATTR_RO(car_now);

static ssize_t car_uah_show(struct device *dev,
                            struct device_attribute *attr, char *buf)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    s64 v;

    if (!bat)
        return -ENODEV;
    mutex_lock(&bat->lock);
    v = bat->car_uah;
    mutex_unlock(&bat->lock);
    return sprintf(buf, "%lld\n", v);
}
static DEVICE_ATTR_RO(car_uah);

static ssize_t car_regs_show(struct device *dev,
                             struct device_attribute *attr, char *buf)
{
    struct mt6351_bat *bat = dev_get_drvdata(dev);
    u32 r1, r2, r3;

    if (!bat)
        return -ENODEV;
    mutex_lock(&bat->lock);
    r1 = bat->car_reg1;
    r2 = bat->car_reg2;
    r3 = bat->car_reg3;
    mutex_unlock(&bat->lock);
    return sprintf(buf, "%04x %04x %04x\n", r1, r2, r3);
}
static DEVICE_ATTR_RO(car_regs);

static int mt6351_bat_probe(struct platform_device *pdev)
{
    struct mt6351_bat *bat;
    struct power_supply_config cfg = {};
    int ret;

    bat = devm_kzalloc(&pdev->dev, sizeof(*bat), GFP_KERNEL);
    if (!bat)
        return -ENOMEM;

    bat->dev = &pdev->dev;
    mutex_init(&bat->lock);

    /* regmap lives on pwrap (grandparent) */
    bat->regmap = dev_get_regmap(pdev->dev.parent->parent, NULL);
    if (!bat->regmap) {
        dev_err(&pdev->dev, "no regmap\n");
        return -ENODEV;
    }

    platform_set_drvdata(pdev, bat);

    ret = mt6351_auxadc_init(bat);
    if (ret)
        return ret;

    cfg.drv_data = bat;
    cfg.of_node = pdev->dev.of_node;

    bat->psy = devm_power_supply_register(&pdev->dev,
                                          &mt6351_bat_desc, &cfg);
    if (IS_ERR(bat->psy))
        return PTR_ERR(bat->psy);

    bat->last_status = mt6351_bat_status(bat);

    /* стартовая оценка SOC: раз кулон-история не сохраняется между
     * загрузками, берём OCV-таблицу (на реальной OCV в покое точна,
     * под нагрузкой чуть занижена — OCV-якорь скорректирует). */
    if (mt6351_read_vbat(bat, &bat->cached_mv) == 0) {
        bat->charge_uah = (s64)mt6351_v2p(bat->cached_mv) *
                           MT6351_BAT_CHARGE_FULL / 100;
    } else {
        bat->charge_uah = MT6351_BAT_CHARGE_FULL / 2;
    }
    bat->cached_pct = (int)div64_s64(bat->charge_uah * 100,
                                     MT6351_BAT_CHARGE_FULL);
    bat->ui_pct = -1;
    bat->last_pct = mt6351_ui_pct(bat);
    bat->fg_ua = 0;
    bat->rest_count = 0;
    bat->last_ts = ktime_get();

    INIT_DELAYED_WORK(&bat->poll_work, mt6351_bat_poll);
    queue_delayed_work(system_freezable_wq, &bat->poll_work,
                       MT6351_POLL_INTERVAL);

    ret = device_create_file(&pdev->dev, &dev_attr_charge_uah);
    if (ret)
        dev_warn(&pdev->dev, "charge_uah attr failed: %d\n", ret);
    if (device_create_file(&pdev->dev, &dev_attr_ui_pct))
        dev_warn(&pdev->dev, "ui_pct attr failed\n");
    if (device_create_file(&pdev->dev, &dev_attr_car_raw) ||
        device_create_file(&pdev->dev, &dev_attr_car_uah) ||
        device_create_file(&pdev->dev, &dev_attr_car_regs) ||
        device_create_file(&pdev->dev, &dev_attr_car_now))
        dev_warn(&pdev->dev, "CAR telemetry attrs failed\n");

    dev_info(&pdev->dev, "MT6351 battery (AUXADC) probed\n");
    return 0;
}

static int mt6351_bat_remove(struct platform_device *pdev)
{
    struct mt6351_bat *bat = platform_get_drvdata(pdev);

    cancel_delayed_work_sync(&bat->poll_work);
    device_remove_file(&pdev->dev, &dev_attr_charge_uah);
    device_remove_file(&pdev->dev, &dev_attr_ui_pct);
    device_remove_file(&pdev->dev, &dev_attr_car_raw);
    device_remove_file(&pdev->dev, &dev_attr_car_uah);
    device_remove_file(&pdev->dev, &dev_attr_car_regs);
    device_remove_file(&pdev->dev, &dev_attr_car_now);

    if (bat->charger)
        power_supply_put(bat->charger);

    return 0;
}

static const struct of_device_id mt6351_bat_match[] = {
    { .compatible = "mediatek,mt6351-battery" },
    { }
};
MODULE_DEVICE_TABLE(of, mt6351_bat_match);

static struct platform_driver mt6351_bat_driver = {
    .driver = {
        .name = "mt6351-battery",
        .of_match_table = mt6351_bat_match,
        .pm = pm_sleep_ptr(&mt6351_bat_pm_ops),
    },
    .probe = mt6351_bat_probe,
    .remove = mt6351_bat_remove,
};
module_platform_driver(mt6351_bat_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MT6351 Battery via AUXADC");
