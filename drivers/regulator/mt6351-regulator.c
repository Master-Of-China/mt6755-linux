// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MediaTek MT6351 regulator driver.
 *
 * VLDO28 is a fixed 2.8 V rail (stock DTB: min = max = 2800000 uV) that
 * supplies the Meizu M5 Note touch panel. Its enable is bit 1 of PMIC
 * register 0x0aa2 (read from the stock kernel regulator table, flag 2165).
 * The 264 us enable delay is the stock "regulator-enable-ramp-delay".
 *
 * The camera LDOs (VCAMA/VCAMD/VCAMIO/VGP3) are added from the vendor
 * mt6351 tables (pmic.c): same enable bit 1 in each LDO_CON0 register and
 * an 8-bit VOSEL field at bits 8..10 of the matching *_ANA_CON0 register.
 *
 * Bound by the "mt6351-regulator" cell of mt6397-core.c, so the PMIC node
 * needs a child with compatible = "mediatek,mt6351-regulator".
 */
#include <linux/err.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define MT6351_VLDO28_EN_REG	0x0aa2
#define MT6351_VLDO28_EN_MASK	BIT(1)

#define MT6351_LDO_EN_MASK	BIT(1)
#define MT6351_LDO_VSEL_MASK	GENMASK(10, 8)

/* GPU buck (BUCK_VGPU): EN bit0 of CON2, 7-bit VOSEL in CON4/CON5. */
#define MT6351_BUCK_VGPU_CON0	0x0614
#define MT6351_BUCK_VGPU_CON2	0x0618
#define MT6351_BUCK_VGPU_CON4	0x061c
#define MT6351_BUCK_VGPU_CON5	0x061e
#define MT6351_BUCK_VGPU_EN_MASK	BIT(0)
#define MT6351_BUCK_VGPU_VSEL_MASK	GENMASK(6, 0)
#define MT6351_BUCK_VGPU_MIN_UV	600000
#define MT6351_BUCK_VGPU_MAX_UV	1393750
#define MT6351_BUCK_VGPU_STEP_UV	6250
#define MT6351_BUCK_VGPU_NUM_VOLTAGES \
	((MT6351_BUCK_VGPU_MAX_UV - MT6351_BUCK_VGPU_MIN_UV) / \
	 MT6351_BUCK_VGPU_STEP_UV + 1)

/* Voltage tables from vendor pmic.c (mt6351_*_voltages[]). */
static const int mt6351_vcama_voltages[] = {
	1500000, 1800000, 2500000, 2800000,
};

static const int mt6351_vcamd_voltages[] = {
	900000, 950000, 1000000, 1050000, 1100000, 1200000, 1210000,
};

static const int mt6351_vcamio_voltages[] = {
	900000, 950000, 1000000, 1050000, 1200000, 1500000, 1800000,
};

static const int mt6351_vgp3_voltages[] = {
	1000000, 1050000, 1100000, 1220000, 1300000, 1500000, 1800000, 1810000,
};

/* microSD card power (msdc1 vmmc).  VMCH_VOSEL is a single bit: 0 = 3.0 V,
 * 1 = 3.3 V (vendor pmic.c mt6351_VMCH_voltages[]). */
static const int mt6351_vmch_voltages[] = {
	3000000, 3300000,
};

/* microSD I/O rail (msdc1 vqmmc).  The selector is the raw 3-bit VOSEL
 * value; the generic MT6351 table is used by the stock kernel:
 * 1.8 V = 3, 2.9 V = 5, 3.0 V = 6, 3.3 V = 7. */
static const int mt6351_vmc_voltages[] = {
	1200000, 1300000, 1500000, 1800000,
	2000000, 2900000, 3000000, 3300000,
};

static const struct regulator_ops mt6351_fixed_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static int mt6351_enable_debug(struct regulator_dev *rdev)
{
	unsigned int val = 0, val2 = 0;
	int ret = regulator_enable_regmap(rdev);

	msleep(20);
	regmap_read(rdev->regmap, rdev->desc->enable_reg, &val);
	msleep(100);
	regmap_read(rdev->regmap, rdev->desc->enable_reg, &val2);
	dev_info(&rdev->dev, "%s: en 0x%x = 0x%x -> 0x%x%s\n", rdev->desc->name,
		 rdev->desc->enable_reg, val, val2,
		 (val2 & rdev->desc->enable_mask) ? " (on)" : " (OFF!)");
	return ret;
}

static const struct regulator_ops mt6351_ldo_ops = {
	.enable = mt6351_enable_debug,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

/*
 * BUCK_VGPU has separate SW (CON4) and HW-active (CON5) VOSEL fields.
 * Write both so the selector takes effect regardless of the VOSEL_CTRL
 * state left by the bootloader.
 */
static int mt6351_vgpu_set_voltage_sel(struct regulator_dev *rdev,
				       unsigned int sel)
{
	int ret;

	ret = regmap_update_bits(rdev->regmap, MT6351_BUCK_VGPU_CON4,
				 MT6351_BUCK_VGPU_VSEL_MASK, sel);
	if (ret)
		return ret;
	return regmap_update_bits(rdev->regmap, MT6351_BUCK_VGPU_CON5,
				  MT6351_BUCK_VGPU_VSEL_MASK, sel);
}

static const struct regulator_ops mt6351_buck_vgpu_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = mt6351_vgpu_set_voltage_sel,
};

/* GPU core supply (BUCK_VGPU).  VOSEL_ON (CON5) is the active selector. */
static const struct regulator_desc mt6351_buck_vgpu_desc = {
	.name = "vgpu",
	.of_match = "buck_vgpu",
	.ops = &mt6351_buck_vgpu_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = MT6351_BUCK_VGPU_NUM_VOLTAGES,
	.min_uV = MT6351_BUCK_VGPU_MIN_UV,
	.uV_step = MT6351_BUCK_VGPU_STEP_UV,
	.ramp_delay = 6250,
	.enable_time = 180,
	.enable_reg = MT6351_BUCK_VGPU_CON2,
	.enable_mask = MT6351_BUCK_VGPU_EN_MASK,
	.vsel_reg = MT6351_BUCK_VGPU_CON5,
	.vsel_mask = MT6351_BUCK_VGPU_VSEL_MASK,
};

/* No debug sleeps: haptic playback toggles this rail in the hot path. */
static const struct regulator_ops mt6351_vibr_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_table,
	.map_voltage = regulator_map_voltage_iterate,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define MT6351_LDO_DESC(_name, _of, _en_reg, _vsel_reg, _table)		\
{									\
	.name = _name,							\
	.of_match = _of,						\
	.ops = &mt6351_ldo_ops,						\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.n_voltages = ARRAY_SIZE(_table),				\
	.volt_table = _table,						\
	.enable_reg = _en_reg,						\
	.enable_mask = MT6351_LDO_EN_MASK,				\
	.enable_time = 264,						\
	.vsel_reg = _vsel_reg,						\
	.vsel_mask = MT6351_LDO_VSEL_MASK,				\
}

static const struct regulator_desc mt6351_ldo_descs[] = {
	MT6351_LDO_DESC("vcama", "ldo_vcama", 0x0a12, 0x0ad6,
			mt6351_vcama_voltages),
	MT6351_LDO_DESC("vcamd", "ldo_vcamd", 0x0a40, 0x0b00,
			mt6351_vcamd_voltages),
	MT6351_LDO_DESC("vcamio", "ldo_vcamio", 0x0a58, 0x0b14,
			mt6351_vcamio_voltages),
	MT6351_LDO_DESC("vgp3", "ldo_vgp3", 0x0a80, 0x0afc,
			mt6351_vgp3_voltages),
	MT6351_LDO_DESC("vmch", "ldo_vmch", 0x0a2e, 0x0ace,
			mt6351_vmch_voltages),
};

/* Vibrator motor supply (LDO_VIBR).  Stock DTS: ldo_vibr, 1.2-3.3 V,
 * RG_VIBR_VOSEL in VIBR_ANA_CON0, enable bit 1 of LDO_VIBR_CON0.  The
 * stock vibrator driver always runs it at 3.3 V. */
static const int mt6351_vibr_voltages[] = {
	1200000, 1300000, 1500000, 1800000, 2000000, 2800000, 3000000, 3300000,
};

static const struct regulator_desc mt6351_vibr_desc = {
	.name = "vibr",
	.of_match = "ldo_vibr",
	.ops = &mt6351_vibr_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = ARRAY_SIZE(mt6351_vibr_voltages),
	.volt_table = mt6351_vibr_voltages,
	.enable_reg = 0x0a3a,
	.enable_mask = BIT(1),
	.enable_time = 44,
	.vsel_reg = 0x0ae6,
	.vsel_mask = GENMASK(10, 8),
};

/* microSD I/O rail (msdc1 vqmmc).  VMC is variable so the MMC core can
 * switch the bus to 1.8 V for UHS-I. */
static const struct regulator_desc mt6351_vmc_desc = {
	.name = "vmc",
	.of_match = "ldo_vmc",
	.ops = &mt6351_ldo_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = ARRAY_SIZE(mt6351_vmc_voltages),
	.volt_table = mt6351_vmc_voltages,
	.enable_reg = 0x0aaa,
	.enable_mask = BIT(1),
	.enable_time = 44,
	.vsel_reg = 0x0ae2,
	.vsel_mask = GENMASK(10, 8),
};

static const struct regulator_desc mt6351_vcn18_desc = {
	.name = "vcn18",
	.of_match = "ldo_vcn18",
	.ops = &mt6351_fixed_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 1,
	.fixed_uV = 1800000,
	.enable_reg = 0x0a52,
	.enable_mask = BIT(1),
	.enable_time = 264,
};

static const struct regulator_desc mt6351_vcn28_desc = {
	.name = "vcn28",
	.of_match = "ldo_vcn28",
	.ops = &mt6351_fixed_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 1,
	.fixed_uV = 2800000,
	.enable_reg = 0x0a0c,
	.enable_mask = BIT(1),
	.enable_time = 264,
};

static const struct regulator_desc mt6351_vldo28_desc = {
	.name = "vldo28",
	.of_match = "ldo_vldo28",
	.ops = &mt6351_fixed_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 1,
	.fixed_uV = 2800000,
	.enable_reg = MT6351_VLDO28_EN_REG,
	.enable_mask = MT6351_VLDO28_EN_MASK,
	.enable_time = 264,
};

static int mt6351_regulator_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	int i;

	if (!chip || !chip->regmap)
		return -ENODEV;

	config.dev = &pdev->dev;
	config.regmap = chip->regmap;

	rdev = devm_regulator_register(&pdev->dev, &mt6351_vldo28_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
				     "failed to register vldo28\n");

	rdev = devm_regulator_register(&pdev->dev, &mt6351_vcn18_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
				     "failed to register vcn18\n");

	rdev = devm_regulator_register(&pdev->dev, &mt6351_vcn28_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
				     "failed to register vcn28\n");

	rdev = devm_regulator_register(&pdev->dev, &mt6351_buck_vgpu_desc,
				       &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
				     "failed to register vgpu\n");

	rdev = devm_regulator_register(&pdev->dev, &mt6351_vmc_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
				     "failed to register vmc\n");

	rdev = devm_regulator_register(&pdev->dev, &mt6351_vibr_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
				     "failed to register vibr\n");

	for (i = 0; i < ARRAY_SIZE(mt6351_ldo_descs); i++) {
		rdev = devm_regulator_register(&pdev->dev,
					       &mt6351_ldo_descs[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     mt6351_ldo_descs[i].name);
	}

	return 0;
}

static struct platform_driver mt6351_regulator_driver = {
	.driver = {
		.name = "mt6351-regulator",
	},
	.probe = mt6351_regulator_probe,
};
module_platform_driver(mt6351_regulator_driver);

MODULE_ALIAS("platform:mt6351-regulator");
MODULE_DESCRIPTION("Minimal MT6351 regulator driver");
MODULE_LICENSE("GPL");
