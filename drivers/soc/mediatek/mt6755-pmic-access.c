// SPDX-License-Identifier: GPL-2.0-only
/*
 * PMIC register helpers for the out-of-tree CONSYS/WMT modules.
 *
 * MT6755 needs the WMT driver to toggle VCN18/VCN28/VCN33 LDOs directly.
 * Use the regmap already owned by the mainline PMIC wrapper instead of a
 * second WACS2 mapper: every access stays serialized with the MFD/regulator
 * users of the same PMIC.
 */

#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

static struct regmap *pmic_regmap;
static DEFINE_MUTEX(pmic_lock);

static struct regmap *mt6755_pmic_get_regmap(void)
{
	struct device_node *np;
	struct platform_device *pdev;

	if (pmic_regmap)
		return pmic_regmap;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6351");
	if (!np)
		return NULL;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev || !pdev->dev.parent)
		goto out;

	/* mt6397-core.c gets the same regmap from its pwrap parent. */
	pmic_regmap = dev_get_regmap(pdev->dev.parent, NULL);
out:
	if (pdev)
		platform_device_put(pdev);
	return pmic_regmap;
}

int mt6755_pmic_read(u16 adr, u16 *val)
{
	struct regmap *map = mt6755_pmic_get_regmap();
	unsigned int v;
	int ret;

	if (!map || !val)
		return -ENODEV;

	mutex_lock(&pmic_lock);
	ret = regmap_read(map, adr, &v);
	mutex_unlock(&pmic_lock);
	if (!ret)
		*val = v;
	return ret;
}
EXPORT_SYMBOL_GPL(mt6755_pmic_read);

int mt6755_pmic_write(u16 adr, u16 val)
{
	struct regmap *map = mt6755_pmic_get_regmap();
	int ret;

	if (!map)
		return -ENODEV;

	mutex_lock(&pmic_lock);
	ret = regmap_write(map, adr, val);
	mutex_unlock(&pmic_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6755_pmic_write);

/* Read-modify-write of the bit field (mask << shift). */
int mt6755_pmic_rmw(u16 adr, u16 mask, int shift, u16 val)
{
	struct regmap *map = mt6755_pmic_get_regmap();
	u16 m = mask << shift;
	unsigned int old;
	int ret;

	if (!map)
		return -ENODEV;

	mutex_lock(&pmic_lock);
	ret = regmap_read(map, adr, &old);
	if (!ret)
		ret = regmap_write(map, adr, (old & ~m) | ((val << shift) & m));
	mutex_unlock(&pmic_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6755_pmic_rmw);
