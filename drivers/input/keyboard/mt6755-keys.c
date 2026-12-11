// SPDX-License-Identifier: GPL-2.0-only
/*
 * mt6755-keys.c -- buttons for the Meizu M5 Note (MT6755 / MT6351).
 *
 * Two different pieces of hardware are involved on this board:
 *
 *  - POWER and HOME are wired to the MT6351 PMIC.  Their debounced state
 *    lives in MT6351_TOPSTATUS (0x220): bit1 = PWRKEY_DEB, bit2 =
 *    HOMEKEY_DEB, active low (1 = released, 0 = pressed).  The PMIC IRQ
 *    domain is disabled in this fork, so we poll the regmap of the pwrap
 *    (1000d000.pwrap) instead of using mtk-pmic-keys.
 *
 *  - VOLUME +/- are scanned by the MediaTek KPD block at 0x10010000.
 *    LK already enables it (KP_EN=1) and programs KP_SEL=0x1c70 (3x3
 *    matrix).  KP_MEM1 bit0/bit1 are the first two entries of the stock
 *    kpd-hw-init-map: 0x72 = KEY_VOLUMEDOWN, 0x73 = KEY_VOLUMEUP.
 *
 * This is a platform driver so that it is built together with the kernel
 * and can defer probing until the pwrap regmap is available.
 */

#include <linux/module.h>
#include <linux/io.h>
#include <linux/input.h>
#include <linux/regmap.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#define DRV_NAME "mt6755-keys"

/* KPD (keypad) MMIO registers, 16-bit */
#define KP_MEM1		0x04
#define KP_MEM5		0x14
#define KP_DEBOUNCE	0x18
#define KP_SEL		0x20
#define KP_EN		0x24

/* MT6351 PMIC registers, 16-bit, accessed through the pwrap regmap */
#define MT6351_TOPSTATUS	0x0220
#define PWRKEY_DEB_BIT		1
#define HOMEKEY_DEB_BIT		2

/* Hardware long-press reset (TOP_RST_MISC, vendor mt6351 reg 0x02B6).
 * The stock keypad HAL programs the same bits with
 * CONFIG_KPD_PMIC_LPRST_TD=3 (5 s) on this board. */
#define MT6351_TOP_RST_MISC	0x02b6
#define TOP_RST_HOMEKEY_EN	BIT(8)
#define TOP_RST_PWRKEY_EN	BIT(9)
#define TOP_RST_PWRRST_TMR_DIS	BIT(10)
#define TOP_RST_PWRKEY_TD	GENMASK(13, 12)

enum {
	KEY_IDX_POWER = 0,
	KEY_IDX_HOME,
	KEY_IDX_VOLDOWN,
	KEY_IDX_VOLUP,
	KEY_IDX_COUNT,
};

struct mtk_key_state {
	unsigned int code;
	bool pressed;		/* last reported state */
	bool candidate;		/* raw state seen in the current run */
	u8 stable;		/* consecutive samples agreeing with candidate */
	unsigned long events;	/* number of transitions reported */
};

struct mt6755_keys {
	struct device *dev;
	void __iomem *kp_base;
	struct regmap *regmap;
	struct input_dev *input;
	struct delayed_work work;
	struct dentry *debug_dir;
	struct mtk_key_state keys[KEY_IDX_COUNT];
	u16 mem[5];
	u16 kp_en;
	u16 kp_sel;
	u16 kp_debounce;
	u32 topstatus;
	u16 rst_misc;
	unsigned int poll_ms;
};

static unsigned int poll_ms = 20;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "polling interval in ms (default 20)");

/*
 * POWER/HOME can be handled by the mainline mtk-pmic-keys driver (PMIC
 * PWRKEY IRQs, needed for suspend wake).  When that driver owns them,
 * set poll_power=0 so this driver only reports volume keys and does not
 * duplicate KEY_POWER events.
 */
static bool lprst_enable;
/* DT opt-in: mediatek,long-press-reset; mediatek,long-press-td = <3>; */
module_param(lprst_enable, bool, 0644);
MODULE_PARM_DESC(lprst_enable, "Enable PMIC hardware long-press reset (default on)");

/* 0 -> 8 s, 1 -> 11 s, 2 -> 14 s, 3 -> 5 s (vendor encoding) */
static unsigned int lprst_td = 3;
module_param(lprst_td, uint, 0644);
MODULE_PARM_DESC(lprst_td, "PMIC long-press reset time: 0=8s 1=11s 2=14s 3=5s");

static bool poll_power = true;
module_param(poll_power, bool, 0644);
MODULE_PARM_DESC(poll_power, "Poll POWER/HOME via PMIC TOPSTATUS (default on)");

static int vol_down_bit = 0;
module_param(vol_down_bit, int, 0644);
MODULE_PARM_DESC(vol_down_bit, "KP_MEM1 bit for KEY_VOLUMEDOWN (default 0)");

static int vol_up_bit = 1;
module_param(vol_up_bit, int, 0644);
MODULE_PARM_DESC(vol_up_bit, "KP_MEM1 bit for KEY_VOLUMEUP (default 1)");

/* Two consecutive identical samples needed to accept a state change. */
static void update_key(struct mt6755_keys *k, int idx, bool raw)
{
	struct mtk_key_state *s = &k->keys[idx];

	if (raw == s->candidate) {
		if (s->stable < 2)
			s->stable++;
	} else {
		s->candidate = raw;
		s->stable = 1;
	}

	if (s->stable >= 2 && s->pressed != s->candidate) {
		s->pressed = s->candidate;
		input_report_key(k->input, s->code, s->pressed);
		s->events++;
	}
}

static void mt6755_keys_poll(struct work_struct *work)
{
	struct mt6755_keys *k = container_of(work, struct mt6755_keys, work.work);
	u32 top;
	int i;

	if (k->regmap && regmap_read(k->regmap, MT6351_TOPSTATUS, &top) == 0) {
		k->topstatus = top;
		if (poll_power) {
			update_key(k, KEY_IDX_POWER, !(top & BIT(PWRKEY_DEB_BIT)));
			update_key(k, KEY_IDX_HOME, !(top & BIT(HOMEKEY_DEB_BIT)));
		}
	}

	if (k->kp_base) {
		for (i = 0; i < 5; i++)
			k->mem[i] = readw(k->kp_base + KP_MEM1 + i * 2);
		k->kp_debounce = readw(k->kp_base + KP_DEBOUNCE);
		k->kp_en = readw(k->kp_base + KP_EN);
		k->kp_sel = readw(k->kp_base + KP_SEL);

		update_key(k, KEY_IDX_VOLDOWN,
			   !(k->mem[0] & BIT(vol_down_bit & 0xf)));
		update_key(k, KEY_IDX_VOLUP,
			   !(k->mem[0] & BIT(vol_up_bit & 0xf)));
	}

	input_sync(k->input);
	schedule_delayed_work(&k->work, msecs_to_jiffies(k->poll_ms));
}

static int keys_debug_show(struct seq_file *m, void *v)
{
	struct mt6755_keys *k = m->private;

	seq_printf(m, "topstatus   = 0x%04x  (pwr=%d home=%d)\n",
		   k->topstatus,
		   !(k->topstatus & BIT(PWRKEY_DEB_BIT)),
		   !(k->topstatus & BIT(HOMEKEY_DEB_BIT)));
	seq_printf(m, "rst_misc    = 0x%04x  (pwr_rst_en=%d td=%u tmr_dis=%d)\n",
		   k->rst_misc,
		   !!(k->rst_misc & TOP_RST_PWRKEY_EN),
		   (k->rst_misc >> 12) & 0x3,
		   !!(k->rst_misc & TOP_RST_PWRRST_TMR_DIS));
	seq_printf(m, "kp_en       = 0x%04x\n", k->kp_en);
	seq_printf(m, "kp_sel      = 0x%04x\n", k->kp_sel);
	seq_printf(m, "kp_debounce = 0x%04x\n", k->kp_debounce);
	seq_printf(m, "KP_MEM1..5  = 0x%04x 0x%04x 0x%04x 0x%04x 0x%04x\n",
		   k->mem[0], k->mem[1], k->mem[2], k->mem[3], k->mem[4]);
	seq_printf(m, "bits: mem1[bit%d]=voldown mem1[bit%d]=volup\n",
		   vol_down_bit & 0xf, vol_up_bit & 0xf);
	seq_printf(m, "keys: power=%d home=%d voldown=%d volup=%d\n",
		   k->keys[KEY_IDX_POWER].pressed,
		   k->keys[KEY_IDX_HOME].pressed,
		   k->keys[KEY_IDX_VOLDOWN].pressed,
		   k->keys[KEY_IDX_VOLUP].pressed);
	seq_printf(m, "events: power=%lu home=%lu voldown=%lu volup=%lu\n",
		   k->keys[KEY_IDX_POWER].events,
		   k->keys[KEY_IDX_HOME].events,
		   k->keys[KEY_IDX_VOLDOWN].events,
		   k->keys[KEY_IDX_VOLUP].events);
	return 0;
}

static int keys_debug_open(struct inode *inode, struct file *file)
{
	return single_open(file, keys_debug_show, inode->i_private);
}

static const struct file_operations keys_debug_fops = {
	.open = keys_debug_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static void mt6755_keys_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static int mt6755_keys_probe(struct platform_device *pdev)
{
	struct mt6755_keys *k;
	struct device_node *pwrap_np;
	struct platform_device *pwrap_pdev;
	struct resource *res;
	int ret, i;

	k = devm_kzalloc(&pdev->dev, sizeof(*k), GFP_KERNEL);
	if (!k)
		return -ENOMEM;
	k->dev = &pdev->dev;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	k->kp_base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(k->kp_base))
		return PTR_ERR(k->kp_base);

	/* The pwrap owns the regmap we need for TOPSTATUS.  It may still be
	 * probing when we are, so defer until its device and regmap exist. */
	pwrap_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6755-pwrap");
	if (!pwrap_np)
		return dev_err_probe(&pdev->dev, -ENODEV, "no mt6755-pwrap node\n");
	pwrap_pdev = of_find_device_by_node(pwrap_np);
	of_node_put(pwrap_np);
	if (!pwrap_pdev)
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "pwrap device not registered yet\n");
	k->regmap = dev_get_regmap(&pwrap_pdev->dev, NULL);
	put_device(&pwrap_pdev->dev);
	if (!k->regmap)
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "pwrap regmap not ready\n");

	/* Let a 5-second PWRKEY press reset the SoC even when the kernel
	 * itself is wedged (this is what the stock bootloader/HAL does).
	 * The board opts in through DT; the module parameter is an escape
	 * hatch for debugging. */
	if (lprst_enable ||
	    of_property_read_bool(pdev->dev.of_node,
				  "mediatek,long-press-reset")) {
		unsigned int td = lprst_td & 0x3;
		u32 val = 0;

		of_property_read_u32(pdev->dev.of_node,
				     "mediatek,long-press-td", &td);
		td &= 0x3;

		regmap_update_bits(k->regmap, MT6351_TOP_RST_MISC,
				   TOP_RST_PWRKEY_TD, td << 12);
		regmap_update_bits(k->regmap, MT6351_TOP_RST_MISC,
				   TOP_RST_PWRRST_TMR_DIS, 0);
		regmap_update_bits(k->regmap, MT6351_TOP_RST_MISC,
				   TOP_RST_HOMEKEY_EN, 0);
		regmap_update_bits(k->regmap, MT6351_TOP_RST_MISC,
				   TOP_RST_PWRKEY_EN, TOP_RST_PWRKEY_EN);
		if (regmap_read(k->regmap, MT6351_TOP_RST_MISC, &val))
			val = 0xffff;
		k->rst_misc = val;
		dev_info(&pdev->dev,
			 "PMIC long-press reset: td=%u TOP_RST_MISC=0x%04x\n",
			 td, val);
	}

	k->input = devm_input_allocate_device(&pdev->dev);
	if (!k->input)
		return -ENOMEM;
	k->input->name = "mt6755-keys";
	k->input->phys = "mt6755-keys/input0";
	k->input->id.bustype = BUS_HOST;
	k->input->id.vendor = 0x0001;
	k->input->id.product = 0x0001;
	k->input->id.version = 0x0001;
	set_bit(EV_KEY, k->input->evbit);

	k->keys[KEY_IDX_POWER].code = KEY_POWER;
	k->keys[KEY_IDX_HOME].code = KEY_HOME;
	k->keys[KEY_IDX_VOLDOWN].code = KEY_VOLUMEDOWN;
	k->keys[KEY_IDX_VOLUP].code = KEY_VOLUMEUP;
	for (i = 0; i < KEY_IDX_COUNT; i++)
		set_bit(k->keys[i].code, k->input->keybit);

	ret = input_register_device(k->input);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "input_register_device failed\n");

	k->poll_ms = poll_ms ? poll_ms : 20;
	k->debug_dir = debugfs_create_dir(DRV_NAME, NULL);
	if (!IS_ERR_OR_NULL(k->debug_dir)) {
		ret = devm_add_action_or_reset(&pdev->dev,
					       mt6755_keys_debugfs_remove,
					       k->debug_dir);
		if (ret)
			return ret;
		debugfs_create_file("raw", 0444, k->debug_dir, k,
				    &keys_debug_fops);
	}

	INIT_DELAYED_WORK(&k->work, mt6755_keys_poll);
	platform_set_drvdata(pdev, k);
	schedule_delayed_work(&k->work, 0);

	dev_info(&pdev->dev, "power/home via PMIC 0x220, volume via KPD, poll %u ms\n",
		 k->poll_ms);
	return 0;
}

static int mt6755_keys_remove(struct platform_device *pdev)
{
	struct mt6755_keys *k = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&k->work);
	return 0;
}

static const struct of_device_id mt6755_keys_of_match[] = {
	{ .compatible = "mediatek,mt6755-keys" },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, mt6755_keys_of_match);

static struct platform_driver mt6755_keys_driver = {
	.probe = mt6755_keys_probe,
	.remove = mt6755_keys_remove,
	.driver = {
		.name = DRV_NAME,
		.of_match_table = mt6755_keys_of_match,
	},
};
module_platform_driver(mt6755_keys_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Power/Home/Volume keys for MT6755 Meizu M5 Note");
