// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 SPM/PCM scaffolding.
 *
 * This is the first, deliberately read-only step of the SPM port: it
 * validates that the DRAM/PHY state left by the bootloader matches what
 * the vendor SPM firmware expects, and it parses the PCM blobs shipped
 * in /vendor/firmware.  It never writes an SPM register and never kicks
 * the PCM.
 *
 * The next step will add the PCM loader/kick behind an explicit debug
 * switch, together with the PMIC wrap and wakeup setup.
 */

#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <asm/unaligned.h>

#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184

/* struct pcm_desc fields that follow the code block (size..vec15) */
#define PCM_DESC_BYTES		72

struct mt6755_ddrphy_golden {
	u32 off;
	u32 val;
	u32 val1;
};

static const struct mt6755_ddrphy_golden mt6755_ddrphy_golden[] = {
	{ 0x5c0, 0x21271b1b, 0xffffffff },
	{ 0x5c4, 0x5096001e, 0xffffffff },
	{ 0x5c8, 0x9010f010, 0xffffffff },
	{ 0x5cc, 0x50101010, 0xffffffff },
	{ 0x640, 0x000220b1, 0x00022091 },
	{ 0x650, 0x00000018, 0xffffffff },
	{ 0x698, 0x00011e00, 0x00018030 },
};

static const char *const mt6755_pcm_fw[] = {
	"pcm_suspend.bin",
	"pcm_suspend_by_mp1.bin",
	"pcm_deepidle.bin",
	"pcm_deepidle_by_mp1.bin",
	"pcm_sodi_ddrdfs.bin",
	"pcm_sodi_ddrdfs_by_mp1.bin",
};

struct mt6755_pcm_info {
	const char *name;
	const struct firmware *fw;
	u16 words;
	u16 desc_size;
	u8 sess;
	u8 replace;
	u16 addr_2nd;
	const char *version;
};

struct mt6755_spm {
	struct device *dev;
	struct regmap *spm;
	void __iomem *ddrphy;
	struct dentry *root;
	struct mt6755_pcm_info pcm[ARRAY_SIZE(mt6755_pcm_fw)];
};

/* Firmware format: u16 words, words*4 bytes of code, 32-byte pcm_desc
 * (size/sess/replace/addr_2nd/reserved + vec0..vec5), then the version. */
static void mt6755_parse_pcm(struct mt6755_spm *spm, struct mt6755_pcm_info *p)
{
	const u8 *d = p->fw->data;
	size_t code, off;
	u16 words;

	if (p->fw->size < 2)
		goto bad;

	words = get_unaligned_le16(d);
	code = (size_t)words * 4;
	off = 2 + code;
	if (!words || off + PCM_DESC_BYTES > p->fw->size)
		goto bad;

	p->words = words;
	p->desc_size = get_unaligned_le16(d + off);
	p->sess = d[off + 2];
	p->replace = d[off + 3];
	p->addr_2nd = get_unaligned_le16(d + off + 4);

	/* The loader treats the tail as a NUL-terminated version string. */
	if (off + PCM_DESC_BYTES < p->fw->size) {
		const char *v = (const char *)d + off + PCM_DESC_BYTES;

		p->version = v;
	}
	return;

bad:
	dev_warn(spm->dev, "%s: unexpected PCM firmware layout (%zu bytes)\n",
		 p->name, p->fw->size);
}

static int golden_show(struct seq_file *s, void *unused)
{
	struct mt6755_spm *spm = s->private;
	unsigned int i, ok = 0;
	u32 pwr, pwr2;

	if (!spm->ddrphy) {
		seq_puts(s, "DDRPHY not mapped\n");
		return 0;
	}

	regmap_read(spm->spm, SPM_PWR_STATUS, &pwr);
	regmap_read(spm->spm, SPM_PWR_STATUS_2ND, &pwr2);
	seq_printf(s, "PWR_STATUS=0x%08x PWR_STATUS_2ND=0x%08x\n", pwr, pwr2);

	for (i = 0; i < ARRAY_SIZE(mt6755_ddrphy_golden); i++) {
		const struct mt6755_ddrphy_golden *g = &mt6755_ddrphy_golden[i];
		u32 v = readl(spm->ddrphy + g->off);
		bool match = v == g->val || v == g->val1;

		ok += match;
		seq_printf(s, "0x%03x = 0x%08x expected 0x%08x/0x%08x %s\n",
			   g->off, v, g->val, g->val1, match ? "OK" : "MISMATCH");
	}
	seq_printf(s, "%u/%zu match\n", ok, ARRAY_SIZE(mt6755_ddrphy_golden));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(golden);

static int pcm_show(struct seq_file *s, void *unused)
{
	struct mt6755_spm *spm = s->private;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++) {
		struct mt6755_pcm_info *p = &spm->pcm[i];

		if (!p->fw) {
			seq_printf(s, "%-28s not loaded\n", p->name);
			continue;
		}
		seq_printf(s, "%-28s size=%-5zu words=%-5u desc=%u sess=%u "
			   "replace=%u addr2nd=0x%x version=%s\n",
			   p->name, p->fw->size, p->words, p->desc_size,
			   p->sess, p->replace, p->addr_2nd,
			   p->version ? p->version : "?");
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pcm);

static int mt6755_spm_probe(struct platform_device *pdev)
{
	struct mt6755_spm *spm;
	struct device *parent = pdev->dev.parent;
	struct device_node *np;
	unsigned int loaded = 0;
	int i, ret;

	spm = devm_kzalloc(&pdev->dev, sizeof(*spm), GFP_KERNEL);
	if (!spm)
		return -ENOMEM;
	spm->dev = &pdev->dev;

	if (!parent || !parent->of_node)
		return -ENODEV;

	spm->spm = syscon_node_to_regmap(parent->of_node);
	if (IS_ERR(spm->spm))
		return dev_err_probe(&pdev->dev, PTR_ERR(spm->spm),
				     "no parent syscon regmap\n");

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6755-ddrphy");
	if (np) {
		spm->ddrphy = of_iomap(np, 0);
		of_node_put(np);
	}
	if (!spm->ddrphy)
		dev_warn(&pdev->dev, "DDRPHY node missing, golden check off\n");

	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++) {
		struct mt6755_pcm_info *p = &spm->pcm[i];

		p->name = mt6755_pcm_fw[i];
		ret = request_firmware_direct(&p->fw, p->name, &pdev->dev);
		if (ret) {
			dev_dbg(&pdev->dev, "%s not available: %d\n",
				p->name, ret);
			p->fw = NULL;
			continue;
		}
		mt6755_parse_pcm(spm, p);
		loaded++;
	}

	spm->root = debugfs_create_dir("mt6755-spm", NULL);
	debugfs_create_file("golden", 0444, spm->root, spm, &golden_fops);
	debugfs_create_file("pcm", 0444, spm->root, spm, &pcm_fops);

	platform_set_drvdata(pdev, spm);
	dev_info(&pdev->dev, "read-only SPM scaffolding ready, %u PCM blobs\n",
		 loaded);
	return 0;
}

static int mt6755_spm_remove(struct platform_device *pdev)
{
	struct mt6755_spm *spm = platform_get_drvdata(pdev);
	unsigned int i;

	debugfs_remove_recursive(spm->root);
	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++)
		if (spm->pcm[i].fw)
			release_firmware(spm->pcm[i].fw);
	if (spm->ddrphy)
		iounmap(spm->ddrphy);
	return 0;
}

static const struct of_device_id mt6755_spm_of_match[] = {
	{ .compatible = "mediatek,mt6755-spm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6755_spm_of_match);

static struct platform_driver mt6755_spm_driver = {
	.probe = mt6755_spm_probe,
	.remove = mt6755_spm_remove,
	.driver = {
		.name = "mt6755-spm",
		.of_match_table = mt6755_spm_of_match,
	},
};
module_platform_driver(mt6755_spm_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6755 SPM/PCM scaffolding (read-only)");
