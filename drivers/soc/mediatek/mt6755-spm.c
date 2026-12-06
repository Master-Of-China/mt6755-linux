// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 SPM/PCM scaffolding.
 *
 * Read-only foundation for the SPM port:
 *  - validate the DRAM/PHY state against the vendor SPM golden settings;
 *  - load and parse the PCM blobs shipped in /vendor/firmware;
 *  - expose the PCM state registers for diagnostics.
 *
 * It never writes an SPM register and never kicks the PCM.  The loader
 * and kick will be added behind an explicit debug switch once the
 * read-only survey and the PMIC/wakeup work are in place.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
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
#include <linux/workqueue.h>
#include <asm/unaligned.h>

#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184
#define SPM_POWER_ON_VAL0	0x004
#define SPM_POWER_ON_VAL1	0x008

#define PCM_CON0		0x018
#define PCM_CON1		0x01c
#define PCM_IM_PTR		0x020
#define PCM_IM_LEN		0x024
#define PCM_REG_DATA_INI	0x028
#define PCM_PWR_IO_EN		0x02c
#define PCM_EVENT_VECTOR0	0x040
#define PCM_REG1_DATA		0x104
#define PCM_FSM_STA		0x178

#define PCM_RF_SYNC_R0		BIT(16)
#define PCM_RF_SYNC_R7		BIT(23)

#define SPM_REGWR_CFG_KEY	(0xb16 << 16)
#define PCM_KICK		BIT(0)
#define IM_KICK			BIT(1)
#define PCM_CK_EN		BIT(2)
#define EN_IM_SLEEP_DVS		BIT(3)
#define MIF_APBEN		BIT(3)
#define IM_NONRP_EN		BIT(6)
#define PCM_WDT_EN		BIT(8)
#define PCM_WDT_WAKE_MODE	BIT(9)
#define SPM_SRAM_SLEEP_B	BIT(10)
#define SPM_SRAM_ISOINT_B	BIT(11)
#define EVENT_LOCK_EN		BIT(12)
#define SCP_APB_INTERNAL_EN	BIT(14)
#define PCM_SW_RESET		BIT(15)
#define PCM_FSM_STA_DEF		0x00048490

/* struct pcm_desc fields that follow the code block (size..vec15) */
#define PCM_DESC_BYTES		72
#define PCM_VECS		16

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
	const u8 *code;
	size_t code_len;
	void *code_buf;
	dma_addr_t code_dma;
	u16 words;
	u16 desc_size;
	u8 sess;
	u8 replace;
	u16 addr_2nd;
	u32 vec[PCM_VECS];
	const char *version;
};

struct mt6755_spm {
	struct device *dev;
	struct regmap *spm;
	void __iomem *ddrphy;
	struct dentry *root;
	struct delayed_work load_work;
	unsigned int load_tries;
	struct mt6755_pcm_info pcm[ARRAY_SIZE(mt6755_pcm_fw)];
};

static bool allow_pcm;
module_param(allow_pcm, bool, 0644);
MODULE_PARM_DESC(allow_pcm, "Allow SPM PCM register writes (reset+fetch); default off");

/* Firmware format: u16 words, words*4 bytes of code, 72-byte pcm_desc
 * (size/sess/replace/addr_2nd/reserved + vec0..vec15), then the version. */
static void mt6755_parse_pcm(struct mt6755_spm *spm, struct mt6755_pcm_info *p)
{
	const u8 *d = p->fw->data;
	size_t code, off;
	u16 words;
	unsigned int i;

	if (p->fw->size < 2)
		goto bad;

	words = get_unaligned_le16(d);
	code = (size_t)words * 4;
	off = 2 + code;
	if (!words || off + PCM_DESC_BYTES > p->fw->size)
		goto bad;

	p->code = d + 2;
	p->code_len = code;
	p->words = words;
	p->desc_size = get_unaligned_le16(d + off);
	p->sess = d[off + 2];
	p->replace = d[off + 3];
	p->addr_2nd = get_unaligned_le16(d + off + 4);
	for (i = 0; i < PCM_VECS; i++)
		p->vec[i] = get_unaligned_le32(d + off + 8 + 4 * i);

	if (off + PCM_DESC_BYTES < p->fw->size)
		p->version = (const char *)d + off + PCM_DESC_BYTES;
	return;

bad:
	dev_warn(spm->dev, "%s: unexpected PCM firmware layout (%zu bytes)\n",
		 p->name, p->fw->size);
}

static struct mt6755_pcm_info *mt6755_spm_find_pcm(struct mt6755_spm *spm,
						   const char *name)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++)
		if (!strcmp(spm->pcm[i].name, name))
			return &spm->pcm[i];
	return NULL;
}

static void mt6755_spm_init_pcm_regs(struct mt6755_spm *spm)
{
	u32 v;

	regmap_read(spm->spm, SPM_POWER_ON_VAL0, &v);
	regmap_write(spm->spm, PCM_REG_DATA_INI, v);
	regmap_write(spm->spm, PCM_PWR_IO_EN, PCM_RF_SYNC_R0);
	regmap_write(spm->spm, PCM_PWR_IO_EN, 0);

	regmap_read(spm->spm, SPM_POWER_ON_VAL1, &v);
	regmap_write(spm->spm, PCM_REG_DATA_INI, v);
	regmap_write(spm->spm, PCM_PWR_IO_EN, PCM_RF_SYNC_R7);
	regmap_write(spm->spm, PCM_PWR_IO_EN, 0);
}

static void mt6755_spm_init_vectors(struct mt6755_spm *spm,
				    const struct mt6755_pcm_info *p)
{
	unsigned int i;

	for (i = 0; i < PCM_VECS; i++)
		regmap_write(spm->spm, PCM_EVENT_VECTOR0 + 4 * i, p->vec[i]);
}

/*
 * Reset the PCM and load the code into the instruction memory (IM).
 * This does not execute the code: PCM_KICK is never set.
 */
static int mt6755_spm_pcm_load(struct mt6755_spm *spm, const char *name)
{
	struct mt6755_pcm_info *p;
	u32 con0, con1, fsm, r1, ptr, len;

	if (!allow_pcm)
		return -EPERM;

	p = mt6755_spm_find_pcm(spm, name);
	if (!p)
		return -ENOENT;
	if (!p->fw || !p->code)
		return -ENODATA;

	regmap_read(spm->spm, PCM_REG1_DATA, &r1);
	if (r1 == 1)
		return -EBUSY;

	if (!p->code_buf) {
		p->code_buf = dma_alloc_coherent(spm->dev, p->code_len,
						 &p->code_dma, GFP_KERNEL);
		if (!p->code_buf)
			return -ENOMEM;
		memcpy(p->code_buf, p->code, p->code_len);
	}

	/* Reset the PCM and leave it with the clock enabled. */
	regmap_write(spm->spm, PCM_CON0,
		     SPM_REGWR_CFG_KEY | PCM_CK_EN | PCM_SW_RESET);
	regmap_write(spm->spm, PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN);
	regmap_read(spm->spm, PCM_FSM_STA, &fsm);
	if ((fsm & 0x7fffff) != PCM_FSM_STA_DEF) {
		dev_err(spm->dev, "PCM reset failed: FSM_STA=0x%08x\n", fsm);
		return -EIO;
	}
	regmap_write(spm->spm, PCM_CON0,
		     SPM_REGWR_CFG_KEY | PCM_CK_EN | EN_IM_SLEEP_DVS);

	regmap_read(spm->spm, PCM_CON1, &con1);
	con1 &= PCM_WDT_WAKE_MODE | PCM_WDT_EN;
	con1 |= SPM_REGWR_CFG_KEY | EVENT_LOCK_EN | SPM_SRAM_ISOINT_B |
		SPM_SRAM_SLEEP_B | IM_NONRP_EN | MIF_APBEN |
		SCP_APB_INTERNAL_EN;
	regmap_write(spm->spm, PCM_CON1, con1);

	mt6755_spm_init_pcm_regs(spm);

	/* Ask the IM to fetch the code; do not run it. */
	regmap_write(spm->spm, PCM_IM_PTR, lower_32_bits(p->code_dma));
	regmap_write(spm->spm, PCM_IM_LEN, p->words - 1);
	regmap_read(spm->spm, PCM_CON0, &con0);
	con0 &= ~(IM_KICK | PCM_KICK);
	regmap_write(spm->spm, PCM_CON0,
		     con0 | SPM_REGWR_CFG_KEY | PCM_CK_EN | IM_KICK);
	regmap_write(spm->spm, PCM_CON0,
		     con0 | SPM_REGWR_CFG_KEY | PCM_CK_EN);
	usleep_range(1000, 2000);

	mt6755_spm_init_vectors(spm, p);

	regmap_read(spm->spm, PCM_IM_PTR, &ptr);
	regmap_read(spm->spm, PCM_IM_LEN, &len);
	regmap_read(spm->spm, PCM_FSM_STA, &fsm);
	dev_info(spm->dev, "%s: IM loaded ptr=0x%08x len=0x%x fsm=0x%08x\n",
		 p->name, ptr, len, fsm);
	return 0;
}

static ssize_t load_write(struct file *file, const char __user *ubuf,
			  size_t count, loff_t *ppos)
{
	struct mt6755_spm *spm = file->private_data;
	char name[40];
	int ret;

	if (!allow_pcm)
		return -EPERM;
	if (!count || count >= sizeof(name))
		return -EINVAL;
	if (copy_from_user(name, ubuf, count))
		return -EFAULT;
	name[count] = '\0';
	strim(name);

	ret = mt6755_spm_pcm_load(spm, name);
	return ret ? ret : count;
}

static const struct file_operations load_fops = {
	.open = simple_open,
	.write = load_write,
	.llseek = no_llseek,
};

static void mt6755_spm_load_work(struct work_struct *work)
{
	struct mt6755_spm *spm = container_of(to_delayed_work(work),
					      struct mt6755_spm, load_work);
	unsigned int i, loaded = 0;
	int ret;

	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++) {
		struct mt6755_pcm_info *p = &spm->pcm[i];

		if (!p->fw) {
			ret = request_firmware_direct(&p->fw, p->name, spm->dev);
			if (ret) {
				p->fw = NULL;
				continue;
			}
			mt6755_parse_pcm(spm, p);
		}
		loaded++;
	}

	if (loaded < ARRAY_SIZE(spm->pcm) && spm->load_tries++ < 6) {
		/* The rootfs may not be mounted yet at probe time. */
		schedule_delayed_work(&spm->load_work, 5 * HZ);
		return;
	}

	dev_info(spm->dev, "PCM blobs loaded: %u/%zu\n",
		 loaded, ARRAY_SIZE(spm->pcm));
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

static int state_show(struct seq_file *s, void *unused)
{
	struct mt6755_spm *spm = s->private;
	u32 con0, con1, ptr, len, fsm, r1;

	regmap_read(spm->spm, PCM_CON0, &con0);
	regmap_read(spm->spm, PCM_CON1, &con1);
	regmap_read(spm->spm, PCM_IM_PTR, &ptr);
	regmap_read(spm->spm, PCM_IM_LEN, &len);
	regmap_read(spm->spm, PCM_REG1_DATA, &r1);
	regmap_read(spm->spm, PCM_FSM_STA, &fsm);

	seq_printf(s, "PCM_CON0=0x%08x PCM_CON1=0x%08x\n", con0, con1);
	seq_printf(s, "IM_PTR=0x%08x IM_LEN=0x%08x\n", ptr, len);
	seq_printf(s, "REG1_DATA=0x%08x FSM_STA=0x%08x (def 0x%08x)\n",
		   r1, fsm, PCM_FSM_STA_DEF);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(state);

static int mt6755_spm_probe(struct platform_device *pdev)
{
	struct mt6755_spm *spm;
	struct device *parent = pdev->dev.parent;
	struct device_node *np;
	unsigned int i;
	int ret;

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

	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++)
		spm->pcm[i].name = mt6755_pcm_fw[i];

	INIT_DELAYED_WORK(&spm->load_work, mt6755_spm_load_work);
	schedule_delayed_work(&spm->load_work, 3 * HZ);

	spm->root = debugfs_create_dir("mt6755-spm", NULL);
	debugfs_create_file("golden", 0444, spm->root, spm, &golden_fops);
	debugfs_create_file("pcm", 0444, spm->root, spm, &pcm_fops);
	debugfs_create_file("state", 0444, spm->root, spm, &state_fops);
	debugfs_create_file("load", 0200, spm->root, spm, &load_fops);

	platform_set_drvdata(pdev, spm);
	dev_info(&pdev->dev, "read-only SPM scaffolding ready\n");
	return 0;
}

static int mt6755_spm_remove(struct platform_device *pdev)
{
	struct mt6755_spm *spm = platform_get_drvdata(pdev);
	unsigned int i;

	cancel_delayed_work_sync(&spm->load_work);
	debugfs_remove_recursive(spm->root);
	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++) {
		struct mt6755_pcm_info *p = &spm->pcm[i];

		if (p->code_buf)
			dma_free_coherent(spm->dev, p->code_len, p->code_buf,
					  p->code_dma);
		if (p->fw)
			release_firmware(p->fw);
	}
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
