// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only parser for MediaTek MT6755 modem images (md1rom/md1dsp/md1arm7).
 *
 * This driver only reads partition headers and exposes the parsed layout via
 * sysfs.  It does not power on the modem, does not copy firmware into the
 * reserved CCCI memory and never writes to nvram/nvdata.
 *
 * Image format (from stock ccci_util_lib_load_img.c):
 *   GFH: 512 bytes at offset 0, magic 0x58881688, dsize = payload size.
 *   The next image header starts at 512 + dsize (with alignment padding).
 *   CHECK_HEADER: 344 bytes at the end of the payload, magic "CHECK_HEADER".
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/device.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#define MD1_IMG_MAGIC		0x58881688
#define MD1_EXT_MAGIC		0x58891689
#define MD1_GFH_SIZE		512
#define MD1_CHECK_HDR_SIZE	344
#define MD1_CHECK_MAGIC		"CHECK_HEADER"
#define MD1_CMA_SIZE		0x05000000 /* 80 MiB: enough for md1rom+dsp+arm7 offsets */

/* MT6351 PMIC registers used by stock md1_pmic_setting_on/off(). */
#define PMIC_VMODEM_EN		0x062c
#define PMIC_VMODEM_VOSEL_CTRL	0x0628
#define PMIC_VMODEM_VOSEL_ON	0x0632
#define PMIC_VMODEM_VSLEEP_EN	0x063a
#define PMIC_VMD1_EN		0x0640
#define PMIC_VMD1_VOSEL_CTRL	0x063c
#define PMIC_VMD1_VSLEEP_EN	0x064e
#define PMIC_VSRAM_MD_EN	0x0654
#define PMIC_VSRAM_MD_VOSEL_CTRL 0x0650
#define PMIC_VSRAM_MD_VOSEL_ON	0x065a
#define PMIC_VSRAM_MD_VSLEEP_EN	0x0662

/* Stock PMIC setup leaves the RF PA buck (VPA) enabled.  Its analog/DVS/
 * over-current trims are programmed before VPA_CON2 enables the rail.
 * Without this the modem can decode cells and run PRACH in firmware, but
 * the PA has no supply so nothing reaches the base station (RACH timeout
 * and GSM attach failure). */
#define PMIC_VPA_ANA_CON1	0x04dc
#define PMIC_VPA_ANA_CON3	0x04e0
#define PMIC_VPA_ANA_CON4	0x04e2
#define PMIC_BUCK_DLC_VPA_CON1	0x0410
#define PMIC_BUCK_DVS_VPA_CON0	0x0414
#define PMIC_BUCK_OC_CON2	0x0422
#define PMIC_BUCK_OC_VPA_CON0	0x0436
#define PMIC_BUCK_VPA_CON2	0x0690
#define PMIC_BUCK_VPA_CON3	0x0692

/* MD boot status registers (read-only diagnostics). */
#define MD1_CFG_BOOT_STATS0	0x20000070
#define MD1_CFG_BOOT_STATS1	0x20000074
#define MD_PC_MONITOR_BASE	0x10473000

extern int mt6755_pmic_read(u16 adr, u16 *val);
extern int mt6755_pmic_write(u16 adr, u16 val);
extern int mt6755_pmic_rmw(u16 adr, u16 mask, int shift, u16 val);

static u16 md1_vsram_vosel_on = 0x50;
module_param(md1_vsram_vosel_on, ushort, 0444);
MODULE_PARM_DESC(md1_vsram_vosel_on,
		 "VSRAM_MD VOSEL_ON for E2 (0x50); use 0x40 for E1");

static char *md1rom_path = "/dev/mmcblk0p15";
static char *md1dsp_path = "/dev/mmcblk0p16";
static char *md1arm7_path = "/dev/mmcblk0p17";
static char *md3rom_path = "/dev/mmcblk0p18";

module_param(md1rom_path, charp, 0444);
MODULE_PARM_DESC(md1rom_path, "partition containing md1rom");
module_param(md1dsp_path, charp, 0444);
MODULE_PARM_DESC(md1dsp_path, "partition containing md1dsp");
module_param(md1arm7_path, charp, 0444);
MODULE_PARM_DESC(md1arm7_path, "partition containing md1arm7");
module_param(md3rom_path, charp, 0444);
MODULE_PARM_DESC(md3rom_path, "partition containing md3rom (parsed for reference)");

struct md1_gfh {
	u32 magic;
	u32 dsize;
	char name[32];
	u32 maddr;
	u32 mode;
	u32 ext_magic;
	u32 hdr_size;
	u32 hdr_version;
	u32 img_type;
	u32 img_list_end;
	u32 align_size;
	u32 dsize_ext;
	u32 maddr_ext;
} __packed;

struct md1_check_header {
	char magic[12];
	u32 verno;
	u32 product_ver;
	u32 image_type;
	char platform[16];
	char build_time[64];
	char build_ver[64];
	u8 bind_sys_id;
	u8 ext_attr;
	u8 reserved[2];
	u32 mem_size;
	u32 md_img_size;
	u32 rpc_sec_mem_addr;
	u32 dsp_offset;
	u32 dsp_size;
	u32 region_num;
	struct {
		u32 offset;
		u32 size;
	} region[8];
	u32 domain_attr[4];
	u32 arm7_offset;
	u32 arm7_size;
	u8 reserved_1[56];
	u32 size;
} __packed;

struct md1_image_info {
	struct kobj_attribute attr;
	const char *path;
	const char *label;
	bool valid;
	char name[32];
	u32 dsize;
	u32 hdr_version;
	u32 image_type;
	char platform[16];
	char build_time[64];
	u32 mem_size;
	u32 md_img_size;
	u32 dsp_offset;
	u32 dsp_size;
	u32 arm7_offset;
	u32 arm7_size;
	u32 region_num;
	u32 region_offset[8];
	u32 region_size[8];
};

static struct md1_image_info md1_images[4] = {
	{ .path = NULL, .label = "md1rom" },
	{ .path = NULL, .label = "md1dsp" },
	{ .path = NULL, .label = "md1arm7" },
	{ .path = NULL, .label = "md3rom" },
};

static struct kobject *md1_kobj;
static DEFINE_MUTEX(md1_parse_lock);
static struct platform_device *md1_dma_pdev;

struct md1_loader {
	phys_addr_t base;
	dma_addr_t dma_handle;
	size_t size;
	void *virt;
	bool loaded;
	bool from_cma;
	const char *source;
};

static struct md1_loader md1_loader;

static ssize_t read_at(struct file *filp, void *buf, size_t len, loff_t off)
{
	loff_t pos = off;

	return kernel_read(filp, buf, len, &pos);
}

static int parse_one(struct md1_image_info *info, const char *path, bool need_check)
{
	struct md1_gfh gfh;
	struct md1_check_header ch;
	struct file *filp;
	loff_t tail_off;
	ssize_t ret;

	{
		struct kobj_attribute saved_attr = info->attr;
		const char *saved_label = info->label;

		memset(info, 0, sizeof(*info));
		info->attr = saved_attr;
		info->label = saved_label;
	}
	info->path = path;

	filp = filp_open(path, O_RDONLY | O_CLOEXEC, 0);
	if (IS_ERR(filp)) {
		pr_err("md1_image: cannot open %s (%ld)\n", path, PTR_ERR(filp));
		return PTR_ERR(filp);
	}

	ret = read_at(filp, &gfh, sizeof(gfh), 0);
	if (ret != sizeof(gfh)) {
		pr_err("md1_image: short GFH read from %s (%zd)\n", path, ret);
		ret = -EIO;
		goto out;
	}

	if (le32_to_cpu(gfh.magic) != MD1_IMG_MAGIC ||
	    le32_to_cpu(gfh.ext_magic) != MD1_EXT_MAGIC ||
	    le32_to_cpu(gfh.hdr_size) != MD1_GFH_SIZE) {
		pr_err("md1_image: bad GFH in %s: magic=%08x ext=%08x hdr=%u\n",
		       path, le32_to_cpu(gfh.magic), le32_to_cpu(gfh.ext_magic),
		       le32_to_cpu(gfh.hdr_size));
		ret = -EINVAL;
		goto out;
	}

	info->dsize = le32_to_cpu(gfh.dsize);
	strscpy(info->name, gfh.name, sizeof(info->name));

	/* Only md1rom carries the CHECK_HEADER; DSP/ARM7/MD3 are plain GFH. */
	if (!need_check) {
		info->valid = true;
		pr_info("md1_image: %s: %s dsize=0x%x (GFH only)\n",
			info->label, info->name, info->dsize);
		ret = 0;
		goto out;
	}

	/*
	 * The CHECK_HEADER is the last 344 bytes of the payload; its own last
	 * u32 stores its size.  Stock ccci_util uses parse_addr[-1] for that.
	 */
	if (info->dsize < MD1_CHECK_HDR_SIZE) {
		pr_err("md1_image: %s payload too small (%u)\n", path, info->dsize);
		ret = -EINVAL;
		goto out;
	}
	tail_off = MD1_GFH_SIZE + info->dsize - MD1_CHECK_HDR_SIZE;
	ret = read_at(filp, &ch, sizeof(ch), tail_off);
	if (ret != sizeof(ch)) {
		pr_err("md1_image: short CHECK_HEADER read from %s (%zd)\n", path, ret);
		ret = -EIO;
		goto out;
	}

	if (memcmp(ch.magic, MD1_CHECK_MAGIC, sizeof(ch.magic))) {
		pr_err("md1_image: no CHECK_HEADER at %llu in %s\n",
		       (unsigned long long)tail_off, path);
		ret = -EINVAL;
		goto out;
	}

	if (le32_to_cpu(ch.verno) != 5 || le32_to_cpu(ch.size) != MD1_CHECK_HDR_SIZE) {
		pr_err("md1_image: unsupported CHECK_HEADER version %u size %u in %s\n",
		       le32_to_cpu(ch.verno), le32_to_cpu(ch.size), path);
		ret = -EINVAL;
		goto out;
	}

	if (ch.bind_sys_id != 1) {
		pr_err("md1_image: %s is bound to MD%u, not MD1\n", path, ch.bind_sys_id);
		ret = -EINVAL;
		goto out;
	}

	info->valid = true;
	info->hdr_version = le32_to_cpu(ch.verno);
	info->image_type = le32_to_cpu(ch.image_type);
	memcpy(info->platform, ch.platform, sizeof(info->platform));
	info->platform[sizeof(info->platform) - 1] = '\0';
	memcpy(info->build_time, ch.build_time, sizeof(info->build_time));
	info->build_time[sizeof(info->build_time) - 1] = '\0';
	info->mem_size = le32_to_cpu(ch.mem_size);
	info->md_img_size = le32_to_cpu(ch.md_img_size);
	info->dsp_offset = le32_to_cpu(ch.dsp_offset);
	info->dsp_size = le32_to_cpu(ch.dsp_size);
	info->arm7_offset = le32_to_cpu(ch.arm7_offset);
	info->arm7_size = le32_to_cpu(ch.arm7_size);
	info->region_num = le32_to_cpu(ch.region_num);
	for (ret = 0; ret < 8; ret++) {
		info->region_offset[ret] = le32_to_cpu(ch.region[ret].offset);
		info->region_size[ret] = le32_to_cpu(ch.region[ret].size);
	}

	pr_info("md1_image: %s: %s dsize=0x%x mem=0x%x build=%s\n",
		info->label, info->name, info->dsize, info->mem_size,
		info->build_time);

	ret = 0;
out:
	fput(filp);
	return ret;
}

static int parse_all(void)
{
	int i, ret = 0;

	md1_images[0].path = md1rom_path;
	md1_images[1].path = md1dsp_path;
	md1_images[2].path = md1arm7_path;
	md1_images[3].path = md3rom_path;

	for (i = 0; i < 4; i++) {
		int r = parse_one(&md1_images[i], md1_images[i].path, i == 0);
		if (r && !ret)
			ret = r;
	}
	return ret;
}

static int copy_payload(const char *path, void __iomem *dst, size_t len)
{
	struct file *filp;
	void *buf;
	loff_t pos = MD1_GFH_SIZE;
	size_t done = 0;
	ssize_t r;
	int ret = 0;

	buf = kmalloc(SZ_1M, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	filp = filp_open(path, O_RDONLY | O_CLOEXEC, 0);
	if (IS_ERR(filp)) {
		ret = PTR_ERR(filp);
		goto out_buf;
	}

	while (done < len) {
		size_t chunk = min_t(size_t, len - done, SZ_1M);

		r = kernel_read(filp, buf, chunk, &pos);
		if (r <= 0) {
			pr_err("md1_image: read %s failed at 0x%zx (%zd)\n",
			       path, done, r);
			ret = r ? (int)r : -EIO;
			goto out_file;
		}
		memcpy_toio(dst + done, buf, r);
		done += r;
	}

out_file:
	fput(filp);
out_buf:
	kfree(buf);
	return ret;
}

int md1_image_load(void);

static int load_images(void)
{
	struct md1_image_info *rom = &md1_images[0];
	struct md1_image_info *dsp = &md1_images[1];
	struct md1_image_info *arm7 = &md1_images[2];
	int ret;

	if (!md1_loader.virt) {
		pr_err("md1_image: no reserved memory for MD1 (DT node missing?)\n");
		return -ENODEV;
	}
	if (md1_loader.loaded)
		return -EBUSY;

	ret = parse_all();
	if (ret)
		return ret;
	if (!rom->valid || !dsp->valid || !arm7->valid)
		return -EINVAL;

	if (rom->md_img_size > md1_loader.size ||
	    rom->dsp_offset + rom->dsp_size > md1_loader.size ||
	    rom->arm7_offset + rom->arm7_size > md1_loader.size) {
		pr_err("md1_image: layout exceeds reserved memory 0x%zx\n",
		       md1_loader.size);
		return -EINVAL;
	}

	/* Clear only the regions we are about to fill. */
	memset_io(md1_loader.virt, 0, rom->md_img_size);
	if (rom->dsp_size)
		memset_io(md1_loader.virt + rom->dsp_offset, 0, rom->dsp_size);
	if (rom->arm7_size)
		memset_io(md1_loader.virt + rom->arm7_offset, 0, rom->arm7_size);

	ret = copy_payload(rom->path, md1_loader.virt, rom->md_img_size);
	if (ret)
		return ret;
	if (rom->dsp_size && rom->dsp_offset) {
		ret = copy_payload(dsp->path, md1_loader.virt + rom->dsp_offset,
				   min_t(size_t, dsp->dsize, rom->dsp_size));
		if (ret)
			return ret;
	}
	if (rom->arm7_size && rom->arm7_offset) {
		ret = copy_payload(arm7->path, md1_loader.virt + rom->arm7_offset,
				   min_t(size_t, arm7->dsize, rom->arm7_size));
		if (ret)
			return ret;
	}

	md1_loader.loaded = true;
	pr_info("md1_image: loaded MD1 images into 0x%llx..0x%llx (not started)\n",
		(unsigned long long)md1_loader.base,
		(unsigned long long)(md1_loader.base + md1_loader.size));
	return 0;
}

int md1_image_load(void)
{
	int ret;

	mutex_lock(&md1_parse_lock);
	ret = load_images();
	mutex_unlock(&md1_parse_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(md1_image_load);

/* Force a reload: the modem can be power-cycled, so the same reserved
 * memory has to be filled again from the md1rom/md1dsp/md1arm7
 * partitions. */
int md1_image_reload(void)
{
	int ret;

	mutex_lock(&md1_parse_lock);
	md1_loader.loaded = false;
	ret = load_images();
	mutex_unlock(&md1_parse_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(md1_image_reload);

size_t md1_image_payload_size(void)
{
	return md1_images[0].valid ? md1_images[0].md_img_size : 0;
}
EXPORT_SYMBOL_GPL(md1_image_payload_size);

phys_addr_t md1_image_base(void)
{
	return md1_loader.base;
}
EXPORT_SYMBOL_GPL(md1_image_base);

size_t md1_image_size(void)
{
	return md1_loader.size;
}
EXPORT_SYMBOL_GPL(md1_image_size);

void *md1_image_virt(void)
{
	return md1_loader.virt;
}
EXPORT_SYMBOL_GPL(md1_image_virt);

static int pmic_set(u16 adr, u16 mask, int shift, u16 val)
{
	int ret = mt6755_pmic_rmw(adr, mask, shift, val);

	if (ret)
		pr_err("md1_image: PMIC 0x%04x write failed (%d)\n", adr, ret);
	return ret;
}

int md1_image_vpa_enable(void)
{
	static const u16 vpa_init[][2] = {
		{ PMIC_BUCK_DLC_VPA_CON1, 0x0801 },
		{ PMIC_BUCK_DVS_VPA_CON0, 0xf031 },
		{ PMIC_BUCK_OC_CON2, 0x0080 },
		{ PMIC_BUCK_OC_VPA_CON0, 0x0002 },
		{ PMIC_VPA_ANA_CON1, 0x4023 },
		{ PMIC_VPA_ANA_CON3, 0x1e08 },
		{ PMIC_VPA_ANA_CON4, 0x8800 },
		{ PMIC_BUCK_VPA_CON3, 0x0808 },
	};
	u16 v = 0;
	int i, ret = 0;

	for (i = 0; i < ARRAY_SIZE(vpa_init); i++) {
		ret = mt6755_pmic_write(vpa_init[i][0], vpa_init[i][1]);
		if (ret)
			break;
	}
	if (!ret)
		ret = mt6755_pmic_write(PMIC_BUCK_VPA_CON2, 0x3021);
	mt6755_pmic_read(PMIC_BUCK_VPA_CON2, &v);
	pr_info("md1_image: VPA enable %s (CON2=0x%04x, ret=%d)\n",
		ret || !(v & BIT(0)) ? "FAILED" : "ok", v, ret);
	return ret;
}
EXPORT_SYMBOL_GPL(md1_image_vpa_enable);

static int md1_pmic_on(void)
{
	int ret;

	/* VSRAM_MD on */
	ret = pmic_set(PMIC_VSRAM_MD_EN, 0x1, 0, 1);
	ret |= pmic_set(PMIC_VSRAM_MD_VSLEEP_EN, 0x1, 8, 1);
	/* VMD1 on */
	ret |= pmic_set(PMIC_VMD1_EN, 0x1, 0, 1);
	ret |= pmic_set(PMIC_VMD1_VSLEEP_EN, 0x1, 8, 1);
	/* VMODEM on */
	ret |= pmic_set(PMIC_VMODEM_EN, 0x1, 0, 1);
	ret |= pmic_set(PMIC_VMODEM_VSLEEP_EN, 0x1, 8, 1);

	if (ret)
		return -EIO;

	/* Stock selects 1.1V for E2, 1.0V for E1 (module param). */
	ret = mt6755_pmic_write(PMIC_VSRAM_MD_VOSEL_ON, md1_vsram_vosel_on);
	if (ret)
		return ret;
	ret = mt6755_pmic_write(PMIC_VMODEM_VOSEL_ON, 0x40);
	if (ret)
		return ret;
	usleep_range(300, 350);

	/* Switch VSLEEP-controlled rails to HW mode. */
	ret = pmic_set(PMIC_VSRAM_MD_VOSEL_CTRL, 0x1, 1, 1);
	ret |= pmic_set(PMIC_VMD1_VOSEL_CTRL, 0x1, 1, 1);
	ret |= pmic_set(PMIC_VMODEM_VOSEL_CTRL, 0x1, 1, 1);
	if (ret)
		return -EIO;

	return md1_image_vpa_enable();
}

static int md1_pmic_off(void)
{
	int ret;

	ret = pmic_set(PMIC_VSRAM_MD_VSLEEP_EN, 0x1, 8, 0);
	ret |= pmic_set(PMIC_VSRAM_MD_EN, 0x1, 0, 0);
	ret |= pmic_set(PMIC_VMD1_VSLEEP_EN, 0x1, 8, 0);
	ret |= pmic_set(PMIC_VMD1_EN, 0x1, 0, 0);
	ret |= pmic_set(PMIC_VMODEM_VSLEEP_EN, 0x1, 8, 0);
	ret |= pmic_set(PMIC_VMODEM_EN, 0x1, 0, 0);

	return ret ? -EIO : 0;
}

static ssize_t pmic_status_show(struct kobject *kobj, struct kobj_attribute *attr,
				char *buf)
{
	static const u16 regs[] = {
		PMIC_VMODEM_EN, PMIC_VMODEM_VSLEEP_EN,
		PMIC_VMD1_EN, PMIC_VMD1_VSLEEP_EN,
		PMIC_VSRAM_MD_EN, PMIC_VSRAM_MD_VSLEEP_EN,
	};
	int len = 0;
	u16 val;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = mt6755_pmic_read(regs[i], &val);
		if (ret)
			len += sysfs_emit_at(buf, len, "0x%04x=ERR(%d)\n",
					    regs[i], ret);
		else
			len += sysfs_emit_at(buf, len, "0x%04x=0x%04x\n",
					    regs[i], val);
	}
	return len;
}

static ssize_t power_on_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	int ret;

	mutex_lock(&md1_parse_lock);
	ret = md1_pmic_on();
	mutex_unlock(&md1_parse_lock);

	return ret ? ret : count;
}

static ssize_t power_off_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	int ret;

	mutex_lock(&md1_parse_lock);
	ret = md1_pmic_off();
	mutex_unlock(&md1_parse_lock);

	return ret ? ret : count;
}

static ssize_t md_regs_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	static const phys_addr_t regs[] = {
		MD1_CFG_BOOT_STATS0, MD1_CFG_BOOT_STATS1, MD_PC_MONITOR_BASE,
	};
	int len = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem *p = ioremap(regs[i], 4);

		if (!p) {
			len += sysfs_emit_at(buf, len, "0x%llx=MAP_ERR\n",
					    (unsigned long long)regs[i]);
			continue;
		}
		len += sysfs_emit_at(buf, len, "0x%llx=0x%08x\n",
				    (unsigned long long)regs[i],
				    readl(p));
		iounmap(p);
	}
	return len;
}

/* Takes ownership of the node reference. */
static bool md1_map_reserved(struct device_node *np)
{
	struct reserved_mem *rm;
	char name[64] = "?";

	if (!np)
		return false;

	strscpy(name, np->full_name, sizeof(name));
	rm = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rm || !rm->size) {
		pr_info("md1_image: %s is not a reserved-memory region\n", name);
		return false;
	}

	/* no-map region: map it uncached, the modem sees the same memory. */
	md1_loader.virt = memremap(rm->base, rm->size, MEMREMAP_WC);
	if (!md1_loader.virt) {
		pr_warn("md1_image: cannot map %s at 0x%llx size 0x%zx\n",
			name, (unsigned long long)rm->base, (size_t)rm->size);
		return false;
	}

	md1_loader.base = rm->base;
	md1_loader.size = rm->size;
	md1_loader.source = "reserved";
	pr_info("md1_image: using %s at 0x%llx size 0x%zx\n", name,
		(unsigned long long)rm->base, (size_t)rm->size);
	return true;
}

static void md1_map_memory(void)
{
	struct device_node *np, *ldr;

	/* 1. The flashed DTB has no consumer node, but it does have
	 *    /reserved-memory/ccci-md1, and the kernel already reserved it. */
	np = of_find_node_by_path("/reserved-memory/ccci-md1");
	if (md1_map_reserved(np))
		return;

	/* 2. Preferred: the loader node's memory-region phandle. */
	ldr = of_find_compatible_node(NULL, NULL, "mediatek,mt6755-md1-loader");
	if (ldr) {
		np = of_parse_phandle(ldr, "memory-region", 0);
		of_node_put(ldr);
		if (md1_map_reserved(np))
			return;
	}

	/* 3. Last resort: CMA. */
	md1_dma_pdev = platform_device_alloc("md1-image-dma", -1);
	if (!md1_dma_pdev)
		return;
	md1_dma_pdev->dev.coherent_dma_mask = DMA_BIT_MASK(32);
	md1_dma_pdev->dev.dma_mask = &md1_dma_pdev->dev.coherent_dma_mask;
	if (platform_device_add(md1_dma_pdev)) {
		platform_device_put(md1_dma_pdev);
		md1_dma_pdev = NULL;
		return;
	}
	md1_loader.virt = dma_alloc_coherent(&md1_dma_pdev->dev, MD1_CMA_SIZE,
					     &md1_loader.dma_handle, GFP_KERNEL);
	if (md1_loader.virt) {
		md1_loader.base = md1_loader.dma_handle;
		md1_loader.size = MD1_CMA_SIZE;
		md1_loader.from_cma = true;
		md1_loader.source = "cma";
		pr_info("md1_image: CMA fallback at 0x%llx size 0x%x\n",
			(unsigned long long)md1_loader.base, MD1_CMA_SIZE);
	} else {
		pr_warn("md1_image: no MD1 memory available\n");
	}
}

static ssize_t info_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct md1_image_info *info = container_of(attr, struct md1_image_info, attr);

	if (!info->valid)
		return sysfs_emit(buf, "invalid\n");

	return sysfs_emit(buf,
		"label=%s name=%s path=%s dsize=0x%x hdr_ver=%u image_type=%u\n"
		"platform=%s build_time=%s bind_sys_id=1\n"
		"mem_size=0x%x md_img_size=0x%x dsp=0x%x/0x%x arm7=0x%x/0x%x\n"
		"regions=%u:",
		info->label, info->name, info->path, info->dsize,
		info->hdr_version, info->image_type, info->platform,
		info->build_time, info->mem_size, info->md_img_size,
		info->dsp_offset, info->dsp_size, info->arm7_offset,
		info->arm7_size, info->region_num);
}

static ssize_t parse_store(struct kobject *kobj, struct kobj_attribute *attr,
			   const char *buf, size_t count)
{
	int ret;

	mutex_lock(&md1_parse_lock);
	ret = parse_all();
	mutex_unlock(&md1_parse_lock);

	return ret ? ret : count;
}

static ssize_t resv_base_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "0x%llx\n", (unsigned long long)md1_loader.base);
}

static ssize_t resv_size_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "0x%zx\n", md1_loader.size);
}

static ssize_t source_show(struct kobject *kobj, struct kobj_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "%s\n", md1_loader.source ?: "none");
}

/* Read-only view of the MD memory-remap state.
 * enable_4G() is (INFRA_AO+0xf00 bit13) && (PERISYS+0x208 bit15); it selects
 * whether ccci_set_mem_remap() subtracts KERN_EMI_BASE from the target. */
static ssize_t remap_show(struct kobject *kobj, struct kobj_attribute *attr,
			  char *buf)
{
	void __iomem *infra, *peri;
	int len = 0;
	u32 v;

	infra = ioremap(0x10001000, 0x1000);
	peri = ioremap(0x10003000, 0x1000);
	if (!infra)
		return -ENOMEM;

	v = readl(infra + 0xf00);
	len += sysfs_emit_at(buf, len, "INFRA_4G_0xf00=0x%08x bit13=%u\n",
			     v, !!(v & (1 << 13)));
	if (peri) {
		v = readl(peri + 0x208);
		len += sysfs_emit_at(buf, len, "PERI_4G_0x208=0x%08x bit15=%u\n",
				     v, !!(v & (1 << 15)));
		iounmap(peri);
	} else {
		len += sysfs_emit_at(buf, len, "PERI_4G_0x208=MAP_FAIL\n");
	}
	len += sysfs_emit_at(buf, len, "MD1_BANK0_MAP0=0x%08x MAP1=0x%08x\n",
			     readl(infra + 0x300), readl(infra + 0x304));
	len += sysfs_emit_at(buf, len, "MD1_BANK4_MAP0=0x%08x MAP1=0x%08x\n",
			     readl(infra + 0x310), readl(infra + 0x314));
	len += sysfs_emit_at(buf, len, "MD_SRCCLKENA_0xf0c=0x%08x\n",
			     readl(infra + 0xf0c));
	iounmap(infra);
	return len;
}

static phys_addr_t md1_peek_addr = ~0ULL;

static ssize_t peek_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	void __iomem *p;
	int len = 0;
	int i;

	if (md1_peek_addr == ~0ULL)
		return sysfs_emit(buf, "no address set\n");

	p = memremap(md1_peek_addr, 64, MEMREMAP_WB);
	if (!p)
		return -ENOMEM;
	for (i = 0; i < 16; i++) {
		if (i && !(i % 4))
			len += sysfs_emit_at(buf, len, "\n");
		len += sysfs_emit_at(buf, len, " %08x", readl(p + i * 4));
	}
	len += sysfs_emit_at(buf, len, "\n");
	memunmap(p);
	return len;
}

static ssize_t peek_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	int ret;

	ret = kstrtoull(buf, 0, (unsigned long long *)&md1_peek_addr);
	return ret ? ret : count;
}

static ssize_t loaded_show(struct kobject *kobj, struct kobj_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "%c\n", md1_loader.loaded ? 'y' : 'n');
}

static ssize_t load_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	int ret;

	mutex_lock(&md1_parse_lock);
	ret = load_images();
	mutex_unlock(&md1_parse_lock);

	return ret ? ret : count;
}

static struct kobj_attribute parse_attr = __ATTR_WO(parse);
static struct kobj_attribute resv_base_attr = __ATTR_RO(resv_base);
static struct kobj_attribute resv_size_attr = __ATTR_RO(resv_size);
static struct kobj_attribute source_attr = __ATTR_RO(source);
static struct kobj_attribute remap_attr = __ATTR_RO(remap);
static struct kobj_attribute peek_attr = __ATTR_RW(peek);
static struct kobj_attribute loaded_attr = __ATTR_RO(loaded);
static struct kobj_attribute load_attr = __ATTR_WO(load);
static struct kobj_attribute pmic_status_attr = __ATTR_RO(pmic_status);
static struct kobj_attribute power_on_attr = __ATTR_WO(power_on);
static struct kobj_attribute power_off_attr = __ATTR_WO(power_off);
static struct kobj_attribute md_regs_attr = __ATTR_RO(md_regs);

static struct attribute *md1_attrs[] = {
	&md1_images[0].attr.attr,
	&md1_images[1].attr.attr,
	&md1_images[2].attr.attr,
	&md1_images[3].attr.attr,
	&parse_attr.attr,
	&resv_base_attr.attr,
	&resv_size_attr.attr,
	&source_attr.attr,
	&remap_attr.attr,
	&peek_attr.attr,
	&loaded_attr.attr,
	&load_attr.attr,
	&pmic_status_attr.attr,
	&power_on_attr.attr,
	&power_off_attr.attr,
	&md_regs_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(md1);

static int __init md1_image_init(void)
{
	int ret;

	md1_images[0].attr = (struct kobj_attribute)__ATTR(md1rom, 0444, info_show, NULL);
	md1_images[1].attr = (struct kobj_attribute)__ATTR(md1dsp, 0444, info_show, NULL);
	md1_images[2].attr = (struct kobj_attribute)__ATTR(md1arm7, 0444, info_show, NULL);
	md1_images[3].attr = (struct kobj_attribute)__ATTR(md3rom, 0444, info_show, NULL);

	md1_map_memory();

	md1_kobj = kobject_create_and_add("md1_image", kernel_kobj);
	if (!md1_kobj)
		return -ENOMEM;

	ret = sysfs_create_groups(md1_kobj, md1_groups);
	if (ret) {
		kobject_put(md1_kobj);
		return ret;
	}

	/* Parse once at load; sysfs 'parse' re-reads the partitions on demand. */
	parse_all();
	return 0;
}

static void __exit md1_image_exit(void)
{
	sysfs_remove_groups(md1_kobj, md1_groups);
	kobject_put(md1_kobj);
	if (md1_loader.virt) {
		if (md1_loader.from_cma)
			dma_free_coherent(&md1_dma_pdev->dev, md1_loader.size,
					  md1_loader.virt, md1_loader.dma_handle);
		else
			memunmap(md1_loader.virt);
	}
	if (md1_dma_pdev)
		platform_device_unregister(md1_dma_pdev);
}

module_init(md1_image_init);
module_exit(md1_image_exit);

MODULE_AUTHOR("MEIZU mainline port");
MODULE_DESCRIPTION("Read-only MT6755 MD1 modem image parser");
MODULE_LICENSE("GPL");
