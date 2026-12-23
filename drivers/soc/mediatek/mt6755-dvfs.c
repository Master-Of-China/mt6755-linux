// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal register-based CPU DVFS for MediaTek MT6755 (Helio P10).
 *
 * The ARM PLLs are changed through FHCTL/DVFS, following the vendor
 * mt_freqhopping.c sequence. Writing ARMCAxPLL_CON1 directly while the
 * cluster runs from that PLL is not safe and was the cause of an earlier
 * hang.
 *
 * The big cluster exposes 286..1807 MHz using the vendor posdiv table
 * (allow_posdiv defaults to on).  1027 MHz uses posdiv=1 (VCO 1027 MHz)
 * instead of the vendor FY posdiv=2 entry (VCO 2054 MHz); see the OPP
 * table below.
 *
 * Voltage scaling (VPROC on the MT6311 extbuck and VSRAM on the MT6351)
 * is on by default.  It follows the stock-measured per-device table, but
 * never raises the rail above the voltage the bootloader left (this board
 * boots 1807 MHz at 1000 mV), and never goes below volt_min_uv (800 mV,
 * the FY minimum for 286/156 MHz).
 *
 * The OPP voltage table is the live per-device table read from stock
 * Android (Flyme 7.1.0.0G) on this board via
 * /proc/cpufreq/MT_CPU_DVFS_LITTLE or MT_CPU_DVFS_BIG cpufreq_oppidx.
 * It already includes the chip-specific PTP-OD trim and is lower than
 * (for example 1037.5 mV vs 1150 mV at 1001 MHz, 1043.75 vs 1150 mV at
 * 1807 MHz).  volt_max_uv defaults to the bootloader VPROC (1000 mV on
 * this board), so the rail still never rises above the known-good boot
 * value; only the mid/low OPPs actually move down relative to FY.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/soc/mediatek/mt6755-dvfs.h>
#include <linux/soc/mediatek/mt6755-fhctl.h>

#define APMIXED_PHYS		0x1000c000
#define APMIXED_SIZE		0x1000
#define INFRACFG_PHYS		0x10001000
#define INFRACFG_SIZE		0x1000
#define CKSYS_PHYS		0x10000000	/* topckgen */
#define CKSYS_SIZE		0x1000
#define FHCTL_PHYS		0x1000cf00
#define FHCTL_SIZE		0x100

#define ARMCA15PLL_CON1		0x204	/* big cluster PLL */
#define ARMCA7PLL_CON1		0x214	/* little cluster PLL */

#define TOP_CKMUXSEL		0x000
#define CKDIV1_BIG		0x024
#define CKDIV1_SML		0x028
#define CKDIV1_BUS		0x02c
#define CLK_MISC_CFG_0		0x104

#define MUX_MASK_L		GENMASK(5, 4)
#define MUX_MASK_LL		GENMASK(9, 8)
#define MUX_MASK_CCI		GENMASK(13, 12)
#define MUX_CLKSQ		0
#define MUX_ARMPLL		1
#define MUX_MAINPLL		2

#define PLL_FREQ_STEP		13000
#define PLL_DIV1_FREQ		1001000
#define PLL_DIV2_FREQ		520000
#define PLL_DIV4_FREQ		260000
#define PLL_DIV8_FREQ		130000
#define DDS_DIV1_FREQ		0x0009a000
#define DDS_DIV2_FREQ		0x010a0000
#define DDS_DIV4_FREQ		0x020a0000
#define DDS_DIV8_FREQ		0x030a0000

#define FHCTL_HP_EN		0x0000
#define FHCTL_CLK_CON		0x0004
#define FHCTL_RST_CON		0x0008
#define FHCTL_SLOPE0		0x000c
#define FHCTL_CFG(pll)		(0x0038 + (pll) * 0x14)
#define FHCTL_UPDNLMT(pll)	(0x003c + (pll) * 0x14)
#define FHCTL_DDS(pll)		(0x0040 + (pll) * 0x14)
#define FHCTL_DVFS(pll)		(0x0044 + (pll) * 0x14)
#define FHCTL_MON(pll)		(0x0048 + (pll) * 0x14)
#define FHCTL_PLL_NUM		9

#define CSPM_AP_SEMA_PHYS	0x10227428

#define MT6351_BUCK_VSRAM_PROC_CON5	0x06aa
#define MT6351_VSRAM_VOSEL_MASK		0x7f

/* MT6311 external buck (VPROC) on i2c_appm, address 0x6b. */
#define MT6311_I2C_ADDR			0x6b
#define MT6311_VDVFS11_CON13		0x8e
#define MT6311_VOSEL_MASK		0x7f
#define MT6311_VPROC_MIN_UV		600000
#define MT6311_VPROC_MAX_UV		1150000
#define MT6311_VPROC_STEP_UV		6250

#define VSRAM_MIN_UV			930000
#define VSRAM_MAX_UV			1150000
#define VSRAM_DELTA_UV			100000
#define VOLT_SETTLE_UP_US		40
#define VOLT_SETTLE_DOWN_US		80

/* Provided by drivers/soc/mediatek/mt6755-pmic-access.c. */
extern int mt6755_pmic_read(u16 adr, u16 *val);
extern int mt6755_pmic_rmw(u16 adr, u16 mask, int shift, u16 val);

#define FH_SFSTRX_EN		BIT(2)	/* DVFS mode */
#define FH_FHCTLX_EN		BIT(0)	/* hopping control */
#define MASK21B			0x1fffff
#define PLL_CHG			BIT(31)

struct mt6755_opp {
	unsigned int khz;
	unsigned int pos;
	unsigned int clk;
	unsigned int cci;
	unsigned int volt_uv;
};

/* OPP tables: FP(khz, pos, clk, cci) from vendor, voltages measured on stock. */
static const struct mt6755_opp mt6755_opps[2][8] = {
	[MT6755_DVFS_CLUSTER_LL] = {
		{ 1001000, 2, 1, 2, 1031250 },
		{  910000, 2, 1, 2, 1006250 },
		{  819000, 2, 1, 2,  981250 },
		{  689000, 2, 1, 2,  943750 },
		{  598000, 2, 1, 2,  912500 },
		{  494000, 2, 2, 4,  881250 },
		{  338000, 2, 2, 4,  837500 },
		{  156000, 2, 4, 6,  800000 },
	},
	[MT6755_DVFS_CLUSTER_L] = {
		{ 1807000, 1, 1, 2, 1043750 },
		{ 1651000, 1, 1, 2, 1012500 },
		{ 1495000, 1, 1, 2,  981250 },
		{ 1196000, 1, 1, 2,  925000 },
		/*
		 * The vendor FY table uses posdiv=2 (VCO 2054 MHz) for
		 * 1027 MHz; that VCO does not lock on this PLL.  Running the
		 * same OPP with posdiv=1 keeps the VCO at 1027 MHz, just above
		 * the PLL min (PLL_DIV1_FREQ = 1001 MHz).
		 */
		{ 1027000, 1, 1, 2,  906250 },
		{  871000, 2, 1, 2,  862500 },
		{  663000, 2, 1, 2,  818750 },
		{  286000, 2, 2, 4,  800000 },
	},
};

static void __iomem *apmixed_base;
static void __iomem *infracfg_base;
static void __iomem *cksys_base;
static void __iomem *fhctl_base;
static void __iomem *sema_base;
static unsigned int current_khz[2];
static DEFINE_MUTEX(mt6755_dvfs_lock);
static bool test_mode;

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "Arm real PLL writes (default: on)");

static bool allow_posdiv = true;
module_param(allow_posdiv, bool, 0644);
MODULE_PARM_DESC(allow_posdiv, "Expose the big-cluster posdiv OPPs (871/663/286 MHz)");

static bool use_sema;
module_param(use_sema, bool, 0644);
MODULE_PARM_DESC(use_sema, "Use the secure-DVFS HP_EN semaphore (default: off)");

static bool volt_scaling = true;
module_param(volt_scaling, bool, 0644);
MODULE_PARM_DESC(volt_scaling, "Scale VPROC/VSRAM with frequency (default: on)");

static unsigned int volt_min_uv = 800000;
module_param(volt_min_uv, uint, 0644);
MODULE_PARM_DESC(volt_min_uv, "Never lower VPROC below this value (uV)");

/*
 * 0 means "do not exceed the VPROC the bootloader left us with".  The FY
 * table asks for 1150 mV at 1807 MHz, but this board boots 1807 MHz at
 * 1000 mV; by default we only scale down, never above a known-good value.
 */
static unsigned int volt_max_uv;
module_param(volt_max_uv, uint, 0644);
MODULE_PARM_DESC(volt_max_uv, "Never raise VPROC above this value (0 = boot value)");

static unsigned int boot_vproc_uv;

static unsigned int volt_test_uv;
static int volt_test_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops volt_test_ops = {
	.set = volt_test_set,
	.get = param_get_uint,
};
module_param_cb(volt_test_uv, &volt_test_ops, &volt_test_uv, 0644);
MODULE_PARM_DESC(volt_test_uv, "One-shot test: set VPROC to this uV, then restore");

static struct i2c_adapter *vproc_adap;
static DEFINE_MUTEX(vproc_lock);

static unsigned int test_cluster = MT6755_DVFS_CLUSTER_L;
module_param(test_cluster, uint, 0644);
MODULE_PARM_DESC(test_cluster, "Cluster for test_freq: 0=LL, 1=L");

static unsigned int test_freq;
static int test_freq_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops test_freq_ops = {
	.set = test_freq_set,
	.get = param_get_uint,
};
module_param_cb(test_freq, &test_freq_ops, &test_freq, 0644);
MODULE_PARM_DESC(test_freq, "One-shot posdiv test: echo <kHz> to test_cluster");

static unsigned int num_freq(unsigned int cluster)
{
	if (cluster == MT6755_DVFS_CLUSTER_L)
		return allow_posdiv ? 8 : 4;
	return 8;
}

static unsigned int dds_calc(unsigned int khz)
{
	if (khz >= PLL_DIV1_FREQ)
		return DDS_DIV1_FREQ +
			((khz - PLL_DIV1_FREQ) / PLL_FREQ_STEP) * 0x2000;
	if (khz >= PLL_DIV2_FREQ)
		return DDS_DIV2_FREQ +
			((khz - PLL_DIV2_FREQ) * 2 / PLL_FREQ_STEP) * 0x2000;
	if (khz >= PLL_DIV4_FREQ)
		return DDS_DIV4_FREQ +
			((khz - PLL_DIV4_FREQ) * 4 / PLL_FREQ_STEP) * 0x2000;
	return DDS_DIV8_FREQ +
		((khz - PLL_DIV8_FREQ) * 8 / PLL_FREQ_STEP) * 0x2000;
}

static unsigned int __read_freq(unsigned int cluster, bool full)
{
	unsigned int pll_off, dds, i, n = full ? 8 : num_freq(cluster);

	if (cluster > MT6755_DVFS_CLUSTER_L || !apmixed_base)
		return 0;

	pll_off = (cluster == MT6755_DVFS_CLUSTER_L) ?
		ARMCA15PLL_CON1 : ARMCA7PLL_CON1;
	dds = readl(apmixed_base + pll_off) & MASK21B;

	for (i = 0; i < n; i++) {
		const struct mt6755_opp *opp = &mt6755_opps[cluster][i];
		unsigned int want = dds_calc(opp->khz * opp->pos * opp->clk);

		if ((want & MASK21B) == dds)
			return opp->khz;
	}

	return current_khz[cluster];
}

unsigned int mt6755_dvfs_read_freq(unsigned int cluster)
{
	return __read_freq(cluster, false);
}

static unsigned int clkdiv_sel(unsigned int div)
{
	switch (div) {
	case 1:	return 8;
	case 2:	return 10;
	case 4:	return 11;
	default:return 8;
	}
}

static unsigned int cci_div_sel(unsigned int div)
{
	switch (div) {
	case 1:	return 8;
	case 2:	return 10;
	case 4:	return 11;
	case 6:	return 29;
	default:return 8;
	}
}

static int find_opp_full(unsigned int cluster, unsigned int khz)
{
	unsigned int i;

	for (i = 0; i < 8; i++)
		if (mt6755_opps[cluster][i].khz == khz)
			return i;
	return -EINVAL;
}

static int find_opp(unsigned int cluster, unsigned int khz)
{
	unsigned int i;

	for (i = 0; i < num_freq(cluster); i++)
		if (mt6755_opps[cluster][i].khz == khz)
			return i;
	return -EINVAL;
}

static void write_mask(void __iomem *reg, u32 mask, u32 val)
{
	u32 v = readl(reg);

	v = (v & ~mask) | (val & mask);
	writel(v, reg);
}

static const struct mt6755_opp *current_opp(unsigned int cluster)
{
	int idx = find_opp_full(cluster, current_khz[cluster]);

	if (idx < 0)
		idx = 0;
	return &mt6755_opps[cluster][idx];
}

static int sema_get(void)
{
	unsigned int i;

	if (!use_sema || !sema_base)
		return 0;

	for (i = 0; i < 150; i++) {
		writel(1, sema_base);
		if (readl(sema_base) & 1)
			return 0;
		udelay(10);
	}
	pr_err("mt6755-dvfs: secure DVFS semaphore timeout\n");
	return -EBUSY;
}

static void sema_put(void)
{
	if (!use_sema || !sema_base)
		return;
	if (readl(sema_base) & 1)
		writel(1, sema_base);
}

/* ---------------- VPROC / VSRAM rail control ---------------- */

static struct i2c_adapter *vproc_get_adapter(void)
{
	struct device_node *pmic, *bus;
	struct i2c_adapter *adap;

	if (vproc_adap)
		return vproc_adap;

	pmic = of_find_compatible_node(NULL, NULL, "mediatek,mt6311-regulator");
	if (!pmic)
		return NULL;
	bus = of_get_parent(pmic);
	of_node_put(pmic);
	if (!bus)
		return NULL;
	adap = of_find_i2c_adapter_by_node(bus);
	of_node_put(bus);
	if (!adap)
		return NULL;
	vproc_adap = adap;
	return adap;
}

static int mt6311_read_byte(u8 reg, u8 *val)
{
	struct i2c_adapter *adap = vproc_get_adapter();
	struct i2c_msg msg[2];
	int ret;

	if (!adap)
		return -ENODEV;

	msg[0].addr = MT6311_I2C_ADDR;
	msg[0].flags = 0;
	msg[0].len = 1;
	msg[0].buf = &reg;
	msg[1].addr = MT6311_I2C_ADDR;
	msg[1].flags = I2C_M_RD;
	msg[1].len = 1;
	msg[1].buf = val;

	mutex_lock(&vproc_lock);
	ret = i2c_transfer(adap, msg, 2);
	mutex_unlock(&vproc_lock);
	if (ret < 0)
		return ret;
	return ret == 2 ? 0 : -EIO;
}

static int mt6311_write_byte(u8 reg, u8 val)
{
	struct i2c_adapter *adap = vproc_get_adapter();
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = MT6311_I2C_ADDR,
		.flags = 0,
		.len = 2,
		.buf = buf,
	};
	int ret;

	if (!adap)
		return -ENODEV;

	mutex_lock(&vproc_lock);
	ret = i2c_transfer(adap, &msg, 1);
	mutex_unlock(&vproc_lock);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int vproc_read_uv(unsigned int *uv)
{
	u8 val;
	int ret = mt6311_read_byte(MT6311_VDVFS11_CON13, &val);

	if (ret)
		return ret;
	*uv = MT6311_VPROC_MIN_UV +
	      (val & MT6311_VOSEL_MASK) * MT6311_VPROC_STEP_UV;
	return 0;
}

static int vproc_write_uv(unsigned int uv)
{
	unsigned int sel;

	if (uv < MT6311_VPROC_MIN_UV || uv > MT6311_VPROC_MAX_UV)
		return -EINVAL;
	sel = DIV_ROUND_CLOSEST(uv - MT6311_VPROC_MIN_UV,
				MT6311_VPROC_STEP_UV);
	sel = clamp(sel, 0U, (unsigned int)MT6311_VOSEL_MASK);
	return mt6311_write_byte(MT6311_VDVFS11_CON13, sel);
}

static int vsram_read_uv(unsigned int *uv)
{
	u16 raw;
	int ret = mt6755_pmic_read(MT6351_BUCK_VSRAM_PROC_CON5, &raw);

	if (ret)
		return ret;
	*uv = MT6311_VPROC_MIN_UV +
	      (raw & MT6351_VSRAM_VOSEL_MASK) * MT6311_VPROC_STEP_UV;
	return 0;
}

static int vsram_write_uv(unsigned int uv)
{
	unsigned int sel;

	if (uv < VSRAM_MIN_UV || uv > VSRAM_MAX_UV)
		return -EINVAL;
	sel = DIV_ROUND_CLOSEST(uv - MT6311_VPROC_MIN_UV,
				MT6311_VPROC_STEP_UV);
	sel = clamp(sel, 0U, (unsigned int)MT6351_VSRAM_VOSEL_MASK);
	return mt6755_pmic_rmw(MT6351_BUCK_VSRAM_PROC_CON5,
			       MT6351_VSRAM_VOSEL_MASK, 0, sel);
}

static unsigned int opp_volt_uv(unsigned int cluster, unsigned int khz)
{
	int idx = find_opp_full(cluster, khz);

	if (idx < 0)
		idx = 0;
	return mt6755_opps[cluster][idx].volt_uv;
}

/* Voltage required by the shared rail for the given cluster state. */
static unsigned int rail_volt_uv(unsigned int khz_ll, unsigned int khz_l)
{
	return max(opp_volt_uv(MT6755_DVFS_CLUSTER_LL, khz_ll),
		   opp_volt_uv(MT6755_DVFS_CLUSTER_L, khz_l));
}

/*
 * Raise VSRAM first, then VPROC.  On the way down lower VPROC first, then
 * VSRAM.  Keep VSRAM at least VSRAM_DELTA_UV above VPROC, as the vendor
 * driver does.
 */
static int rail_set_uv(unsigned int target_uv)
{
	unsigned int cur_uv, target_vsram, max_uv;
	int ret;

	ret = vproc_read_uv(&cur_uv);
	if (ret)
		return ret;

	max_uv = volt_max_uv ? volt_max_uv : boot_vproc_uv;
	if (!max_uv)
		max_uv = MT6311_VPROC_MAX_UV;
	max_uv = min(max_uv, (unsigned int)MT6311_VPROC_MAX_UV);
	if (max_uv < volt_min_uv)
		max_uv = volt_min_uv;

	target_uv = clamp(target_uv, volt_min_uv, max_uv);
	if (target_uv == cur_uv)
		return 0;

	if (target_uv > cur_uv) {
		target_vsram = max(target_uv + VSRAM_DELTA_UV,
				   (unsigned int)VSRAM_MIN_UV);
		target_vsram = min(target_vsram, (unsigned int)VSRAM_MAX_UV);
		ret = vsram_write_uv(target_vsram);
		if (ret)
			return ret;
		udelay(VOLT_SETTLE_UP_US);
		ret = vproc_write_uv(target_uv);
		if (ret)
			return ret;
		udelay(VOLT_SETTLE_UP_US);
	} else {
		ret = vproc_write_uv(target_uv);
		if (ret)
			return ret;
		udelay(VOLT_SETTLE_DOWN_US);
		target_vsram = max(target_uv + VSRAM_DELTA_UV,
				   (unsigned int)VSRAM_MIN_UV);
		ret = vsram_write_uv(target_vsram);
		if (ret)
			return ret;
	}

	pr_debug("mt6755-dvfs: rail VPROC %u -> %u mV, VSRAM %u mV\n",
		 cur_uv / 1000, target_uv / 1000, target_vsram / 1000);
	return 0;
}

/*
 * Vendor mt_fh_hal_dvfs(): sync NCPO into FHCTL, enable DVFS+hopping,
 * switch the PLL to FHCTL, request the new DDS, wait for MON to match,
 * write the result back into CON1 and switch back to register control.
 */
static int fhctl_set_dds(unsigned int cluster, unsigned int dds)
{
	unsigned int pll = (cluster == MT6755_DVFS_CLUSTER_L) ? 0 : 1;
	unsigned int con1_off = (cluster == MT6755_DVFS_CLUSTER_L) ?
		ARMCA15PLL_CON1 : ARMCA7PLL_CON1;
	void __iomem *cfg = fhctl_base + FHCTL_CFG(pll);
	void __iomem *mon = fhctl_base + FHCTL_MON(pll);
	unsigned int i, val;
	unsigned long flags;
	u32 con1;

	/* 1. sync NCPO to FHCTL DDS */
	con1 = readl(apmixed_base + con1_off);
	writel((con1 & MASK21B) | PLL_CHG, fhctl_base + FHCTL_DDS(pll));

	/* 2. enable DVFS and hopping control */
	write_mask(cfg, FH_SFSTRX_EN | FH_FHCTLX_EN,
		   FH_SFSTRX_EN | FH_FHCTLX_EN);
	writel(0x06003c97, fhctl_base + FHCTL_SLOPE0);

	/* 3. switch the PLL to FHCTL (serialised with secure DVFS) */
	flags = mt6755_fhctl_lock_irqsave();
	if (sema_get()) {
		mt6755_fhctl_unlock_irqrestore(flags);
		return -EBUSY;
	}
	write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), BIT(pll));
	sema_put();
	mt6755_fhctl_unlock_irqrestore(flags);
	mb();

	/* 4. request the new DDS and wait until MON reports it */
	if (test_mode)
		pr_info("mt6755-dvfs: fhctl pll%u dds=0x%x con1_before=0x%x\n",
			pll, dds & MASK21B,
			readl(apmixed_base + con1_off) & MASK21B);
	writel(dds | PLL_CHG, fhctl_base + FHCTL_DVFS(pll));
	for (i = 0; i < 100; i++) {
		val = readl(mon) & MASK21B;
		if (val == (dds & MASK21B))
			break;
		udelay(10);
	}
	if (i == 100) {
		pr_err("mt6755-dvfs: PLL%u did not reach DDS 0x%x (MON 0x%x)\n",
		       pll, dds & MASK21B, val);
		/* Leave the PLL on register control with DVFS disabled. */
		flags = mt6755_fhctl_lock_irqsave();
		if (!sema_get()) {
			write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), 0);
			sema_put();
		}
		mt6755_fhctl_unlock_irqrestore(flags);
		write_mask(cfg, FH_SFSTRX_EN | FH_FHCTLX_EN, 0);
		writel(0, fhctl_base + FHCTL_DVFS(pll));
		mb();
		return -ETIMEDOUT;
	}

	/* 5. write back to NCPO, preserving posdiv bits */
	con1 = readl(apmixed_base + con1_off);
	writel((readl(mon) & MASK21B) | (con1 & 0xffe00000) | PLL_CHG,
	       apmixed_base + con1_off);

	if (test_mode)
		pr_info("mt6755-dvfs: fhctl pll%u mon=0x%x con1_after=0x%x\n",
			pll, readl(mon) & MASK21B,
			readl(apmixed_base + con1_off) & MASK21B);

	/* 6. back to register control */
	flags = mt6755_fhctl_lock_irqsave();
	if (!sema_get()) {
		write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), 0);
		sema_put();
	}
	mt6755_fhctl_unlock_irqrestore(flags);
	mb();
	return 0;
}

/*
 * Vendor adjust_posdiv(): park the cluster on MAINPLL, change CON1 posdiv,
 * then return to ARMPLL. Only used when allow_posdiv=1.
 */
static void set_posdiv(unsigned int cluster, unsigned int pos)
{
	u32 mux_mask = (cluster == MT6755_DVFS_CLUSTER_L) ?
		MUX_MASK_L : MUX_MASK_LL;
	unsigned int con1_off = (cluster == MT6755_DVFS_CLUSTER_L) ?
		ARMCA15PLL_CON1 : ARMCA7PLL_CON1;
	unsigned int shift = (pos == 1) ? 0 : (pos == 2) ? 1 : 2;
	unsigned int target_src = (cluster == MT6755_DVFS_CLUSTER_L) ? 1 : 2;
	unsigned int other_src = (cluster == MT6755_DVFS_CLUSTER_L) ? 2 : 1;
	unsigned int pll = (cluster == MT6755_DVFS_CLUSTER_L) ? 0 : 1;
	unsigned long flags;
	u32 con1;

	/*
	 * Vendor adjust_posdiv() disables FHCTL/SSC for this PLL first.
	 * Writing CON1 while FHCTL DVFS is still enabled can hang.
	 */
	write_mask(fhctl_base + FHCTL_CFG(pll),
		   FH_SFSTRX_EN | FH_FHCTLX_EN, 0);
	flags = mt6755_fhctl_lock_irqsave();
	write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), 0);
	mt6755_fhctl_unlock_irqrestore(flags);

	/*
	 * Vendor adjust_posdiv() switches CCI to the other cluster before
	 * parking this PLL on MAINPLL.  Leaving CCI on the PLL that is being
	 * parked hangs the interconnect.
	 */
	if (test_mode)
		pr_info("mt6755-dvfs: posdiv %s -> %u: cci off\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL", pos);
	write_mask(infracfg_base + TOP_CKMUXSEL, MUX_MASK_CCI,
		   other_src << 12);
	udelay(1);

	if (test_mode)
		pr_info("mt6755-dvfs: posdiv %s -> %u: park CLKSQ (mux=0x%x con1=0x%08x)\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL", pos,
			readl(infracfg_base + TOP_CKMUXSEL),
			readl(apmixed_base + con1_off));
	write_mask(cksys_base + CLK_MISC_CFG_0, GENMASK(5, 4), 0);
	write_mask(infracfg_base + TOP_CKMUXSEL, mux_mask,
		   MUX_CLKSQ << (cluster == MT6755_DVFS_CLUSTER_L ? 4 : 8));
	udelay(1);
	if (test_mode)
		pr_info("mt6755-dvfs: posdiv %s -> %u: parked (mux=0x%x)\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL", pos,
			readl(infracfg_base + TOP_CKMUXSEL));
	con1 = readl(apmixed_base + con1_off);
	con1 &= ~GENMASK(26, 24);
	con1 |= shift << 24;
	writel(con1 | PLL_CHG, apmixed_base + con1_off);
	udelay(2);
	if (test_mode)
		pr_info("mt6755-dvfs: posdiv %s -> %u: CON1 after write 0x%08x\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL", pos,
			readl(apmixed_base + con1_off));
	if (test_mode)
		pr_info("mt6755-dvfs: posdiv %s -> %u: back ARMPLL\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL", pos);
	write_mask(infracfg_base + TOP_CKMUXSEL, mux_mask,
		   MUX_ARMPLL << (cluster == MT6755_DVFS_CLUSTER_L ? 4 : 8));
	udelay(1);
	if (test_mode)
		pr_info("mt6755-dvfs: posdiv %s -> %u: cci back\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL", pos);
	write_mask(infracfg_base + TOP_CKMUXSEL, MUX_MASK_CCI,
		   target_src << 12);
	write_mask(cksys_base + CLK_MISC_CFG_0, GENMASK(5, 4), 0);
}

/*
 * Vendor mt_fh_hal_init(): enable the FHCTL clock, release its reset and
 * clear the per-PLL configuration. Without this MON reads back as zero and
 * the DVFS request never completes.
 */
static void fhctl_init(void)
{
	unsigned int pll;
	unsigned long flags;

	/*
	 * Only the two ARM PLLs.  The vendor initialises all nine PLLs very
	 * early, before display/DDR/MM PLLs are in use; doing that here would
	 * reset clocks that other drivers already rely on.
	 */
	flags = mt6755_fhctl_lock_irqsave();
	for (pll = 0; pll < 2; pll++) {
		write_mask(fhctl_base + FHCTL_CLK_CON, BIT(pll), BIT(pll));
		write_mask(fhctl_base + FHCTL_RST_CON, BIT(pll), 0);
		udelay(1);
		write_mask(fhctl_base + FHCTL_RST_CON, BIT(pll), BIT(pll));
		writel(0, fhctl_base + FHCTL_CFG(pll));
		writel(0, fhctl_base + FHCTL_UPDNLMT(pll));
		writel(0, fhctl_base + FHCTL_DDS(pll));
	}
	mt6755_fhctl_unlock_irqrestore(flags);

	pr_info("mt6755-dvfs: FHCTL clk=0x%x rst=0x%x hp=0x%x\n",
		readl(fhctl_base + FHCTL_CLK_CON),
		readl(fhctl_base + FHCTL_RST_CON),
		readl(fhctl_base + FHCTL_HP_EN));
}

static void set_cci_source(unsigned int cluster, unsigned int khz)
{
	unsigned int src;
	unsigned int other = (cluster == MT6755_DVFS_CLUSTER_L) ?
		MT6755_DVFS_CLUSTER_LL : MT6755_DVFS_CLUSTER_L;

	src = (cluster == MT6755_DVFS_CLUSTER_L) ? 1 : 2;
	if (khz > current_khz[other])
		src = (cluster == MT6755_DVFS_CLUSTER_L) ? 1 : 2;
	else if (khz < current_khz[other])
		src = (other == MT6755_DVFS_CLUSTER_L) ? 1 : 2;

	write_mask(infracfg_base + TOP_CKMUXSEL, MUX_MASK_CCI, src << 12);
}

static int volt_test_set(const char *val, const struct kernel_param *kp)
{
	unsigned int uv, old = 0, now = 0, vsram = 0;
	int ret, ret2;

	if (kstrtouint(val, 0, &uv))
		return -EINVAL;
	if (uv < volt_min_uv || uv > MT6311_VPROC_MAX_UV) {
		pr_err("mt6755-dvfs: volt_test_uv %u outside %u..%u\n",
		       uv, volt_min_uv, MT6311_VPROC_MAX_UV);
		return -EINVAL;
	}

	mutex_lock(&mt6755_dvfs_lock);
	ret = vproc_read_uv(&old);
	if (ret) {
		pr_err("mt6755-dvfs: cannot read VPROC: %d\n", ret);
		goto out;
	}

	/* Raise-only test while the rail supplies a live cluster. */
	if (uv < old) {
		pr_err("mt6755-dvfs: refusing to lower VPROC in test (%u -> %u mV)\n",
		       old / 1000, uv / 1000);
		ret = -EPERM;
		goto out;
	}

	pr_info("mt6755-dvfs: voltage test %u -> %u mV\n",
		old / 1000, uv / 1000);
	ret = rail_set_uv(uv);
	if (!ret) {
		vproc_read_uv(&now);
		vsram_read_uv(&vsram);
		pr_info("mt6755-dvfs: voltage test readback VPROC=%u mV VSRAM=%u mV\n",
			now / 1000, vsram / 1000);
	}

	ret2 = rail_set_uv(old);
	pr_info("mt6755-dvfs: voltage test restore VPROC=%u mV -> %d\n",
		old / 1000, ret2);
	if (!ret)
		ret = ret2;
out:
	mutex_unlock(&mt6755_dvfs_lock);
	return ret;
}

int mt6755_dvfs_init(void)
{
	if (apmixed_base)
		return 0;

	apmixed_base = ioremap(APMIXED_PHYS, APMIXED_SIZE);
	infracfg_base = ioremap(INFRACFG_PHYS, INFRACFG_SIZE);
	cksys_base = ioremap(CKSYS_PHYS, CKSYS_SIZE);
	fhctl_base = ioremap(FHCTL_PHYS, FHCTL_SIZE);
	sema_base = ioremap(CSPM_AP_SEMA_PHYS, 4);
	if (!apmixed_base || !infracfg_base || !cksys_base || !fhctl_base) {
		pr_err("mt6755-dvfs: ioremap failed\n");
		return -ENOMEM;
	}

	fhctl_init();

	/* Fall back to the top OPP if the readback cannot be matched. */
	current_khz[MT6755_DVFS_CLUSTER_LL] =
		mt6755_opps[MT6755_DVFS_CLUSTER_LL][0].khz;
	current_khz[MT6755_DVFS_CLUSTER_L] =
		mt6755_opps[MT6755_DVFS_CLUSTER_L][0].khz;
	current_khz[MT6755_DVFS_CLUSTER_LL] =
		mt6755_dvfs_read_freq(MT6755_DVFS_CLUSTER_LL);
	current_khz[MT6755_DVFS_CLUSTER_L] =
		mt6755_dvfs_read_freq(MT6755_DVFS_CLUSTER_L);
	pr_info("mt6755-dvfs: boot readback CPU0=%u kHz CPU4=%u kHz\n",
		current_khz[MT6755_DVFS_CLUSTER_LL],
		current_khz[MT6755_DVFS_CLUSTER_L]);

	{
		unsigned int vproc_uv = 0, vsram_uv = 0;
		int vret = vproc_read_uv(&vproc_uv);
		int sret = vsram_read_uv(&vsram_uv);

		if (vret || sret) {
			pr_warn("mt6755-dvfs: rail read failed VPROC=%d VSRAM=%d; voltage scaling disabled\n",
				vret, sret);
			volt_scaling = false;
		} else {
			boot_vproc_uv = vproc_uv;
			pr_info("mt6755-dvfs: VPROC=%u mV VSRAM=%u mV (delta %d mV), scaling %s (max %u mV)\n",
				vproc_uv / 1000, vsram_uv / 1000,
				(int)(vsram_uv - vproc_uv) / 1000,
				volt_scaling ? "on" : "off",
				(volt_max_uv ? volt_max_uv : vproc_uv) / 1000);
		}
	}

	pr_info("mt6755-dvfs: FHCTL ready (writes %s, posdiv %s, sema %s)\n",
		enable ? "ARMED" : "disabled",
		allow_posdiv ? "enabled" : "locked",
		use_sema ? (sema_base ? "on" : "missing") : "off");
	return 0;
}

static int __mt6755_dvfs_set_freq(unsigned int cluster, unsigned int khz)
{
	const struct mt6755_opp *cur, *opp;
	unsigned int ckdiv_off, dds, target_rail, actual_rail = 0, khz_new[2];
	bool pos_changed = false, rail_up = false;
	int idx, ret;

	if (cluster > MT6755_DVFS_CLUSTER_L || !apmixed_base)
		return -EINVAL;

	idx = find_opp(cluster, khz);
	if (idx < 0)
		return -EINVAL;

	/* Critical: do not touch the PLL if nothing changes. */
	if (khz == current_khz[cluster])
		return 0;

	/* Diagnostic default: register policies but do not arm PLL writes. */
	if (!enable)
		return 0;

	cur = current_opp(cluster);
	opp = &mt6755_opps[cluster][idx];

	if (opp->pos != cur->pos && !allow_posdiv)
		return -EINVAL;

	/*
	 * VPROC/VSRAM are shared by both clusters.  The rail must satisfy
	 * the higher of the two OPPs.  Compare the target with the *actual*
	 * rail (the bootloader may have set a chip-specific PTP-OD value),
	 * raise before the frequency goes up and lower after it goes down.
	 */
	khz_new[0] = current_khz[MT6755_DVFS_CLUSTER_LL];
	khz_new[1] = current_khz[MT6755_DVFS_CLUSTER_L];
	khz_new[cluster] = khz;
	target_rail = rail_volt_uv(khz_new[MT6755_DVFS_CLUSTER_LL],
				   khz_new[MT6755_DVFS_CLUSTER_L]);

	if (volt_scaling && !vproc_read_uv(&actual_rail) &&
	    target_rail > actual_rail) {
		ret = rail_set_uv(target_rail);
		if (ret) {
			pr_err("mt6755-dvfs: raise rail to %u uV failed: %d\n",
			       target_rail, ret);
			return ret;
		}
		rail_up = true;
	}

	ckdiv_off = (cluster == MT6755_DVFS_CLUSTER_LL) ?
		CKDIV1_SML : CKDIV1_BIG;

	/* Increase dividers before the PLL gets faster. */
	if (opp->clk > cur->clk)
		write_mask(infracfg_base + ckdiv_off, GENMASK(4, 0),
			   clkdiv_sel(opp->clk));
	if (opp->cci > cur->cci)
		write_mask(infracfg_base + CKDIV1_BUS, GENMASK(4, 0),
			   cci_div_sel(opp->cci));

	dds = dds_calc(opp->khz * opp->pos * opp->clk) & ~GENMASK(26, 24);
	if (test_mode)
		pr_info("mt6755-dvfs: set %s khz=%u cur=%u pos=%u->%u clk=%u->%u dds=0x%x\n",
			cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL",
			khz, current_khz[cluster], cur->pos, opp->pos,
			cur->clk, opp->clk, dds);

	/* Normal path: FHCTL. Posdiv transitions are kept for debug only
	 * (test_freq) and are not exposed to cpufreq while allow_posdiv=0. */
	if (opp->pos != cur->pos && opp->pos > cur->pos) {
		set_posdiv(cluster, opp->pos);
		pos_changed = true;
	}

	if (fhctl_set_dds(cluster, dds)) {
		/* Put dividers, CCI and posdiv back if FHCTL failed. */
		if (pos_changed)
			set_posdiv(cluster, cur->pos);
		write_mask(infracfg_base + CKDIV1_BUS, GENMASK(4, 0),
			   cci_div_sel(cur->cci));
		write_mask(infracfg_base + ckdiv_off, GENMASK(4, 0),
			   clkdiv_sel(cur->clk));
		set_cci_source(cluster, current_khz[cluster]);
		if (rail_up)
			rail_set_uv(actual_rail);
		return -EIO;
	}

	if (opp->pos != cur->pos && opp->pos < cur->pos)
		set_posdiv(cluster, opp->pos);

	set_cci_source(cluster, opp->khz);

	/* Decrease dividers only after the PLL is stable. */
	if (opp->cci < cur->cci)
		write_mask(infracfg_base + CKDIV1_BUS, GENMASK(4, 0),
			   cci_div_sel(opp->cci));
	if (opp->clk < cur->clk)
		write_mask(infracfg_base + ckdiv_off, GENMASK(4, 0),
			   clkdiv_sel(opp->clk));

	current_khz[cluster] = khz;

	if (volt_scaling && actual_rail && target_rail < actual_rail) {
		ret = rail_set_uv(target_rail);
		if (ret)
			pr_err("mt6755-dvfs: lower rail to %u uV failed: %d\n",
			       target_rail, ret);
	}

	return 0;
}

int mt6755_dvfs_set_freq(unsigned int cluster, unsigned int khz)
{
	int ret;

	mutex_lock(&mt6755_dvfs_lock);
	ret = __mt6755_dvfs_set_freq(cluster, khz);
	mutex_unlock(&mt6755_dvfs_lock);
	return ret;
}

static int mt6755_dvfs_test_freq(unsigned int cluster, unsigned int khz)
{
	bool saved_allow;
	unsigned int old;
	int ret, ret2;

	if (cluster > MT6755_DVFS_CLUSTER_L)
		return -EINVAL;
	if (find_opp_full(cluster, khz) < 0)
		return -EINVAL;

	mutex_lock(&mt6755_dvfs_lock);
	saved_allow = allow_posdiv;
	allow_posdiv = true;
	test_mode = true;
	old = current_khz[cluster];

	ret = __mt6755_dvfs_set_freq(cluster, khz);
	pr_info("mt6755-dvfs: test %s %u kHz -> ret=%d readback=%u kHz\n",
		cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL",
		khz, ret, __read_freq(cluster, true));

	/* Return to the previous OPP so a failed test does not leave the
	 * cluster outside the safe cpufreq table. Restore through the normal
	 * FHCTL path so PLL/FHCTL state is left sane after a direct test. */
	test_mode = false;
	ret2 = __mt6755_dvfs_set_freq(cluster, old);
	pr_info("mt6755-dvfs: test %s restore %u kHz -> ret=%d readback=%u kHz\n",
		cluster == MT6755_DVFS_CLUSTER_L ? "L" : "LL",
		old, ret2, __read_freq(cluster, true));

	allow_posdiv = saved_allow;
	mutex_unlock(&mt6755_dvfs_lock);
	return ret ? ret : ret2;
}

static int test_freq_set(const char *val, const struct kernel_param *kp)
{
	unsigned int khz;
	int ret;

	ret = kstrtouint(val, 0, &khz);
	if (ret)
		return ret;
	test_freq = khz;
	return mt6755_dvfs_test_freq(test_cluster, khz);
}

unsigned int mt6755_dvfs_get_freq(unsigned int cluster)
{
	if (cluster > MT6755_DVFS_CLUSTER_L)
		return 0;
	current_khz[cluster] = mt6755_dvfs_read_freq(cluster);
	return current_khz[cluster];
}

unsigned int mt6755_dvfs_min_freq(unsigned int cluster)
{
	if (cluster > MT6755_DVFS_CLUSTER_L)
		return 0;
	return mt6755_opps[cluster][num_freq(cluster) - 1].khz;
}

unsigned int mt6755_dvfs_max_freq(unsigned int cluster)
{
	return mt6755_opps[cluster][0].khz;
}

unsigned int mt6755_dvfs_freq(unsigned int cluster, unsigned int index)
{
	if (cluster > MT6755_DVFS_CLUSTER_L || index >= num_freq(cluster))
		return 0;
	return mt6755_opps[cluster][index].khz;
}

unsigned int mt6755_dvfs_round_freq(unsigned int cluster, unsigned int khz)
{
	unsigned int i;

	if (cluster > MT6755_DVFS_CLUSTER_L)
		return 0;

	for (i = 0; i < num_freq(cluster); i++)
		if (khz >= mt6755_opps[cluster][i].khz)
			return mt6755_opps[cluster][i].khz;
	return mt6755_dvfs_min_freq(cluster);
}

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6755 register-based CPU DVFS helpers");
