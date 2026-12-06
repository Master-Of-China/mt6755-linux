// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal register-based CPU DVFS for MediaTek MT6755 (Helio P10).
 *
 * The ARM PLLs are changed through FHCTL/DVFS, following the vendor
 * mt_freqhopping.c sequence. Writing ARMCAxPLL_CON1 directly while the
 * cluster runs from that PLL is not safe and was the cause of an earlier
 * hang.
 *
 * Voltage is deliberately left at what the bootloader configured. By
 * default posdiv changes are disabled (allow_posdiv=0), so the big
 * cluster only exposes the 1196..1807 MHz group that uses posdiv=1.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/soc/mediatek/mt6755-dvfs.h>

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

/* Provided by drivers/soc/mediatek/mt6755-pmic-access.c. */
extern int mt6755_pmic_read(u16 adr, u16 *val);

#define FH_SFSTRX_EN		BIT(2)	/* DVFS mode */
#define FH_FHCTLX_EN		BIT(0)	/* hopping control */
#define MASK21B			0x1fffff
#define PLL_CHG			BIT(31)

struct mt6755_opp {
	unsigned int khz;
	unsigned int pos;
	unsigned int clk;
	unsigned int cci;
};

/* Vendor FP(khz, pos, clk, cci) tables. */
static const struct mt6755_opp mt6755_opps[2][8] = {
	[MT6755_DVFS_CLUSTER_LL] = {
		{ 1001000, 2, 1, 2 },
		{  910000, 2, 1, 2 },
		{  819000, 2, 1, 2 },
		{  689000, 2, 1, 2 },
		{  598000, 2, 1, 2 },
		{  494000, 2, 2, 4 },
		{  338000, 2, 2, 4 },
		{  156000, 2, 4, 6 },
	},
	[MT6755_DVFS_CLUSTER_L] = {
		{ 1807000, 1, 1, 2 },
		{ 1651000, 1, 1, 2 },
		{ 1495000, 1, 1, 2 },
		{ 1196000, 1, 1, 2 },
		{ 1027000, 2, 1, 2 },
		{  871000, 2, 1, 2 },
		{  663000, 2, 1, 2 },
		{  286000, 2, 2, 4 },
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

static bool allow_posdiv;
module_param(allow_posdiv, bool, 0644);
MODULE_PARM_DESC(allow_posdiv, "Allow changing PLL posdiv (crossing 1196/1027 MHz)");

static bool use_sema;
module_param(use_sema, bool, 0644);
MODULE_PARM_DESC(use_sema, "Use the secure-DVFS HP_EN semaphore (default: off)");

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
	if (cluster == MT6755_DVFS_CLUSTER_L && !allow_posdiv)
		return 4;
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
	u32 con1;

	/* 1. sync NCPO to FHCTL DDS */
	con1 = readl(apmixed_base + con1_off);
	writel((con1 & MASK21B) | PLL_CHG, fhctl_base + FHCTL_DDS(pll));

	/* 2. enable DVFS and hopping control */
	write_mask(cfg, FH_SFSTRX_EN | FH_FHCTLX_EN,
		   FH_SFSTRX_EN | FH_FHCTLX_EN);
	writel(0x06003c97, fhctl_base + FHCTL_SLOPE0);

	/* 3. switch the PLL to FHCTL (serialised with secure DVFS) */
	if (sema_get())
		return -EBUSY;
	write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), BIT(pll));
	sema_put();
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
		if (!sema_get()) {
			write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), 0);
			sema_put();
		}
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
	if (!sema_get()) {
		write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), 0);
		sema_put();
	}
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
	u32 con1;

	/*
	 * Vendor adjust_posdiv() disables FHCTL/SSC for this PLL first.
	 * Writing CON1 while FHCTL DVFS is still enabled can hang.
	 */
	write_mask(fhctl_base + FHCTL_CFG(pll),
		   FH_SFSTRX_EN | FH_FHCTLX_EN, 0);
	write_mask(fhctl_base + FHCTL_HP_EN, BIT(pll), 0);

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

	/*
	 * Only the two ARM PLLs.  The vendor initialises all nine PLLs very
	 * early, before display/DDR/MM PLLs are in use; doing that here would
	 * reset clocks that other drivers already rely on.
	 */
	for (pll = 0; pll < 2; pll++) {
		write_mask(fhctl_base + FHCTL_CLK_CON, BIT(pll), BIT(pll));
		write_mask(fhctl_base + FHCTL_RST_CON, BIT(pll), 0);
		udelay(1);
		write_mask(fhctl_base + FHCTL_RST_CON, BIT(pll), BIT(pll));
		writel(0, fhctl_base + FHCTL_CFG(pll));
		writel(0, fhctl_base + FHCTL_UPDNLMT(pll));
		writel(0, fhctl_base + FHCTL_DDS(pll));
	}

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

int mt6755_dvfs_init(void)
{
	u16 val;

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

	if (mt6755_pmic_read(MT6351_BUCK_VSRAM_PROC_CON5, &val) == 0)
		pr_info("mt6755-dvfs: VSRAM raw=0x%x (%u mV); VPROC is MT6311/extbuck\n",
			val, ((val & MT6351_VSRAM_VOSEL_MASK) * 625 + 60000) / 100);
	else
		pr_info("mt6755-dvfs: VSRAM read failed; VPROC is MT6311/extbuck\n");

	pr_info("mt6755-dvfs: FHCTL ready (writes %s, posdiv %s, sema %s)\n",
		enable ? "ARMED" : "disabled",
		allow_posdiv ? "enabled" : "locked",
		use_sema ? (sema_base ? "on" : "missing") : "off");
	return 0;
}

static int __mt6755_dvfs_set_freq(unsigned int cluster, unsigned int khz)
{
	const struct mt6755_opp *cur, *opp;
	unsigned int ckdiv_off, dds;
	bool pos_changed = false;
	int idx;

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
