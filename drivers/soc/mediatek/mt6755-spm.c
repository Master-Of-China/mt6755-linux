// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6755 SPM/PCM support.
 *
 * Step 1 (read-only foundation):
 *  - validate the DRAM/PHY state against the vendor SPM golden settings;
 *  - load and parse the PCM blobs shipped in /vendor/firmware;
 *  - expose the PCM state registers for diagnostics.
 *
 * Step 2 (behind explicit debug switches, all off by default):
 *  - program the PMIC wrapper command table for the NORMAL/SUSPEND/
 *    DEEPIDLE phases, reusing the mainline pwrap/MT6351 helpers;
 *  - port the vendor suspend power-control and wakeup setup;
 *  - kick the suspend PCM and report the wake status.
 *
 * The PCM kick really puts the SoC to sleep.  It stays behind
 * allow_suspend (default 0) and refuses to run while secondary CPUs are
 * online unless allow_smp is also set.  See the module parameters.
 */

#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <linux/workqueue.h>
#include <asm/barrier.h>
#include <asm/sysreg.h>
#include <asm/unaligned.h>

#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184
#define SPM_POWER_ON_VAL0	0x004
#define SPM_POWER_ON_VAL1	0x008
#define SPM_MD1_PWR_CON		0x320
#define SPM_C2K_PWR_CON		0x328
#define SPM_CONN_PWR_CON	0x32c

#define PCM_CON0		0x018
#define PCM_CON1		0x01c
#define PCM_IM_PTR		0x020
#define PCM_IM_LEN		0x024
#define PCM_REG_DATA_INI	0x028
#define PCM_PWR_IO_EN		0x02c
#define PCM_EVENT_VECTOR0	0x040
#define PCM_REG0_DATA		0x100
#define PCM_REG1_DATA		0x104
#define PCM_REG15_DATA		0x13c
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

/*
 * Vendor CPU-PDN dormant preparation.  Before mt_cpu_dormant() the vendor
 * SPM code masks every GIC IRQ except the SPM wake IRQ, then clones the GIC
 * configuration into the always-on SYS_CIRQ so the wake event still reaches
 * the core while the GIC is powered down.
 *
 * Addresses from the vendor DTS: GIC distributor 0x10231000, INT_POL_CTL0
 * 0x10200620 (GIC reg index 2 in the vendor binding), SYS_CIRQ 0x10204000
 * (168 lines, SPI offset 72 => GIC IRQ 104..271).
 */
#define MT6755_GIC_DIST_PHYS		0x10231000
#define MT6755_INT_POL_PHYS		0x10200620
#define MT6755_CIRQ_PHYS		0x10204000
#define MT6755_GIC_DIST_ENABLE_SET	0x100
#define MT6755_GIC_DIST_ENABLE_CLEAR	0x180
#define MT6755_GIC_DIST_CONFIG		0xc00
#define MT6755_GIC_DIST_PENDING		0x200
#define MT6755_GIC_ENABLE_WORDS		9
#define MT6755_CIRQ_IRQ_NUM		168
#define MT6755_CIRQ_WORDS		6
#define MT6755_CIRQ_TO_IRQ		104
#define MT6755_CIRQ_STA			0x000
#define MT6755_CIRQ_ACK			0x040
#define MT6755_CIRQ_MASK_SET		0x0c0
#define MT6755_CIRQ_MASK_CLR		0x100
#define MT6755_CIRQ_SENS_SET		0x180
#define MT6755_CIRQ_SENS_CLR		0x1c0
#define MT6755_CIRQ_POL_SET		0x240
#define MT6755_CIRQ_POL_CLR		0x280
#define MT6755_CIRQ_CON			0x300
#define MT6755_CIRQ_CON_EN		BIT(0)
#define MT6755_CIRQ_CON_EDGE_ONLY	BIT(1)
#define MT6755_CIRQ_CON_FLUSH		BIT(2)

#define PCM_REG12_EXT_DATA	0x144
#define PCM_REG13_DATA		0x134

#define SPM_CPU_WAKEUP_EVENT	0x0b0
#define SPM_WAKEUP_EVENT_MASK	0x0c4
#define PCM_TIMER_EN		BIT(5)
#define SPM_IRQ_STA		0x158
#define SPM_WAKEUP_STA		0x15c
#define SPM_WAKEUP_EXT_STA	0x160
#define SUBSYS_IDLE_STA		0x170
#define SPM_MAS_PAUSE_MASK_B	0x408
#define SPM_MAS_PAUSE2_MASK_B	0x40c
#define SPM_BSI_D0_SR		0x41c
#define SPM_BSI_D1_SR		0x420
#define SPM_BSI_D2_SR		0x424
#define SPM_SW_FLAG		0x600
#define SPM_SW_DEBUG		0x604
#define SPM_SW_RSV_0		0x608
#define SPM_SW_INT_CLEAR	0x094

#define ISRM_RET_IRQ_AUX	0x0003fe00
#define ISRM_ALL_EXC_TWAM	ISRM_RET_IRQ_AUX
#define ISRC_ALL_EXC_TWAM	BIT(3)
#define ISRS_SW_INT0		BIT(4)
#define PCM_SW_INT_ALL		0x000003ff
#define PCM_PWRIO_EN_R0		BIT(0)
#define PCM_PWRIO_EN_R7		BIT(7)
#define SPM_LOCK_INFRA_DCM	BIT(5)

/* struct pcm_desc fields that follow the code block (size..vec15) */
#define PCM_DESC_BYTES		72
#define PCM_VECS		16

/* ---- PMIC wrapper command table (vendor mt_spm_pmic_wrap.c) ---- */

/* INFRA_AO clock-gate window; the PCM gates the i2c3 clock. */
#define INFRA_PDN_CLR0		0x084
#define INFRA0_I2C3_CLK		BIT(14)

#define PWRAP_DVFS_ADR0		0x10c
#define PWRAP_DVFS_WDATA0	0x110
#define PWRAP_DVFS_STRIDE	8
#define PMIC_WRAP_CMDS		16

#define MT6351_TOP_CON			0x0204
#define MT6351_BUCK_VCORE_CON5		0x060a
#define MT6351_BUCK_VSRAM_PROC_CON5	0x06aa
#define MT6351_LDO_VSRAM_PROC_CON0	0x0a5e
/* Vendor spm_suspend_post_process() PMIC registers. */
#define MT6351_STRUP_CON4		0x0008
#define MT6351_STRUP_CON6		0x000c
#define MT6351_TOP_CKPDN_CON3		0x024c
#define MT6351_TOP_CKHWEN_CON0		0x0282

#define MT6351_VSRAM_PROC_EN		BIT(1)
#define MT6351_SRCLKEN_IN2_EN		BIT(3)

#define PMIC_VAL(uv)		((((uv) - 60000 + 625 - 1) / 625) & 0x7f)

enum mt6755_pmic_phase {
	PMIC_PHASE_NORMAL,
	PMIC_PHASE_SUSPEND,
	PMIC_PHASE_DEEPIDLE,
	PMIC_PHASE_NR,
};

enum {
	IDX_NM_RESERVE1,
	IDX_NM_RESERVE2,
	IDX_NM_VCORE_HPM,
	IDX_NM_VCORE_TRANS2,
	IDX_NM_VCORE_TRANS1,
	IDX_NM_VCORE_LPM,
	NR_IDX_NM,
};

enum {
	IDX_SP_VSRAM_PWR_ON,
	IDX_SP_VSRAM_SHUTDOWN,
	IDX_SP_VCORE_HPM,
	IDX_SP_VCORE_TRANS2,
	IDX_SP_VCORE_TRANS1,
	IDX_SP_VCORE_LPM,
	NR_IDX_SP,
};

enum {
	IDX_DI_VSRAM_NORMAL,
	IDX_DI_VSRAM_SLEEP,
	IDX_DI_VCORE_HPM,
	IDX_DI_VCORE_TRANS2,
	IDX_DI_VCORE_TRANS1,
	IDX_DI_VCORE_LPM,
	IDX_DI_SRCLKEN_IN2_NORMAL,
	IDX_DI_SRCLKEN_IN2_SLEEP,
	NR_IDX_DI,
};

struct mt6755_pmic_cmd {
	u16 adr;
	u16 wdata;
};

struct mt6755_pmic_wrap {
	struct mt6755_pmic_cmd cmd[PMIC_PHASE_NR][PMIC_WRAP_CMDS];
	u16 nr[PMIC_PHASE_NR];
	enum mt6755_pmic_phase phase;
};

/* ---- SPM suspend flags (vendor sleep_def.h) ---- */

#define SPM_FLAG_DIS_CPU_PDN		BIT(0)
#define SPM_FLAG_DIS_INFRA_PDN		BIT(1)
#define SPM_FLAG_DIS_DDRPHY_PDN		BIT(2)
#define SPM_FLAG_DIS_VCORE_DVS		BIT(3)
#define SPM_FLAG_DIS_VCORE_DFS		BIT(4)
#define SPM_FLAG_DIS_DPD		BIT(5)
#define SPM_FLAG_DIS_MD_INFRA_PDN	BIT(7)
#define SPM_FLAG_DIS_VPROC_VSRAM_DVS	BIT(9)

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

struct mt6755_wake_status {
	u32 assert_pc;
	u32 r12;
	u32 r12_ext;
	u32 raw_sta;
	u32 raw_ext_sta;
	u32 wake_misc;
	u32 timer_out;
	u32 r13;
	u32 idle_sta;
	u32 debug_flag;
	u32 event_reg;
	u32 isr;
};

struct mt6755_spm_state {
	u32 ap_standby_con;
	u32 src_req;
	u32 src_mask;
	u32 src2_mask;
	u32 clk_con;
	u32 wfi[8];
	u32 wakeup_event_mask;
	u32 irq_mask;
	u32 pcm_timer_val;
	u32 pcm_con1;
	u32 mas_pause;
	u32 mas_pause2;
	u32 pcm_pwr_io;
	u32 cpu_wakeup;
};

struct mt6755_spm {
	struct device *dev;
	struct regmap *spm;
	void __iomem *ddrphy;
	void __iomem *pwrap;
	void __iomem *gic_dist;
	void __iomem *intpol;
	void __iomem *cirq;
	u32 gic_saved[MT6755_GIC_ENABLE_WORDS];
	u16 pmic_auxadc_ck_pdn_hwen;
	u16 pmic_efuse_ck_pdn;
	bool pmic_auxadc_ck_saved;
	bool pmic_efuse_ck_saved;
	struct regmap *infracfg;
	void __iomem *pcm_mem;
	phys_addr_t pcm_mem_phys;
	size_t pcm_mem_size;
	size_t pcm_mem_used;
	/* protects the PMIC wrap table and the pwrap DVFS registers */
	struct mutex wrap_lock;
	struct mt6755_pmic_wrap wrap;
	int irq;
	struct dentry *root;
	struct delayed_work load_work;
	unsigned int load_tries;
	unsigned int wake_seq;
	struct mt6755_wake_status wake;
	struct mt6755_pcm_info pcm[ARRAY_SIZE(mt6755_pcm_fw)];
	/* module parameters saved while s2idle_cpu_pdn is active */
	struct {
		unsigned int suspend_flags;
		unsigned int psci_state;
		bool use_psci;
		bool vendor_dormant;
		bool vendor_cirq;
		bool valid;
	} s2idle_saved;
	bool s2idle_cpus_offlined;
	struct delayed_work s2idle_online_work;
};

static struct mt6755_spm *mt6755_spm_global;

static bool allow_pcm;
module_param(allow_pcm, bool, 0644);
MODULE_PARM_DESC(allow_pcm, "Allow SPM PCM register writes (reset+fetch); default off");

static bool allow_wrap;
module_param(allow_wrap, bool, 0644);
MODULE_PARM_DESC(allow_wrap, "Allow manual PMIC-wrap phase switching; default off");

static bool allow_suspend;
module_param(allow_suspend, bool, 0644);
MODULE_PARM_DESC(allow_suspend, "Allow the PCM suspend kick; default off");

static bool allow_smp;
module_param(allow_smp, bool, 0644);
MODULE_PARM_DESC(allow_smp, "Allow the PCM kick with secondary CPUs online; default off");

static unsigned int suspend_flags =
	SPM_FLAG_DIS_CPU_PDN | SPM_FLAG_DIS_INFRA_PDN |
	SPM_FLAG_DIS_DDRPHY_PDN | SPM_FLAG_DIS_DPD |
	SPM_FLAG_DIS_VCORE_DVS | SPM_FLAG_DIS_VCORE_DFS |
	SPM_FLAG_DIS_VPROC_VSRAM_DVS;
module_param(suspend_flags, uint, 0644);
MODULE_PARM_DESC(suspend_flags, "PCM flags for the first suspend tests (default: keep CPU/INFRA/DDRPHY and rails on; MD infra flag is derived from MD1/C2K/CONN power state)");

static unsigned int suspend_timer = 2;
module_param(suspend_timer, uint, 0644);
MODULE_PARM_DESC(suspend_timer, "PCM timer wake in seconds for the suspend test (default 2)");

static bool s2idle_kick;
module_param(s2idle_kick, bool, 0644);
MODULE_PARM_DESC(s2idle_kick, "Run the SPM kick from the s2idle syscore phase (default off)");

/*
 * Real CPU+INFRA PDN needs a single online CPU: PSCI CPU_SUSPEND with
 * affinity_level 1 can only power the cluster down when the other cores
 * are offline, and the vendor GIC/CIRQ save path assumes one core.  When
 * this is enabled a priority-1 PM notifier offlines CPU1-7 before the PM
 * core disables hotplug, and .prepare forces the validated 0x2bc /
 * PSCI 0x1010000 / vendor-dormant configuration for the transition.
 * A deferred work onlines the CPUs again after PM_POST_SUSPEND.  It is
 * opt-in because it changes the suspend path.
 */
static bool s2idle_cpu_pdn;
module_param(s2idle_cpu_pdn, bool, 0644);
MODULE_PARM_DESC(s2idle_cpu_pdn,
		 "Offline CPU1-7 and run CPU+INFRA PDN from s2idle (default off)");

/*
 * Chunked sleep: exit the s2idle loop as soon as the one-shot PCM kick
 * returns, instead of idling until an RTC/EINT.  A userspace loop can
 * then re-enter s2idle immediately.  This keeps every PCM kick shorter
 * than the WDT timeout, so the WDT can stay enabled for long idle.
 */
static bool s2idle_chunked;
module_param(s2idle_chunked, bool, 0644);
MODULE_PARM_DESC(s2idle_chunked,
		 "Exit the s2idle loop after each PCM kick (default off)");

static unsigned int s2idle_timer = 5;
module_param(s2idle_timer, uint, 0644);
MODULE_PARM_DESC(s2idle_timer, "PCM timer fallback used by the s2idle kick (default 5 s)");

static bool mask_timer = true;
module_param(mask_timer, bool, 0644);
MODULE_PARM_DESC(mask_timer, "Mask the arch timer around the PCM WFI (default on)");

/*
 * Keep the hardware watchdog enabled by default, as requested.  The
 * userspace daemon cannot ping while the kick holds IRQs off, so a kick
 * longer than the WDT timeout resets the phone instead of hanging.  Set
 * pause_wdt=1 only for long, explicitly agreed measurements.
 */
static bool pause_wdt;
module_param(pause_wdt, bool, 0644);
MODULE_PARM_DESC(pause_wdt, "Stop the watchdog around the kick (default off)");

/*
 * Hardware fallback for experiments with pause_wdt=1: arm the PCM
 * watchdog for timer + 30 s.  If the PCM/PSCI never returns, the SPM
 * resets the SoC without needing the AP watchdog.  Off by default; the
 * vendor uses the same mechanism (SPM_PCMWDT_EN).
 */
static bool pcm_wdt;
module_param(pcm_wdt, bool, 0644);
MODULE_PARM_DESC(pcm_wdt, "Arm the PCM watchdog (timer + 30 s) around the kick (default off)");

/*
 * Use PSCI CPU_SUSPEND instead of a bare WFI.  This is what the vendor
 * mt_cpu_dormant() path does when CPU PDN is enabled: the CPU context
 * is saved by cpu_suspend() and ATF powers the core down/up.  Off by
 * default so the existing raw-WFI path stays unchanged.
 */
static bool use_psci;
module_param(use_psci, bool, 0644);
MODULE_PARM_DESC(use_psci, "Use PSCI CPU_SUSPEND instead of raw WFI (default off)");

static unsigned int psci_state = 0x00010000;
module_param(psci_state, uint, 0644);
MODULE_PARM_DESC(psci_state, "PSCI power state passed to CPU_SUSPEND (default 0x00010000)");

/*
 * Vendor mt_cpu_dormant() preparation: mask all GIC IRQs except the SPM
 * wake IRQ and clone the GIC state into SYS_CIRQ.  This happens inside
 * kick_atomic(), i.e. after pcm_load + PMIC wrap and just before the PCM
 * kick, so the pwrap IRQ is not masked during the PMIC accesses.
 */
static bool vendor_dormant;
module_param(vendor_dormant, bool, 0644);
MODULE_PARM_DESC(vendor_dormant, "Arm vendor GIC mask + CIRQ around the PCM kick");

static bool vendor_cirq = true;
module_param(vendor_cirq, bool, 0644);
MODULE_PARM_DESC(vendor_cirq, "Clone GIC state into SYS_CIRQ when vendor_dormant is set");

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

	if (!allow_pcm && !allow_suspend && !s2idle_cpu_pdn)
		return -EPERM;

	p = mt6755_spm_find_pcm(spm, name);
	if (!p)
		return -ENOENT;
	if (!p->fw || !p->code)
		return -ENODATA;

	/*
	 * REG1_DATA == 1 means the firmware was left in its VCORE-DVFS
	 * return state (a completed kick leaves it set).  Mirror the vendor
	 * recovery: wake the PCM, back up r0 into POWER_ON_VAL0, then stop
	 * r0/r7 and the PCM timer before resetting.  Without the r0 backup
	 * a second kick re-initialises r0 with a stale value and hangs.
	 */
	regmap_read(spm->spm, PCM_REG1_DATA, &r1);
	if (r1 == 1) {
		u32 con1_saved, sta, r0, val0, r15, fsm;
		int retry = 0;

		regmap_read(spm->spm, SPM_WAKEUP_EVENT_MASK, &con1_saved);
		regmap_write(spm->spm, SPM_WAKEUP_EVENT_MASK,
			     con1_saved & ~BIT(0));
		regmap_write(spm->spm, SPM_CPU_WAKEUP_EVENT, 1);
		do {
			regmap_read(spm->spm, SPM_IRQ_STA, &sta);
			if (sta & BIT(3))
				break;
			udelay(1);
		} while (++retry < 2000);
		regmap_write(spm->spm, SPM_CPU_WAKEUP_EVENT, 0);
		regmap_write(spm->spm, SPM_WAKEUP_EVENT_MASK, con1_saved);

		regmap_read(spm->spm, PCM_REG0_DATA, &r0);
		regmap_read(spm->spm, SPM_POWER_ON_VAL0, &val0);
		if (val0 != r0) {
			dev_info(spm->dev,
				 "PCM r0 backup: VAL0 0x%08x -> 0x%08x\n",
				 val0, r0);
			regmap_write(spm->spm, SPM_POWER_ON_VAL0, r0);
		}

		regmap_write(spm->spm, PCM_PWR_IO_EN, 0);
		regmap_read(spm->spm, PCM_CON1, &con1_saved);
		regmap_write(spm->spm, PCM_CON1,
			     SPM_REGWR_CFG_KEY |
			     (con1_saved & ~PCM_TIMER_EN));

		/*
		 * Vendor __spm_reset_and_init_pcm(): the root IRQ ack can
		 * time out even when the PCM already returned to its idle
		 * state (r15 == 0 and FSM == default).  Check the real state
		 * instead of warning on every subsequent kick.
		 */
		regmap_read(spm->spm, PCM_REG15_DATA, &r15);
		regmap_read(spm->spm, PCM_FSM_STA, &fsm);
		regmap_read(spm->spm, SPM_IRQ_STA, &sta);
		if (retry >= 2000) {
			if (r15 == 0 && (fsm & 0x7fffff) == PCM_FSM_STA_DEF)
				dev_dbg(spm->dev,
					"PCM recovery idle without IRQ ack (fsm=0x%08x)\n",
					fsm);
			else
				dev_err(spm->dev,
					"PCM not idle after recovery wakeup: r15=0x%08x fsm=0x%08x irq=0x%08x\n",
					r15, fsm, sta);
		}
	}

	if (!p->code_buf) {
		if (spm->pcm_mem) {
			size_t off = ALIGN(spm->pcm_mem_used, 64);

			if (off + p->code_len > spm->pcm_mem_size)
				return -ENOSPC;
			p->code_buf = spm->pcm_mem + off;
			p->code_dma = spm->pcm_mem_phys + off;
			memcpy_toio((void __iomem *)p->code_buf, p->code,
				    p->code_len);
			wmb();
			spm->pcm_mem_used = off + ALIGN(p->code_len, 64);
		} else {
			p->code_buf = dma_alloc_coherent(spm->dev, p->code_len,
							 &p->code_dma,
							 GFP_KERNEL);
			if (!p->code_buf)
				return -ENOMEM;
			memcpy(p->code_buf, p->code, p->code_len);
		}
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

/* ---- step 2: PMIC wrapper command table ---- */

/* Provided by mt6755-pmic-access.c (CONFIG_MTK_PMIC_WRAP). */
extern int mt6755_pmic_read(u16 adr, u16 *val);
extern int mt6755_pmic_rmw(u16 adr, u16 mask, int shift, u16 val);

static void mt6755_spm_wrap_table_init(struct mt6755_spm *spm)
{
	struct mt6755_pmic_wrap *w = &spm->wrap;

	memset(w, 0, sizeof(*w));
	w->phase = PMIC_PHASE_NR;

	w->nr[PMIC_PHASE_NORMAL] = NR_IDX_NM;
	w->cmd[PMIC_PHASE_NORMAL][IDX_NM_VCORE_HPM] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(100000) };
	w->cmd[PMIC_PHASE_NORMAL][IDX_NM_VCORE_TRANS2] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(96250) };
	w->cmd[PMIC_PHASE_NORMAL][IDX_NM_VCORE_TRANS1] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(93125) };
	w->cmd[PMIC_PHASE_NORMAL][IDX_NM_VCORE_LPM] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(90000) };

	w->nr[PMIC_PHASE_SUSPEND] = NR_IDX_SP;
	w->cmd[PMIC_PHASE_SUSPEND][IDX_SP_VSRAM_PWR_ON] =
		(struct mt6755_pmic_cmd){ MT6351_LDO_VSRAM_PROC_CON0,
					  MT6351_VSRAM_PROC_EN };
	w->cmd[PMIC_PHASE_SUSPEND][IDX_SP_VSRAM_SHUTDOWN] =
		(struct mt6755_pmic_cmd){ MT6351_LDO_VSRAM_PROC_CON0, 0 };
	w->cmd[PMIC_PHASE_SUSPEND][IDX_SP_VCORE_HPM] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(100000) };
	w->cmd[PMIC_PHASE_SUSPEND][IDX_SP_VCORE_TRANS2] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(96250) };
	w->cmd[PMIC_PHASE_SUSPEND][IDX_SP_VCORE_TRANS1] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(93125) };
	w->cmd[PMIC_PHASE_SUSPEND][IDX_SP_VCORE_LPM] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(90000) };

	w->nr[PMIC_PHASE_DEEPIDLE] = NR_IDX_DI;
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_VSRAM_NORMAL] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VSRAM_PROC_CON5,
					  PMIC_VAL(100000) };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_VSRAM_SLEEP] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VSRAM_PROC_CON5,
					  PMIC_VAL(70001) };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_VCORE_HPM] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(100000) };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_VCORE_TRANS2] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(96250) };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_VCORE_TRANS1] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(93125) };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_VCORE_LPM] =
		(struct mt6755_pmic_cmd){ MT6351_BUCK_VCORE_CON5,
					  PMIC_VAL(90000) };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_SRCLKEN_IN2_NORMAL] =
		(struct mt6755_pmic_cmd){ MT6351_TOP_CON,
					  MT6351_SRCLKEN_IN2_EN };
	w->cmd[PMIC_PHASE_DEEPIDLE][IDX_DI_SRCLKEN_IN2_SLEEP] =
		(struct mt6755_pmic_cmd){ MT6351_TOP_CON, 0 };
}

static void mt6755_spm_wrap_set_cmd(struct mt6755_spm *spm,
				    enum mt6755_pmic_phase phase, int idx,
				    u16 wdata)
{
	struct mt6755_pmic_wrap *w = &spm->wrap;

	if (idx < 0 || idx >= w->nr[phase])
		return;

	mutex_lock(&spm->wrap_lock);
	w->cmd[phase][idx].wdata = wdata;
	if (w->phase == phase && spm->pwrap)
		writel(wdata, spm->pwrap + PWRAP_DVFS_WDATA0 +
			     PWRAP_DVFS_STRIDE * idx);
	mutex_unlock(&spm->wrap_lock);
}

static void mt6755_spm_wrap_set_phase(struct mt6755_spm *spm,
				      enum mt6755_pmic_phase phase)
{
	struct mt6755_pmic_wrap *w = &spm->wrap;
	unsigned int i;

	if (!spm->pwrap) {
		dev_warn_once(spm->dev, "pwrap not mapped, PMIC wrap off\n");
		return;
	}

	mutex_lock(&spm->wrap_lock);
	for (i = 0; i < w->nr[phase]; i++) {
		writel(w->cmd[phase][i].adr,
		       spm->pwrap + PWRAP_DVFS_ADR0 + PWRAP_DVFS_STRIDE * i);
		writel(w->cmd[phase][i].wdata,
		       spm->pwrap + PWRAP_DVFS_WDATA0 + PWRAP_DVFS_STRIDE * i);
	}
	w->phase = phase;
	mutex_unlock(&spm->wrap_lock);
}

/*
 * Mirror the vendor suspend pre-process: the PCM re-applies the whole
 * VSRAM LDO control register, so take the current value and only flip
 * the enable bit for the power-on / shutdown commands.
 */
static int mt6755_spm_wrap_suspend_pre(struct mt6755_spm *spm)
{
	u16 val;
	int ret;

	ret = mt6755_pmic_read(MT6351_LDO_VSRAM_PROC_CON0, &val);
	if (ret) {
		dev_err(spm->dev, "VSRAM read failed: %d\n", ret);
		return ret;
	}

	mt6755_spm_wrap_set_cmd(spm, PMIC_PHASE_SUSPEND,
				IDX_SP_VSRAM_PWR_ON,
				val | MT6351_VSRAM_PROC_EN);
	mt6755_spm_wrap_set_cmd(spm, PMIC_PHASE_SUSPEND,
				IDX_SP_VSRAM_SHUTDOWN,
				val & ~MT6351_VSRAM_PROC_EN);
	mt6755_spm_wrap_set_phase(spm, PMIC_PHASE_SUSPEND);
	return 0;
}

static void mt6755_spm_wrap_suspend_post(struct mt6755_spm *spm)
{
	mt6755_spm_wrap_set_phase(spm, PMIC_PHASE_NORMAL);
}

static int wrap_show(struct seq_file *s, void *unused)
{
	struct mt6755_spm *spm = s->private;
	static const char *const names[] = { "normal", "suspend", "deepidle" };
	struct mt6755_pmic_wrap *w = &spm->wrap;
	unsigned int p, i;

	seq_printf(s, "pwrap %s, phase %s\n",
		   spm->pwrap ? "mapped" : "missing",
		   w->phase < PMIC_PHASE_NR ? names[w->phase] : "invalid");
	for (p = 0; p < PMIC_PHASE_NR; p++) {
		seq_printf(s, "[%s] %u commands\n", names[p], w->nr[p]);
		for (i = 0; i < w->nr[p]; i++)
			seq_printf(s, "  %2u: adr=0x%04x wdata=0x%04x\n", i,
				   w->cmd[p][i].adr, w->cmd[p][i].wdata);
	}
	return 0;
}

static ssize_t wrap_write(struct file *file, const char __user *ubuf,
			  size_t count, loff_t *ppos)
{
	struct seq_file *m = file->private_data;
	struct mt6755_spm *spm = m->private;
	char buf[20];
	int phase;

	if (!allow_wrap)
		return -EPERM;
	if (!spm->pwrap)
		return -ENODEV;
	if (!count || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	strim(buf);

	if (!strcmp(buf, "normal"))
		phase = PMIC_PHASE_NORMAL;
	else if (!strcmp(buf, "suspend"))
		phase = PMIC_PHASE_SUSPEND;
	else if (!strcmp(buf, "deepidle"))
		phase = PMIC_PHASE_DEEPIDLE;
	else
		return -EINVAL;

	mt6755_spm_wrap_set_phase(spm, phase);
	dev_info(spm->dev, "PMIC wrap phase -> %s\n", buf);
	return count;
}

static int wrap_open(struct inode *inode, struct file *file)
{
	return single_open(file, wrap_show, inode->i_private);
}

static const struct file_operations wrap_fops = {
	.open = wrap_open,
	.read = seq_read,
	.write = wrap_write,
	.llseek = seq_lseek,
	.release = single_release,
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
	u32 con0, con1, ptr, len, fsm, r1, r15;

	regmap_read(spm->spm, PCM_CON0, &con0);
	regmap_read(spm->spm, PCM_CON1, &con1);
	regmap_read(spm->spm, PCM_IM_PTR, &ptr);
	regmap_read(spm->spm, PCM_IM_LEN, &len);
	regmap_read(spm->spm, PCM_REG1_DATA, &r1);
	regmap_read(spm->spm, PCM_REG15_DATA, &r15);
	regmap_read(spm->spm, PCM_FSM_STA, &fsm);

	seq_printf(s, "PCM_CON0=0x%08x PCM_CON1=0x%08x\n", con0, con1);
	seq_printf(s, "IM_PTR=0x%08x IM_LEN=0x%08x\n", ptr, len);
	seq_printf(s, "REG1_DATA=0x%08x REG15_DATA=0x%08x FSM_STA=0x%08x (def 0x%08x)\n",
		   r1, r15, fsm, PCM_FSM_STA_DEF);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(state);

/* ---- step 2: power control / wakeup port (not wired to the kick yet) ---- */

#define SPM_CLK_CON		0x00c
#define SPM_AP_STANDBY_CON	0x014
#define PCM_TIMER_VAL		0x030
#define PCM_WDT_VAL		0x034
#define PCM_WDT_TIMEOUT		(30 * 32768)
#define SPM_IRQ_MASK		0x0b4
#define SPM_SRC_REQ		0x0b8
#define SPM_SRC_MASK		0x0bc
#define SPM_SRC2_MASK		0x0c0
#define MP0_CPU0_WFI_EN		0x530
#define MP1_CPU0_WFI_EN		0x540

#define SRCCLKENI_MASK_B	BIT(23)
#define CC_SRCLKENA_MASK_0	BIT(6)
#define SPM_TWAM_IRQ_MASK	BIT(2)
#define WFI_OP_AND		1

/* Wake sources used by the vendor suspend scenario. */
#define WAKE_SRC_PCM_TIMER	BIT(0)
#define WAKE_SRC_MD32_WDT	BIT(1)
#define WAKE_SRC_KP_IRQ		BIT(2)
#define WAKE_SRC_CONN2AP	BIT(5)
#define WAKE_SRC_EINT		BIT(6)
#define WAKE_SRC_CONN_WDT	BIT(7)
#define WAKE_SRC_CCIF0		BIT(8)
#define WAKE_SRC_MD32_SPM_IRQ	BIT(10)
#define WAKE_SRC_USB_CDSC	BIT(14)
#define WAKE_SRC_USB_POWERDWN	BIT(15)
#define WAKE_SRC_EINT_SECURE	BIT(17)
#define WAKE_SRC_CCIF1		BIT(18)
#define WAKE_SRC_MD2_WDT	BIT(23)
#define WAKE_SRC_MD1_WDT	BIT(25)
#define WAKE_SRC_CLDMA		BIT(26)
#define WAKE_SRC_SEJ_WDT_GPT	BIT(27)
#define WAKE_SRC_ALL_MD32	BIT(28)

#define WAKE_SRC_FOR_SUSPEND	(WAKE_SRC_PCM_TIMER | WAKE_SRC_MD32_WDT | \
				 WAKE_SRC_KP_IRQ | WAKE_SRC_CONN2AP | \
				 WAKE_SRC_EINT | WAKE_SRC_CONN_WDT | \
				 WAKE_SRC_CCIF0 | WAKE_SRC_CCIF1 | \
				 WAKE_SRC_MD32_SPM_IRQ | WAKE_SRC_USB_CDSC | \
				 WAKE_SRC_USB_POWERDWN | WAKE_SRC_EINT_SECURE | \
				 WAKE_SRC_MD1_WDT | WAKE_SRC_MD2_WDT | \
				 WAKE_SRC_CLDMA | WAKE_SRC_SEJ_WDT_GPT | \
				 WAKE_SRC_ALL_MD32)

struct mt6755_pwr_ctrl {
	u32 pcm_flags;
	u32 timer_val;
	u32 wake_src;
	u8 syspwreq_mask;
	u8 wfi_op;
	u8 r0_ctrl_en;
	u8 r7_ctrl_en;
	u8 infra_dcm_lock;

	u8 conn_apsrc_sel, conn_mask_b;
	u8 md_apsrc0_sel, md_apsrc1_sel;
	u8 lte_mask_b, scp_req_mask_b, md2_req_mask_b, md1_req_mask_b;
	u8 md_ddr_dbc_en, mcusys_idle_mask, mp1top_idle_mask, mp0top_idle_mask;

	u8 cpu_md_dvfs_sop_force_on, spm_flag_run_common_scenario;
	u8 spm_flag_dis_vproc_vsram_dvs, spm_flag_keep_csyspwrupack_high;
	u8 spm_ddren_req, spm_dvfs_force_down, spm_dvfs_req, spm_vrf18_req;
	u8 spm_infra_req, spm_lte_req, spm_f26m_req, spm_apsrc_req;

	u8 conn_srcclkena_dvfs_req_mask_b;
	u8 md_srcclkena_0_dvfs_req_mask_b, md_srcclkena_1_dvfs_req_mask_b;
	u8 emi_bw_dvfs_req_mask;
	u8 md_vrf18_req_0_mask_b, md_vrf18_req_1_mask_b;
	u8 md_ddr_en_0_mask_b, md_ddr_en_1_mask_b;
	u8 md32_apsrcreq_infra_mask_b, conn_apsrcreq_infra_mask_b;
	u8 md_apsrcreq_0_infra_mask_b, md_apsrcreq_1_infra_mask_b;
	u8 srcclkeni_infra_mask_b, md32_srcclkena_infra_mask_b;
	u8 conn_srcclkena_infra_mask_b;
	u8 md_srcclkena_0_infra_mask_b, md_srcclkena_1_infra_mask_b;
	u8 vsync_mask_b;
	u8 ccifmd_md1_event_mask_b, ccifmd_md2_event_mask_b;
	u8 ccif0_to_ap_mask_b, ccif0_to_md_mask_b;
	u8 ccif1_to_ap_mask_b, ccif1_to_md_mask_b;

	u8 cpu_md_emi_dvfs_req_prot_dis, emi_boost_dvfs_req_mask_b;
	u8 sdio_on_dvfs_req_mask_b;
	u8 c2k_ps_rccif_wake_mask_b, c2k_l1_rccif_wake_mask_b;
	u8 ps_c2k_rccif_wake_mask_b, l1_c2k_rccif_wake_mask_b;
	u8 mfg_req_mask_b, disp1_req_mask_b, disp_req_mask_b;
	u8 conn_ddr_en_mask_b, vsync_dvfs_halt_mask_b;
	u8 md1_ddr_en_dvfs_halt_mask_b, md2_ddr_en_dvfs_halt_mask_b;
	u8 cpu_md_dvfs_erq_merge_mask_b, gce_req_mask_b, vdec_req_mask_b;
	u8 dvfs_halt_mask_b;

	u8 srclkenai_mask;
	u8 mp0_cpu0_wfi_en, mp0_cpu1_wfi_en, mp0_cpu2_wfi_en, mp0_cpu3_wfi_en;
	u8 mp1_cpu0_wfi_en, mp1_cpu1_wfi_en, mp1_cpu2_wfi_en, mp1_cpu3_wfi_en;
};

static u32 mt6755_spm_read(struct mt6755_spm *spm, u32 off)
{
	u32 v = 0;

	regmap_read(spm->spm, off, &v);
	return v;
}

static void mt6755_spm_write(struct mt6755_spm *spm, u32 off, u32 v)
{
	regmap_write(spm->spm, off, v);
}

/* Vendor is_md_c2k_conn_power_off(): true only when MD1, C2K and CONN are
 * all in their powered-off state (PWR_CON low bits == 0x12). */
static bool mt6755_spm_md_c2k_conn_off(struct mt6755_spm *spm)
{
	u32 md1 = mt6755_spm_read(spm, SPM_MD1_PWR_CON);
	u32 c2k = mt6755_spm_read(spm, SPM_C2K_PWR_CON);
	u32 conn = mt6755_spm_read(spm, SPM_CONN_PWR_CON);

	return (md1 & 0x1f) == 0x12 &&
	       (c2k & 0x1f) == 0x12 &&
	       (conn & 0x1f) == 0x12;
}

static void
mt6755_spm_set_power_control(struct mt6755_spm *spm,
			     const struct mt6755_pwr_ctrl *c)
{
	mt6755_spm_write(spm, SPM_AP_STANDBY_CON,
		(!!c->conn_apsrc_sel << 27) | (!!c->conn_mask_b << 26) |
		(!!c->md_apsrc0_sel << 25) | (!!c->md_apsrc1_sel << 24) |
		(mt6755_spm_read(spm, SPM_AP_STANDBY_CON) & SRCCLKENI_MASK_B) |
		(!!c->lte_mask_b << 22) | (!!c->scp_req_mask_b << 21) |
		(!!c->md2_req_mask_b << 20) | (!!c->md1_req_mask_b << 19) |
		(!!c->md_ddr_dbc_en << 18) | (!!c->mcusys_idle_mask << 4) |
		(!!c->mp1top_idle_mask << 2) | (!!c->mp0top_idle_mask << 1) |
		(!!c->wfi_op << 0));

	mt6755_spm_write(spm, SPM_SRC_REQ,
		(!!c->cpu_md_dvfs_sop_force_on << 16) |
		(!!c->spm_flag_run_common_scenario << 10) |
		(!!c->spm_flag_dis_vproc_vsram_dvs << 9) |
		(!!c->spm_flag_keep_csyspwrupack_high << 8) |
		(!!c->spm_ddren_req << 7) | (!!c->spm_dvfs_force_down << 6) |
		(!!c->spm_dvfs_req << 5) | (!!c->spm_vrf18_req << 4) |
		(!!c->spm_infra_req << 3) | (!!c->spm_lte_req << 2) |
		(!!c->spm_f26m_req << 1) | (!!c->spm_apsrc_req << 0));

	mt6755_spm_write(spm, SPM_SRC_MASK,
		(!!c->conn_srcclkena_dvfs_req_mask_b << 31) |
		(!!c->md_srcclkena_1_dvfs_req_mask_b << 30) |
		(!!c->md_srcclkena_0_dvfs_req_mask_b << 29) |
		(!!c->emi_bw_dvfs_req_mask << 28) |
		(!!c->md_vrf18_req_1_mask_b << 24) |
		(!!c->md_vrf18_req_0_mask_b << 23) |
		(!!c->md_ddr_en_1_mask_b << 22) |
		(!!c->md_ddr_en_0_mask_b << 21) |
		(!!c->md32_apsrcreq_infra_mask_b << 20) |
		(!!c->conn_apsrcreq_infra_mask_b << 19) |
		(!!c->md_apsrcreq_1_infra_mask_b << 18) |
		(!!c->md_apsrcreq_0_infra_mask_b << 17) |
		(!!c->srcclkeni_infra_mask_b << 16) |
		(!!c->md32_srcclkena_infra_mask_b << 15) |
		(!!c->conn_srcclkena_infra_mask_b << 14) |
		(!!c->md_srcclkena_1_infra_mask_b << 13) |
		(!!c->md_srcclkena_0_infra_mask_b << 12) |
		((c->vsync_mask_b & 0x1f) << 7) |
		(!!c->ccifmd_md2_event_mask_b << 6) |
		(!!c->ccifmd_md1_event_mask_b << 5) |
		(!!c->ccif1_to_ap_mask_b << 4) | (!!c->ccif1_to_md_mask_b << 3) |
		(!!c->ccif0_to_ap_mask_b << 2) | (!!c->ccif0_to_md_mask_b << 1));

	mt6755_spm_write(spm, SPM_SRC2_MASK,
		(!!c->cpu_md_emi_dvfs_req_prot_dis << 26) |
		(!!c->emi_boost_dvfs_req_mask_b << 25) |
		(!!c->sdio_on_dvfs_req_mask_b << 24) |
		(!!c->l1_c2k_rccif_wake_mask_b << 23) |
		(!!c->ps_c2k_rccif_wake_mask_b << 22) |
		(!!c->c2k_l1_rccif_wake_mask_b << 21) |
		(!!c->c2k_ps_rccif_wake_mask_b << 20) |
		(!!c->mfg_req_mask_b << 19) | (!!c->disp1_req_mask_b << 18) |
		(!!c->disp_req_mask_b << 17) | (!!c->conn_ddr_en_mask_b << 16) |
		((c->vsync_dvfs_halt_mask_b & 0x1f) << 11) |
		(!!c->md2_ddr_en_dvfs_halt_mask_b << 10) |
		(!!c->md1_ddr_en_dvfs_halt_mask_b << 9) |
		(!!c->cpu_md_dvfs_erq_merge_mask_b << 8) |
		(!!c->gce_req_mask_b << 7) | (!!c->vdec_req_mask_b << 6) |
		((c->dvfs_halt_mask_b & 0x1f) << 0));

	mt6755_spm_write(spm, SPM_CLK_CON,
		(mt6755_spm_read(spm, SPM_CLK_CON) & ~CC_SRCLKENA_MASK_0) |
		(c->srclkenai_mask ? CC_SRCLKENA_MASK_0 : 0));

	mt6755_spm_write(spm, MP1_CPU0_WFI_EN, !!c->mp1_cpu0_wfi_en);
	mt6755_spm_write(spm, MP1_CPU0_WFI_EN + 4, !!c->mp1_cpu1_wfi_en);
	mt6755_spm_write(spm, MP1_CPU0_WFI_EN + 8, !!c->mp1_cpu2_wfi_en);
	mt6755_spm_write(spm, MP1_CPU0_WFI_EN + 12, !!c->mp1_cpu3_wfi_en);
	mt6755_spm_write(spm, MP0_CPU0_WFI_EN, !!c->mp0_cpu0_wfi_en);
	mt6755_spm_write(spm, MP0_CPU0_WFI_EN + 4, !!c->mp0_cpu1_wfi_en);
	mt6755_spm_write(spm, MP0_CPU0_WFI_EN + 8, !!c->mp0_cpu2_wfi_en);
	mt6755_spm_write(spm, MP0_CPU0_WFI_EN + 12, !!c->mp0_cpu3_wfi_en);
}

static void
mt6755_spm_set_wakeup_event(struct mt6755_spm *spm,
			    const struct mt6755_pwr_ctrl *c)
{
	u32 mask = c->wake_src;

	mt6755_spm_write(spm, PCM_TIMER_VAL, c->timer_val);
	mt6755_spm_write(spm, PCM_CON1,
			 mt6755_spm_read(spm, PCM_CON1) |
			 SPM_REGWR_CFG_KEY | PCM_TIMER_EN);

	if (c->syspwreq_mask)
		mask &= ~BIT(24);
	mt6755_spm_write(spm, SPM_WAKEUP_EVENT_MASK, ~mask);
	mt6755_spm_write(spm, SPM_IRQ_MASK,
			 (mt6755_spm_read(spm, SPM_IRQ_MASK) &
			  SPM_TWAM_IRQ_MASK) | ISRM_RET_IRQ_AUX);
}

/*
 * Vendor suspend_ctrl (m681 mt_spm_sleep.c).  Only the fields that the
 * two setters above consume are listed; the rest are zero as in the
 * vendor initializer.
 */
static const struct mt6755_pwr_ctrl mt6755_suspend_ctrl = {
	.wake_src = WAKE_SRC_FOR_SUSPEND,
	.r0_ctrl_en = 1,
	.r7_ctrl_en = 1,
	.infra_dcm_lock = 1,
	.wfi_op = WFI_OP_AND,

	.mp0top_idle_mask = 0,
	.mp1top_idle_mask = 0,
	.mcusys_idle_mask = 0,
	.md_ddr_dbc_en = 0,
	.md1_req_mask_b = 1,
	.md2_req_mask_b = 0,
	.scp_req_mask_b = 0,
	.lte_mask_b = 0,
	.md_apsrc1_sel = 0,
	.md_apsrc0_sel = 0,
	.conn_mask_b = 1,
	.conn_apsrc_sel = 0,

	.ccif0_to_ap_mask_b = 1,
	.ccif0_to_md_mask_b = 1,
	.ccif1_to_ap_mask_b = 1,
	.ccif1_to_md_mask_b = 1,
	.ccifmd_md1_event_mask_b = 1,
	.ccifmd_md2_event_mask_b = 1,
	.vsync_mask_b = 0,
	.md_srcclkena_0_infra_mask_b = 0,
	.md_srcclkena_1_infra_mask_b = 0,
	.conn_srcclkena_infra_mask_b = 0,
	.md32_srcclkena_infra_mask_b = 0,
	.srcclkeni_infra_mask_b = 1,
	.md_apsrcreq_0_infra_mask_b = 1,
	.md_apsrcreq_1_infra_mask_b = 0,
	.conn_apsrcreq_infra_mask_b = 1,
	.md32_apsrcreq_infra_mask_b = 0,
	.md_ddr_en_0_mask_b = 1,
	.md_ddr_en_1_mask_b = 0,
	.md_vrf18_req_0_mask_b = 1,
	.md_vrf18_req_1_mask_b = 0,
	.emi_bw_dvfs_req_mask = 1,
	.md_srcclkena_0_dvfs_req_mask_b = 0,
	.md_srcclkena_1_dvfs_req_mask_b = 0,
	.conn_srcclkena_dvfs_req_mask_b = 0,

	.dvfs_halt_mask_b = 0x1f,
	.vdec_req_mask_b = 0,
	.gce_req_mask_b = 0,
	.cpu_md_dvfs_erq_merge_mask_b = 0,
	.md1_ddr_en_dvfs_halt_mask_b = 0,
	.md2_ddr_en_dvfs_halt_mask_b = 0,
	.vsync_dvfs_halt_mask_b = 0,
	.conn_ddr_en_mask_b = 1,
	.disp_req_mask_b = 0,
	.disp1_req_mask_b = 0,
	.mfg_req_mask_b = 0,
	.c2k_ps_rccif_wake_mask_b = 1,
	.c2k_l1_rccif_wake_mask_b = 1,
	.ps_c2k_rccif_wake_mask_b = 1,
	.l1_c2k_rccif_wake_mask_b = 1,
	.sdio_on_dvfs_req_mask_b = 0,
	.emi_boost_dvfs_req_mask_b = 0,
	.cpu_md_emi_dvfs_req_prot_dis = 0,

	.spm_apsrc_req = 0,
	.spm_f26m_req = 0,
	.spm_lte_req = 0,
	.spm_infra_req = 0,
	.spm_vrf18_req = 0,
	.spm_dvfs_req = 0,
	.spm_dvfs_force_down = 1,
	.spm_ddren_req = 0,
	.cpu_md_dvfs_sop_force_on = 0,

	.srclkenai_mask = 1,

	.mp0_cpu0_wfi_en = 1,
	.mp0_cpu1_wfi_en = 1,
	.mp0_cpu2_wfi_en = 1,
	.mp0_cpu3_wfi_en = 1,
	.mp1_cpu0_wfi_en = 1,
	.mp1_cpu1_wfi_en = 1,
	.mp1_cpu2_wfi_en = 1,
	.mp1_cpu3_wfi_en = 1,
};

static void mt6755_spm_get_wake_status(struct mt6755_spm *spm,
				       struct mt6755_wake_status *w)
{
	w->assert_pc = mt6755_spm_read(spm, PCM_REG_DATA_INI);
	w->r12 = mt6755_spm_read(spm, SPM_SW_RSV_0);
	w->r12_ext = mt6755_spm_read(spm, PCM_REG12_EXT_DATA);
	w->raw_sta = mt6755_spm_read(spm, SPM_WAKEUP_STA);
	w->raw_ext_sta = mt6755_spm_read(spm, SPM_WAKEUP_EXT_STA);
	w->wake_misc = mt6755_spm_read(spm, SPM_BSI_D0_SR);
	w->timer_out = mt6755_spm_read(spm, SPM_BSI_D1_SR);
	w->r13 = mt6755_spm_read(spm, PCM_REG13_DATA);
	w->idle_sta = mt6755_spm_read(spm, SUBSYS_IDLE_STA);
	w->debug_flag = mt6755_spm_read(spm, SPM_SW_DEBUG);
	w->event_reg = mt6755_spm_read(spm, SPM_BSI_D2_SR);
	w->isr = mt6755_spm_read(spm, SPM_IRQ_STA);
}

static void mt6755_spm_clean_after_wakeup(struct mt6755_spm *spm)
{
	u32 con1;

	/* Vendor spm_clean_after_wakeup() disables the PCM watchdog here.
	 * Leaving PCM_WDT_EN set made the SoC reset right after a CPU-PDN
	 * kick returned (PSCI/PCM had completed). */
	con1 = mt6755_spm_read(spm, PCM_CON1);
	mt6755_spm_write(spm, PCM_CON1,
			 SPM_REGWR_CFG_KEY | (con1 & ~PCM_WDT_EN));

	mt6755_spm_write(spm, SPM_CPU_WAKEUP_EVENT, 0);
	mt6755_spm_write(spm, SPM_WAKEUP_EVENT_MASK, ~0);
	mt6755_spm_write(spm, SPM_IRQ_MASK,
			 mt6755_spm_read(spm, SPM_IRQ_MASK) | ISRM_ALL_EXC_TWAM);
	mt6755_spm_write(spm, SPM_IRQ_STA, ISRC_ALL_EXC_TWAM);
	mt6755_spm_write(spm, SPM_SW_INT_CLEAR, PCM_SW_INT_ALL);
}

/* Provided by drivers/watchdog/mtk_wdt.c (CONFIG_MEDIATEK_WATCHDOG). */
extern void mtk_wdt_suspend_notify(void);
extern void mtk_wdt_resume_notify(void);

/*
 * The suspend PCM contains an I2C3 transaction for the MT6311 (VPROC)
 * and leaves the i2c3 clock gate closed.  Mainline models that clock as
 * a dummy fixed-clock, so nothing reopens the real INFRA gate; the next
 * I2C3 transfer then sees an all-zero controller.  Reopen it here until
 * the real clock gate is modelled.
 */
static void mt6755_spm_restore_infra(struct mt6755_spm *spm)
{
	if (!spm->infracfg)
		return;
	regmap_write(spm->infracfg, INFRA_PDN_CLR0, INFRA0_I2C3_CLK);
}

static void mt6755_spm_save_state(struct mt6755_spm *spm,
				  struct mt6755_spm_state *st)
{
	unsigned int i;

	st->ap_standby_con = mt6755_spm_read(spm, SPM_AP_STANDBY_CON);
	st->src_req = mt6755_spm_read(spm, SPM_SRC_REQ);
	st->src_mask = mt6755_spm_read(spm, SPM_SRC_MASK);
	st->src2_mask = mt6755_spm_read(spm, SPM_SRC2_MASK);
	st->clk_con = mt6755_spm_read(spm, SPM_CLK_CON);
	for (i = 0; i < ARRAY_SIZE(st->wfi); i++)
		st->wfi[i] = mt6755_spm_read(spm, MP0_CPU0_WFI_EN + 4 * i);
	st->wakeup_event_mask = mt6755_spm_read(spm, SPM_WAKEUP_EVENT_MASK);
	st->irq_mask = mt6755_spm_read(spm, SPM_IRQ_MASK);
	st->pcm_timer_val = mt6755_spm_read(spm, PCM_TIMER_VAL);
	st->pcm_con1 = mt6755_spm_read(spm, PCM_CON1);
	st->mas_pause = mt6755_spm_read(spm, SPM_MAS_PAUSE_MASK_B);
	st->mas_pause2 = mt6755_spm_read(spm, SPM_MAS_PAUSE2_MASK_B);
	st->pcm_pwr_io = mt6755_spm_read(spm, PCM_PWR_IO_EN);
	st->cpu_wakeup = mt6755_spm_read(spm, SPM_CPU_WAKEUP_EVENT);
}

static void mt6755_spm_restore_state(struct mt6755_spm *spm,
				     const struct mt6755_spm_state *st)
{
	unsigned int i;

	mt6755_spm_write(spm, SPM_AP_STANDBY_CON, st->ap_standby_con);
	mt6755_spm_write(spm, SPM_SRC_REQ, st->src_req);
	mt6755_spm_write(spm, SPM_SRC_MASK, st->src_mask);
	mt6755_spm_write(spm, SPM_SRC2_MASK, st->src2_mask);
	mt6755_spm_write(spm, SPM_CLK_CON, st->clk_con);
	for (i = 0; i < ARRAY_SIZE(st->wfi); i++)
		mt6755_spm_write(spm, MP0_CPU0_WFI_EN + 4 * i, st->wfi[i]);
	mt6755_spm_write(spm, SPM_WAKEUP_EVENT_MASK, st->wakeup_event_mask);
	mt6755_spm_write(spm, SPM_IRQ_MASK, st->irq_mask);
	mt6755_spm_write(spm, PCM_TIMER_VAL, st->pcm_timer_val);
	mt6755_spm_write(spm, PCM_CON1,
			 SPM_REGWR_CFG_KEY |
			 ((st->pcm_con1 & ~PCM_TIMER_EN) & ~PCM_WDT_EN));
	mt6755_spm_write(spm, SPM_MAS_PAUSE_MASK_B, st->mas_pause);
	mt6755_spm_write(spm, SPM_MAS_PAUSE2_MASK_B, st->mas_pause2);
	mt6755_spm_write(spm, PCM_PWR_IO_EN, st->pcm_pwr_io);
	mt6755_spm_write(spm, SPM_CPU_WAKEUP_EVENT, st->cpu_wakeup);
}

static irqreturn_t mt6755_spm_irq(int irq, void *data)
{
	struct mt6755_spm *spm = data;
	u32 isr;

	regmap_read(spm->spm, SPM_IRQ_STA, &isr);
	if (isr) {
		/* Keep the return IRQs enabled, clear the pending bits. */
		mt6755_spm_write(spm, SPM_IRQ_MASK,
				 mt6755_spm_read(spm, SPM_IRQ_MASK) |
				 ISRM_ALL_EXC_TWAM);
		mt6755_spm_write(spm, SPM_IRQ_STA, isr);
	}
	mt6755_spm_write(spm, SPM_SW_INT_CLEAR, PCM_SW_INT_ALL);
	return IRQ_HANDLED;
}

/* ---- vendor CPU-PDN dormant preparation (GIC mask + SYS_CIRQ) ---- */

static inline void mt6755_cirq_write(struct mt6755_spm *spm, u32 off, u32 val)
{
	writel(val, spm->cirq + off);
}

static void mt6755_cirq_set_pol(struct mt6755_spm *spm, u32 cirq, bool neg)
{
	u32 off = neg ? MT6755_CIRQ_POL_CLR : MT6755_CIRQ_POL_SET;

	mt6755_cirq_write(spm, off + (cirq / 32) * 4, BIT(cirq % 32));
}

static void mt6755_cirq_set_sens(struct mt6755_spm *spm, u32 cirq, bool edge)
{
	u32 off = edge ? MT6755_CIRQ_SENS_CLR : MT6755_CIRQ_SENS_SET;

	mt6755_cirq_write(spm, off + (cirq / 32) * 4, BIT(cirq % 32));
}

static void mt6755_cirq_set_mask(struct mt6755_spm *spm, u32 cirq, bool en)
{
	u32 off = en ? MT6755_CIRQ_MASK_CLR : MT6755_CIRQ_MASK_SET;

	mt6755_cirq_write(spm, off + (cirq / 32) * 4, BIT(cirq % 32));
}

static void mt6755_cirq_clone_gic(struct mt6755_spm *spm)
{
	u32 cirq, pol = 0, sens = 0, mask = 0;

	if (!spm->cirq || !spm->intpol || !spm->gic_dist)
		return;

	for (cirq = 0; cirq < MT6755_CIRQ_IRQ_NUM; cirq++) {
		u32 irq = cirq + MT6755_CIRQ_TO_IRQ;

		if (cirq == 0 || (irq % 32) == 0)
			pol = readl(spm->intpol + ((irq - 32) / 32) * 4);
		if (cirq == 0 || (irq % 16) == 0)
			sens = readl(spm->gic_dist + MT6755_GIC_DIST_CONFIG +
				     (irq / 16) * 4);
		if (cirq == 0 || (irq % 32) == 0)
			mask = readl(spm->gic_dist + MT6755_GIC_DIST_ENABLE_SET +
				     (irq / 32) * 4);

		mt6755_cirq_set_pol(spm, cirq, !!(pol & BIT((irq - 32) % 32)));
		mt6755_cirq_set_sens(spm, cirq,
				     !!(sens & (0x2 << ((irq % 16) * 2))));
		mt6755_cirq_set_mask(spm, cirq, !!(mask & BIT(irq % 32)));
	}
	dsb(sy);
}

static void mt6755_cirq_ack_all(struct mt6755_spm *spm)
{
	u32 i;

	for (i = 0; i < MT6755_CIRQ_WORDS; i++)
		mt6755_cirq_write(spm, MT6755_CIRQ_ACK + i * 4, 0xffffffff);
}

static void mt6755_cirq_enable(struct mt6755_spm *spm)
{
	u32 v;

	mt6755_cirq_ack_all(spm);
	v = readl(spm->cirq + MT6755_CIRQ_CON);
	v |= MT6755_CIRQ_CON_EN | MT6755_CIRQ_CON_EDGE_ONLY;
	writel(v & 0x7, spm->cirq + MT6755_CIRQ_CON);
	dsb(sy);
}

static void mt6755_cirq_disable(struct mt6755_spm *spm)
{
	u32 v;

	v = readl(spm->cirq + MT6755_CIRQ_CON);
	v &= ~MT6755_CIRQ_CON_EN;
	writel(v & 0x7, spm->cirq + MT6755_CIRQ_CON);
	dsb(sy);
}

static void mt6755_cirq_flush(struct mt6755_spm *spm)
{
	u32 i, cirq;

	for (i = 0; i < MT6755_CIRQ_WORDS; i++)
		mt6755_cirq_write(spm, MT6755_CIRQ_MASK_CLR + i * 4, 0xffffffff);

	for (cirq = 0; cirq < MT6755_CIRQ_IRQ_NUM; cirq++) {
		u32 irq = cirq + MT6755_CIRQ_TO_IRQ;

		if (readl(spm->cirq + MT6755_CIRQ_STA +
			  (cirq / 32) * 4) & BIT(cirq % 32))
			writel(BIT(irq % 32),
			       spm->gic_dist + MT6755_GIC_DIST_PENDING +
			       (irq / 32) * 4);
	}
	mt6755_cirq_ack_all(spm);
	dsb(sy);
}

static void mt6755_gic_mask_all_except(struct mt6755_spm *spm, u32 hwirq)
{
	u32 i;

	if (!spm->gic_dist || hwirq < 32 ||
	    hwirq >= 32 + MT6755_GIC_ENABLE_WORDS * 32)
		return;

	for (i = 0; i < MT6755_GIC_ENABLE_WORDS; i++)
		spm->gic_saved[i] = readl(spm->gic_dist +
					  MT6755_GIC_DIST_ENABLE_SET + i * 4);
	for (i = 0; i < MT6755_GIC_ENABLE_WORDS; i++)
		writel(0xffffffff, spm->gic_dist +
		       MT6755_GIC_DIST_ENABLE_CLEAR + i * 4);
	writel(BIT(hwirq % 32), spm->gic_dist +
	       MT6755_GIC_DIST_ENABLE_SET + (hwirq / 32) * 4);
	dsb(sy);
}

static void mt6755_gic_restore(struct mt6755_spm *spm)
{
	u32 i;

	if (!spm->gic_dist)
		return;
	for (i = 0; i < MT6755_GIC_ENABLE_WORDS; i++)
		writel(spm->gic_saved[i], spm->gic_dist +
		       MT6755_GIC_DIST_ENABLE_SET + i * 4);
	dsb(sy);
}

static int mt6755_spm_kick_atomic(struct mt6755_spm *spm, bool timer_only,
				  u32 seconds)
{
	struct mt6755_pwr_ctrl c = mt6755_suspend_ctrl;
	struct mt6755_spm_state saved;
	unsigned long flags;
	u32 con0, pc = 0, r12 = 0;
	u64 pctl = 0, vctl = 0;
	u64 cntkctl = 0, ptval = 0, vtval = 0;
	bool done = false;
	unsigned int i;

	if (!spm->pwrap || spm->irq <= 0)
		return -ENODEV;

	if (seconds == 0)
		seconds = 1;
	if (seconds > 3600)
		seconds = 3600;

	c.pcm_flags = suspend_flags;
	/* Vendor __spm_check_md_pdn_power_control(): only disable MD infra
	 * PDN when MD1/C2K/CONN are all powered off.  With an active modem
	 * the flag must stay clear or the modem/CLDMA PDN context is lost
	 * across the kick. */
	if (mt6755_spm_md_c2k_conn_off(spm))
		c.pcm_flags |= SPM_FLAG_DIS_MD_INFRA_PDN;
	else
		c.pcm_flags &= ~SPM_FLAG_DIS_MD_INFRA_PDN;
	c.timer_val = seconds * 32768;
	/*
	 * Keep EINT armed even in timer mode: the RTC alarm is the fallback
	 * if the PCM timer value is wrong.  In chunked mode allow the PCM
	 * timer, user keys/EINT, CCIF and MD1_WDT.  CLDMA is deliberately
	 * excluded: the modem log stream produces CLDMA RX interrupts every
	 * few hundred ms and would cut every chunk short (CLDMA context is
	 * restored on the next uplink send by md1_cldma anyway).  CONN2AP
	 * and CONN_WDT stay out until the Wi-Fi PM path is fixed too.
	 */
	if (timer_only || (s2idle_chunked && s2idle_cpu_pdn))
		c.wake_src = WAKE_SRC_PCM_TIMER | WAKE_SRC_EINT |
			     WAKE_SRC_EINT_SECURE | WAKE_SRC_KP_IRQ |
			     WAKE_SRC_CCIF0 | WAKE_SRC_CCIF1 |
			     WAKE_SRC_MD1_WDT;
	else
		c.wake_src = WAKE_SRC_FOR_SUSPEND;

	mt6755_spm_save_state(spm, &saved);
	mt6755_spm_set_power_control(spm, &c);
	mt6755_spm_set_wakeup_event(spm, &c);
	dev_info(spm->dev,
		 "suspend: pwr_ctrl set, timer=%u flags=0x%x wake=0x%x md1_pwr=%#x c2k_pwr=%#x conn_pwr=%#x\n",
		 c.timer_val, c.pcm_flags, c.wake_src,
		 mt6755_spm_read(spm, SPM_MD1_PWR_CON),
		 mt6755_spm_read(spm, SPM_C2K_PWR_CON),
		 mt6755_spm_read(spm, SPM_CONN_PWR_CON));

	/* Make sure a stale SW interrupt cannot look like a PCM return. */
	mt6755_spm_write(spm, SPM_SW_INT_CLEAR, PCM_SW_INT_ALL);
	mt6755_spm_write(spm, SPM_IRQ_STA, ISRC_ALL_EXC_TWAM | ISRS_SW_INT0);

	/* __spm_kick_pcm_to_run(): let the PCM own r0/r7, then kick. */
	mt6755_spm_write(spm, SPM_MAS_PAUSE_MASK_B, 0xffffffff);
	mt6755_spm_write(spm, SPM_MAS_PAUSE2_MASK_B, 0xffffffff);
	mt6755_spm_write(spm, PCM_REG_DATA_INI, 0);
	mt6755_spm_write(spm, SPM_SW_FLAG, c.pcm_flags);
	mt6755_spm_write(spm, SPM_SW_RSV_0, 0);
	mt6755_spm_write(spm, SPM_CLK_CON,
			 (mt6755_spm_read(spm, SPM_CLK_CON) &
			  ~SPM_LOCK_INFRA_DCM) |
			 (c.infra_dcm_lock ? SPM_LOCK_INFRA_DCM : 0));
	mt6755_spm_write(spm, PCM_PWR_IO_EN,
			 (c.r0_ctrl_en ? PCM_PWRIO_EN_R0 : 0) |
			 (c.r7_ctrl_en ? PCM_PWRIO_EN_R7 : 0));

	/*
	 * The PCM runs while this CPU sits in WFI.  Keep IRQs and preemption
	 * off so no handler touches PMIC/DRAM before the PCM has returned.
	 */
	enable_irq(spm->irq);
	preempt_disable();
	local_irq_save(flags);
	if (mask_timer) {
		/*
		 * Vendor mt_save_generic_timer()/stop_generic_timer():
		 * save CNTKCTL + CNTP/CNTV CTL/TVAL and stop both timers.
		 * Only masking CTL (the old code) left the tick dead after
		 * PSCI CPU-SUSPEND: last_tick stopped advancing, so every
		 * usleep()/pwrap poll and the WDT daemon hung.
		 */
		pctl = read_sysreg(cntp_ctl_el0);
		vctl = read_sysreg(cntv_ctl_el0);
		cntkctl = read_sysreg(cntkctl_el1);
		ptval = read_sysreg(cntp_tval_el0);
		vtval = read_sysreg(cntv_tval_el0);
		write_sysreg(pctl & ~1, cntp_ctl_el0);
		write_sysreg(vctl & ~1, cntv_ctl_el0);
		isb();
	}
	if (vendor_dormant) {
		struct irq_data *d = spm->irq > 0 ?
			irq_get_irq_data(spm->irq) : NULL;
		u32 hwirq = d ? d->hwirq : 0;

		if (spm->gic_dist && hwirq >= 32) {
			mt6755_gic_mask_all_except(spm, hwirq);
			if (vendor_cirq && spm->cirq && spm->intpol) {
				mt6755_cirq_clone_gic(spm);
				mt6755_cirq_enable(spm);
			}
			dev_info(spm->dev,
				 "suspend: vendor dormant armed (hwirq %u cirq=%d)\n",
				 hwirq, vendor_cirq && spm->cirq);
		} else {
			dev_warn(spm->dev,
				 "suspend: vendor dormant unavailable (hwirq %u)\n",
				 hwirq);
		}
	}
	if (pcm_wdt) {
		u32 con1 = mt6755_spm_read(spm, PCM_CON1);

		mt6755_spm_write(spm, PCM_WDT_VAL,
				 c.timer_val + PCM_WDT_TIMEOUT);
		con1 &= ~(PCM_WDT_WAKE_MODE | PCM_WDT_EN);
		mt6755_spm_write(spm, PCM_CON1, SPM_REGWR_CFG_KEY | con1);
		mt6755_spm_write(spm, PCM_CON1,
				 SPM_REGWR_CFG_KEY | con1 | PCM_WDT_EN);
		dev_info(spm->dev,
			 "suspend: PCM WDT armed val=0x%x\n",
			 c.timer_val + PCM_WDT_TIMEOUT);
	}
	con0 = mt6755_spm_read(spm, PCM_CON0) & ~(IM_KICK | PCM_KICK);
	dev_info(spm->dev, "suspend: kicking PCM (con0=0x%08x)\n", con0);
	mt6755_spm_write(spm, PCM_CON0,
			 con0 | SPM_REGWR_CFG_KEY | PCM_CK_EN | PCM_KICK);
	mt6755_spm_write(spm, PCM_CON0,
			 con0 | SPM_REGWR_CFG_KEY | PCM_CK_EN);
	dsb(sy);
	isb();
	if (use_psci) {
		int pret;

		/*
		 * The vendor mt_cpu_dormant() calls cpu_pm_suspend() around
		 * the PSCI call.  The CPU PM notifiers save the GIC CPU
		 * interface / arch timer state; the cpuidle path does this
		 * too, a bare psci_cpu_suspend_enter() does not.
		 */
		dev_info(spm->dev, "suspend: entering PSCI state 0x%x\n",
			 psci_state);
		pret = cpu_pm_enter();
		if (pret) {
			dev_err(spm->dev, "cpu_pm_enter failed: %d\n", pret);
		} else {
			pret = psci_cpu_suspend_enter(psci_state);
			cpu_pm_exit();
		}
		dev_info(spm->dev, "suspend: PSCI returned %d\n", pret);
	} else {
		dev_info(spm->dev, "suspend: entering WFI\n");
		wfi();
		isb();
		dev_info(spm->dev, "suspend: WFI returned\n");
	}

	/*
	 * A pending IRQ can end the WFI before the PCM has finished.  Wait
	 * for the PCM return marker (assert PC, wake source or SW_INT0)
	 * instead of resetting a live PCM.  The PCM timer bounds the wait.
	 */
	for (i = 0; i < min_t(unsigned int, seconds + 5, 120U) * 1000; i++) {
		pc = mt6755_spm_read(spm, PCM_REG_DATA_INI);
		r12 = mt6755_spm_read(spm, SPM_SW_RSV_0);
		if (pc || r12 ||
		    (mt6755_spm_read(spm, SPM_IRQ_STA) & ISRS_SW_INT0))
			break;
		udelay(1000);
	}
	done = pc || r12 || (mt6755_spm_read(spm, SPM_IRQ_STA) & ISRS_SW_INT0);

	mt6755_spm_get_wake_status(spm, &spm->wake);
	mt6755_spm_clean_after_wakeup(spm);
	if (mask_timer) {
		/* Vendor mt_restore_generic_timer(): re-arm both timers. */
		write_sysreg(cntkctl, cntkctl_el1);
		write_sysreg(pctl, cntp_ctl_el0);
		write_sysreg(ptval, cntp_tval_el0);
		write_sysreg(vctl, cntv_ctl_el0);
		write_sysreg(vtval, cntv_tval_el0);
		isb();
	}
	if (vendor_dormant) {
		if (vendor_cirq && spm->cirq) {
			mt6755_cirq_flush(spm);
			mt6755_cirq_disable(spm);
		}
		mt6755_gic_restore(spm);
	}
	local_irq_restore(flags);
	preempt_enable();
	disable_irq_nosync(spm->irq);

	mt6755_spm_restore_state(spm, &saved);
	mt6755_spm_restore_infra(spm);
	mt6755_spm_wrap_suspend_post(spm);

	if (!done) {
		dev_err(spm->dev, "PCM did not return within %us\n",
			min_t(unsigned int, seconds + 5, 120U));
		return -ETIMEDOUT;
	}

	dev_info(spm->dev,
		 "PCM kick #%u done: r12=0x%08x sta=0x%08x ext=0x%08x timer=0x%08x isr=0x%08x\n",
		 ++spm->wake_seq, spm->wake.r12, spm->wake.raw_sta,
		 spm->wake.raw_ext_sta, spm->wake.timer_out, spm->wake.isr);
	return 0;
}

/*
 * Vendor __spm_backup_pmic_ck_pdn() / __spm_restore_pmic_ck_pdn() and
 * __spm_pmic_pg_force_off(): the PCM changes the AUXADC/EFUSE clock
 * power-down bits and PMIC power-gate force bits.  The vendor restores
 * them in spm_suspend_post_process(); without this the battery/AUXADC
 * poll can hang after a CPU-PDN kick and the PMIC can reset the SoC.
 */
static void mt6755_spm_pmic_pre(struct mt6755_spm *spm)
{
	u16 v;
	bool all_off;

	if (!spm->pwrap)
		return;

	all_off = mt6755_spm_md_c2k_conn_off(spm);
	spm->pmic_auxadc_ck_saved = false;
	spm->pmic_efuse_ck_saved = false;

	/* Vendor __spm_pmic_pg_force_on() is unconditional. */
	mt6755_pmic_rmw(MT6351_STRUP_CON4, 1, 15, 1);
	mt6755_pmic_rmw(MT6351_STRUP_CON6, 1, 9, 1);

	/* __spm_backup_pmic_ck_pdn(): only when all MD/C2K/CONN are off.
	 * With an active modem leave AUXADC/EFUSE clocks untouched. */
	if (!all_off) {
		dev_dbg(spm->dev,
			"suspend: MD/C2K/CONN active, keep PMIC CK settings\n");
		return;
	}
	if (!mt6755_pmic_read(MT6351_TOP_CKHWEN_CON0, &v)) {
		spm->pmic_auxadc_ck_pdn_hwen = (v >> 3) & 1;
		spm->pmic_auxadc_ck_saved = true;
		mt6755_pmic_rmw(MT6351_TOP_CKHWEN_CON0, 1, 3, 0);
	}
	if (!mt6755_pmic_read(MT6351_TOP_CKPDN_CON3, &v)) {
		spm->pmic_efuse_ck_pdn = (v >> 2) & 1;
		spm->pmic_efuse_ck_saved = true;
		mt6755_pmic_rmw(MT6351_TOP_CKPDN_CON3, 1, 2, 1);
	}
}

static void mt6755_spm_pmic_post(struct mt6755_spm *spm)
{
	if (!spm->pwrap)
		return;

	if (spm->pmic_auxadc_ck_saved) {
		mt6755_pmic_rmw(MT6351_TOP_CKHWEN_CON0, 1, 3,
				spm->pmic_auxadc_ck_pdn_hwen);
		spm->pmic_auxadc_ck_saved = false;
	}
	if (spm->pmic_efuse_ck_saved) {
		mt6755_pmic_rmw(MT6351_TOP_CKPDN_CON3, 1, 2,
				spm->pmic_efuse_ck_pdn);
		spm->pmic_efuse_ck_saved = false;
	}
	/* Vendor __spm_pmic_pg_force_off() is unconditional. */
	mt6755_pmic_rmw(MT6351_STRUP_CON4, 1, 15, 0);
	mt6755_pmic_rmw(MT6351_STRUP_CON6, 1, 9, 0);
}

static noinline int mt6755_spm_kick(struct mt6755_spm *spm, bool timer_only,
				    u32 seconds)
{
	int ret;

	if (!allow_suspend)
		return -EPERM;
	if (!spm->pwrap)
		return -ENODEV;
	if (spm->irq <= 0)
		return -ENODEV;
	if (!allow_smp && num_online_cpus() > 1)
		return dev_err_probe(spm->dev, -EBUSY,
				     "refusing to kick with secondary CPUs online (offline them or set allow_smp=1)");

	ret = mt6755_spm_pcm_load(spm, "pcm_suspend.bin");
	if (ret)
		return ret;
	mt6755_spm_pmic_pre(spm);
	ret = mt6755_spm_wrap_suspend_pre(spm);
	if (ret) {
		mt6755_spm_pmic_post(spm);
		return ret;
	}
	dev_info(spm->dev, "suspend: PMIC wrap phase set\n");

	if (pause_wdt)
		mtk_wdt_suspend_notify();
	ret = mt6755_spm_kick_atomic(spm, timer_only, seconds);
	mt6755_spm_pmic_post(spm);
	if (pause_wdt)
		mtk_wdt_resume_notify();
	return ret;
}

/* ---- step 1: run the kick from the s2idle syscore phase ---- */

static bool s2idle_prepared;

static bool mt6755_spm_s2idle_enabled(void)
{
	return s2idle_kick || s2idle_cpu_pdn;
}

static int mt6755_spm_offline_secondaries(void)
{
	unsigned int cpu;
	int ret;

	for_each_possible_cpu(cpu) {
		if (cpu == 0 || !cpu_online(cpu))
			continue;
		ret = remove_cpu(cpu);
		if (ret) {
			pr_err("mt6755-spm: cannot offline cpu%u: %d\n",
			       cpu, ret);
			return ret;
		}
	}
	return 0;
}

static int mt6755_spm_online_secondaries(void)
{
	unsigned int cpu;
	int ret, err = 0;

	for_each_possible_cpu(cpu) {
		if (cpu == 0 || !cpu_present(cpu) || cpu_online(cpu))
			continue;
		ret = add_cpu(cpu);
		if (ret) {
			/* Deferred online may briefly race with cpufreq big
			 * hotplug; the work retries on the next tick. */
			pr_warn_ratelimited("mt6755-spm: cannot online cpu%u: %d\n",
					    cpu, ret);
			if (!err)
				err = ret;
		}
	}
	return err;
}

static void mt6755_spm_s2idle_restore_params(struct mt6755_spm *spm)
{
	if (!spm->s2idle_saved.valid)
		return;

	suspend_flags = spm->s2idle_saved.suspend_flags;
	psci_state = spm->s2idle_saved.psci_state;
	use_psci = spm->s2idle_saved.use_psci;
	vendor_dormant = spm->s2idle_saved.vendor_dormant;
	vendor_cirq = spm->s2idle_saved.vendor_cirq;
	spm->s2idle_saved.valid = false;
}

static int mt6755_spm_prepare(struct device *dev)
{
	struct mt6755_spm *spm = dev_get_drvdata(dev);
	int ret;

	if (!mt6755_spm_s2idle_enabled())
		return 0;
	if (!allow_suspend && !s2idle_cpu_pdn)
		return -EPERM;
	if (!spm->pwrap || spm->irq <= 0)
		return -ENODEV;

	if (s2idle_cpu_pdn) {
		spm->s2idle_saved.suspend_flags = suspend_flags;
		spm->s2idle_saved.psci_state = psci_state;
		spm->s2idle_saved.use_psci = use_psci;
		spm->s2idle_saved.vendor_dormant = vendor_dormant;
		spm->s2idle_saved.vendor_cirq = vendor_cirq;
		spm->s2idle_saved.valid = true;

		/* The validated CPU+INFRA PDN configuration.  The MD infra
		 * flag is derived in mt6755_spm_kick_atomic() from the live
		 * MD1/C2K/CONN power state, like the vendor code. */
		suspend_flags = SPM_FLAG_DIS_DDRPHY_PDN |
				SPM_FLAG_DIS_VCORE_DVS |
				SPM_FLAG_DIS_VCORE_DFS |
				SPM_FLAG_DIS_DPD |
				SPM_FLAG_DIS_VPROC_VSRAM_DVS;
		use_psci = true;
		psci_state = 0x1010000;
		vendor_dormant = true;
		vendor_cirq = true;

		if (!pause_wdt && s2idle_timer > 20)
			dev_warn(spm->dev,
				 "s2idle_timer=%us exceeds the 20 s WDT-safe window (30 s timeout minus 10 s margin), use pause_wdt=1 for long kicks\n",
				 s2idle_timer);

		if (num_online_cpus() != 1) {
			dev_err(spm->dev,
				"CPU+INFRA PDN needs one online CPU, have %u\n",
				num_online_cpus());
			ret = -EBUSY;
			goto out_restore;
		}
	}

	ret = mt6755_spm_pcm_load(spm, "pcm_suspend.bin");
	if (ret)
		goto out_restore;

	mt6755_spm_pmic_pre(spm);
	ret = mt6755_spm_wrap_suspend_pre(spm);
	if (ret) {
		mt6755_spm_pmic_post(spm);
		goto out_restore;
	}

	s2idle_prepared = true;
	dev_info(spm->dev, "s2idle prepare: PCM loaded, wrap SUSPEND%s\n",
		 s2idle_cpu_pdn ? ", CPU+INFRA PDN" : "");
	return 0;

out_restore:
	mt6755_spm_s2idle_restore_params(spm);
	return ret;
}

static void mt6755_spm_complete(struct device *dev)
{
	struct mt6755_spm *spm = dev_get_drvdata(dev);

	if (!mt6755_spm_s2idle_enabled())
		return;
	s2idle_prepared = false;
	if (spm->pwrap)
		mt6755_spm_wrap_suspend_post(spm);
	mt6755_spm_pmic_post(spm);
	mt6755_spm_s2idle_restore_params(spm);
}

static void mt6755_spm_s2idle_online_work(struct work_struct *work)
{
	struct mt6755_spm *spm = container_of(to_delayed_work(work),
					      struct mt6755_spm,
					      s2idle_online_work);
	int ret;

	if (!spm->s2idle_cpus_offlined)
		return;

	ret = mt6755_spm_online_secondaries();
	if (ret) {
		/*
		 * The POST notifier may run before the CPU-hotplug one has
		 * re-enabled hotplug.  Retry shortly; this also covers the
		 * notifier rollback path.
		 */
		schedule_delayed_work(&spm->s2idle_online_work,
				      msecs_to_jiffies(500));
		return;
	}
	spm->s2idle_cpus_offlined = false;
}

/*
 * The PM core disables CPU hotplug from its own PM_SUSPEND_PREPARE notifier,
 * so the offline has to happen before that one.  A priority-1 notifier runs
 * first on suspend.  The online is deferred because the POST notification
 * runs before the CPU-hotplug notifier re-enables hotplug.
 */
static int mt6755_spm_pm_notifier(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct mt6755_spm *spm = mt6755_spm_global;
	int ret;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		if (!s2idle_cpu_pdn || !spm)
			return NOTIFY_DONE;
		/*
		 * The deferred online work from the previous chunk may still
		 * be pending or running.  Cancel it and offline whatever it
		 * managed to bring up; otherwise .prepare can see more than
		 * one online CPU and refuse the next chunk.
		 */
		cancel_delayed_work_sync(&spm->s2idle_online_work);
		ret = mt6755_spm_offline_secondaries();
		if (ret)
			return notifier_from_errno(ret);
		spm->s2idle_cpus_offlined = true;
		return NOTIFY_OK;
	case PM_POST_SUSPEND:
		if (spm && spm->s2idle_cpus_offlined)
			schedule_delayed_work(&spm->s2idle_online_work,
					      msecs_to_jiffies(1000));
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block mt6755_spm_pm_nb = {
	.notifier_call = mt6755_spm_pm_notifier,
	.priority = 1,
};

static int mt6755_spm_syscore_suspend(void)
{
	if (!mt6755_spm_s2idle_enabled() || !s2idle_prepared ||
	    !mt6755_spm_global)
		return 0;

	/*
	 * mtk_wdt's device-suspend callback stopped the watchdog.  With
	 * pause_wdt=0 restart it for the WFI: if the PCM never returns, the
	 * hardware watchdog resets the phone even when nobody can press a
	 * button.  pause_wdt=1 is only for agreed long measurements.
	 */
	if (!pause_wdt)
		mtk_wdt_resume_notify();
	mt6755_spm_kick_atomic(mt6755_spm_global, false, s2idle_timer);
	return 0;
}

static void mt6755_spm_syscore_resume(void)
{
	s2idle_prepared = false;
}

static struct syscore_ops mt6755_spm_syscore_ops = {
	.suspend = mt6755_spm_syscore_suspend,
	.resume = mt6755_spm_syscore_resume,
};
/*
 * s2idle does not call syscore_suspend(); the platform_s2idle_ops hooks
 * are the place to run the kick after all devices reached noirq suspend
 * and before the idle loop.
 */
static int mt6755_spm_s2idle_prepare_late(void)
{
	if (!mt6755_spm_s2idle_enabled() || !s2idle_prepared ||
	    !mt6755_spm_global)
		return 0;

	/*
	 * mtk_wdt's device-suspend callback stopped it.  pause_wdt=0 keeps
	 * the requested WDT-on policy for the risky WFI; pause_wdt=1 leaves
	 * it stopped for long measurements.
	 */
	if (!pause_wdt)
		mtk_wdt_resume_notify();
	mt6755_spm_kick_atomic(mt6755_spm_global, false, s2idle_timer);
	return 0;
}

static void mt6755_spm_s2idle_restore(void)
{
	s2idle_prepared = false;
	if (mt6755_spm_global && mt6755_spm_global->pwrap)
		mt6755_spm_wrap_suspend_post(mt6755_spm_global);
}

static void mt6755_spm_s2idle_end(void)
{
	s2idle_prepared = false;
}

static bool mt6755_spm_s2idle_wake(void)
{
	/*
	 * The one-shot kick has already returned (prepare_late blocks until
	 * the PCM timer or an EINT).  In chunked mode leave the s2idle loop
	 * now so userspace can decide whether to re-enter; otherwise let
	 * the loop wait for the real wake event (RTC, power key, ...).
	 */
	return s2idle_chunked && s2idle_cpu_pdn;
}

static const struct platform_s2idle_ops mt6755_spm_s2idle_ops = {
	.wake = mt6755_spm_s2idle_wake,
	.prepare_late = mt6755_spm_s2idle_prepare_late,
	.restore = mt6755_spm_s2idle_restore,
	.end = mt6755_spm_s2idle_end,
};


static int wake_show(struct seq_file *s, void *unused)
{
	struct mt6755_spm *spm = s->private;
	struct mt6755_wake_status *w = &spm->wake;

	if (!spm->wake_seq) {
		seq_puts(s, "no kick yet\n");
		return 0;
	}

	seq_printf(s, "kick #%u\n", spm->wake_seq);
	seq_printf(s, "assert_pc=0x%08x r12=0x%08x r12_ext=0x%08x\n",
		   w->assert_pc, w->r12, w->r12_ext);
	seq_printf(s, "raw_sta=0x%08x raw_ext_sta=0x%08x\n",
		   w->raw_sta, w->raw_ext_sta);
	seq_printf(s, "wake_misc=0x%08x timer_out=0x%08x r13=0x%08x\n",
		   w->wake_misc, w->timer_out, w->r13);
	seq_printf(s, "idle_sta=0x%08x debug=0x%08x event=0x%08x isr=0x%08x\n",
		   w->idle_sta, w->debug_flag, w->event_reg, w->isr);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(wake);

static ssize_t suspend_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct mt6755_spm *spm = file->private_data;
	char buf[32];
	char mode[16];
	unsigned int sec = suspend_timer;
	bool timer_only;
	int ret;

	if (!allow_suspend)
		return -EPERM;
	if (!count || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	strim(buf);

	if (sscanf(buf, "%15s %u", mode, &sec) < 1)
		return -EINVAL;
	if (!strcmp(mode, "arm")) {
		/* Load the PCM and program the PMIC table, but do not kick. */
		ret = mt6755_spm_pcm_load(spm, "pcm_suspend.bin");
		if (ret)
			return ret;
		ret = mt6755_spm_wrap_suspend_pre(spm);
		if (ret)
			return ret;
		mt6755_spm_wrap_suspend_post(spm);
		dev_info(spm->dev, "PCM suspend arm: load + PMIC wrap round trip ok\n");
		return count;
	}

	if (!strcmp(mode, "timer"))
		timer_only = true;
	else if (!strcmp(mode, "eint"))
		timer_only = false;
	else
		return -EINVAL;

	ret = mt6755_spm_kick(spm, timer_only, sec);
	return ret ? ret : count;
}

static const struct file_operations suspend_fops = {
	.open = simple_open,
	.write = suspend_write,
	.llseek = no_llseek,
};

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
	mutex_init(&spm->wrap_lock);
	mt6755_spm_wrap_table_init(spm);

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

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6755-pwrap");
	if (np) {
		spm->pwrap = of_iomap(np, 0);
		of_node_put(np);
	}
	if (!spm->pwrap)
		dev_warn(&pdev->dev, "pwrap node missing, PMIC wrap off\n");

	/* Vendor dormant: GIC distributor, INT_POL_CTL0 and SYS_CIRQ. */
	spm->gic_dist = devm_ioremap(&pdev->dev, MT6755_GIC_DIST_PHYS, 0x1000);
	spm->intpol = devm_ioremap(&pdev->dev, MT6755_INT_POL_PHYS, 0x20);
	spm->cirq = devm_ioremap(&pdev->dev, MT6755_CIRQ_PHYS, 0x1000);
	if (!spm->gic_dist || !spm->intpol || !spm->cirq)
		dev_warn(&pdev->dev,
			 "vendor dormant mappings incomplete (gic=%d pol=%d cirq=%d)\n",
			 !!spm->gic_dist, !!spm->intpol, !!spm->cirq);

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6755-infracfg");
	if (np) {
		spm->infracfg = syscon_node_to_regmap(np);
		of_node_put(np);
	}
	if (IS_ERR(spm->infracfg)) {
		dev_warn(&pdev->dev, "infracfg missing, i2c3 gate restore off\n");
		spm->infracfg = NULL;
	}

	/*
	 * The SPM instruction memory can only reach the lower DRAM window
	 * (the vendor DTS uses alloc-ranges 0x40000000..0xa0000000), so keep
	 * the PCM code in the reserved /reserved-memory/spm node instead of
	 * whatever dma_alloc_coherent() happens to return.
	 */
	np = of_find_node_by_path("/reserved-memory/spm");
	if (np) {
		struct reserved_mem *rmem = of_reserved_mem_lookup(np);

		if (rmem && rmem->size) {
			spm->pcm_mem = ioremap(rmem->base, rmem->size);
			if (spm->pcm_mem) {
				spm->pcm_mem_phys = rmem->base;
				spm->pcm_mem_size = rmem->size;
				dev_info(&pdev->dev,
					 "PCM code region %pa size 0x%llx\n",
					 &rmem->base,
					 (unsigned long long)rmem->size);
			}
		}
		of_node_put(np);
	}
	if (!spm->pcm_mem)
		dev_warn(&pdev->dev,
			 "SPM reserved memory missing, falling back to DMA\n");

	spm->irq = platform_get_irq(pdev, 0);
	if (spm->irq > 0) {
		ret = devm_request_irq(&pdev->dev, spm->irq, mt6755_spm_irq,
				       IRQF_NO_AUTOEN, "mt6755-spm", spm);
		if (ret) {
			dev_err(&pdev->dev, "SPM IRQ %d request failed: %d\n",
				spm->irq, ret);
			spm->irq = 0;
		}
	} else {
		dev_warn(&pdev->dev, "SPM wake IRQ missing, kick disabled\n");
		spm->irq = 0;
	}

	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++)
		spm->pcm[i].name = mt6755_pcm_fw[i];

	INIT_DELAYED_WORK(&spm->load_work, mt6755_spm_load_work);
	schedule_delayed_work(&spm->load_work, 3 * HZ);

	spm->root = debugfs_create_dir("mt6755-spm", NULL);
	debugfs_create_file("golden", 0444, spm->root, spm, &golden_fops);
	debugfs_create_file("pcm", 0444, spm->root, spm, &pcm_fops);
	debugfs_create_file("state", 0444, spm->root, spm, &state_fops);
	debugfs_create_file("load", 0200, spm->root, spm, &load_fops);
	debugfs_create_file("wrap", 0644, spm->root, spm, &wrap_fops);
	debugfs_create_file("wake", 0444, spm->root, spm, &wake_fops);
	debugfs_create_file("suspend", 0200, spm->root, spm, &suspend_fops);

	platform_set_drvdata(pdev, spm);
	mt6755_spm_global = spm;
	register_syscore_ops(&mt6755_spm_syscore_ops);
	s2idle_set_ops(&mt6755_spm_s2idle_ops);
	INIT_DELAYED_WORK(&spm->s2idle_online_work, mt6755_spm_s2idle_online_work);
	register_pm_notifier(&mt6755_spm_pm_nb);
	dev_info(&pdev->dev, "SPM/PCM ready (step 2, suspend gated by allow_suspend)\n");
	return 0;
}

static int mt6755_spm_remove(struct platform_device *pdev)
{
	struct mt6755_spm *spm = platform_get_drvdata(pdev);
	unsigned int i;

	cancel_delayed_work_sync(&spm->load_work);
	unregister_pm_notifier(&mt6755_spm_pm_nb);
	cancel_delayed_work_sync(&spm->s2idle_online_work);
	unregister_syscore_ops(&mt6755_spm_syscore_ops);
	s2idle_set_ops(NULL);
	mt6755_spm_global = NULL;
	debugfs_remove_recursive(spm->root);
	for (i = 0; i < ARRAY_SIZE(spm->pcm); i++) {
		struct mt6755_pcm_info *p = &spm->pcm[i];

		if (p->code_buf && !spm->pcm_mem)
			dma_free_coherent(spm->dev, p->code_len, p->code_buf,
					  p->code_dma);
		if (p->fw)
			release_firmware(p->fw);
	}
	if (spm->ddrphy)
		iounmap(spm->ddrphy);
	if (spm->pwrap)
		iounmap(spm->pwrap);
	if (spm->pcm_mem)
		iounmap(spm->pcm_mem);
	return 0;
}

static const struct of_device_id mt6755_spm_of_match[] = {
	{ .compatible = "mediatek,mt6755-spm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6755_spm_of_match);

static const struct dev_pm_ops mt6755_spm_pm_ops = {
	.prepare = mt6755_spm_prepare,
	.complete = mt6755_spm_complete,
};

static struct platform_driver mt6755_spm_driver = {
	.probe = mt6755_spm_probe,
	.remove = mt6755_spm_remove,
	.driver = {
		.name = "mt6755-spm",
		.of_match_table = mt6755_spm_of_match,
		.pm = &mt6755_spm_pm_ops,
	},
};
module_platform_driver(mt6755_spm_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6755 SPM/PCM support");
