// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6755 MD1 CLDMA transport (bring-up stage).
 *
 * Uses the stock MT6755 register map and GPD layout, not the newer t9xx/m9xx
 * one.  Nothing here powers on or starts the modem: rings are armed and the
 * CLDMA interrupt is handled, but the MD boot vector is never touched.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/syscalls.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/random.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <linux/vmalloc.h>
#include <linux/uaccess.h>

/* Stock mt6755/cldma_reg.h.  Different from t9xx/m9xx! */
#define CLDMA_AP_SO_CFG			0x0a04
#define CLDMA_AP_SO_CHECKSUM_EN	0x0a74
#define CLDMA_AP_SO_START_ADDR_0	0x0a78
#define CLDMA_AP_SO_CURRENT_ADDR_0	0x0a98
#define CLDMA_AP_SO_STATUS		0x0ab8
#define CLDMA_AP_BUS_CFG		0x0c90
#define CLDMA_AP_L2RIMR0		0x0c58
#define CLDMA_AP_L2RIMCR0		0x0c60
#define CLDMA_AP_L2RIMSR0		0x0c68	/* RIMSR1 is 0x0c6c */

#define CLDMA_AP_UL_VERSION		0x0000
#define CLDMA_AP_UL_START_ADDR_0	0x0004
#define CLDMA_AP_UL_CURRENT_ADDR_0	0x0028
#define CLDMA_AP_UL_STATUS		0x0050
#define CLDMA_AP_UL_START_CMD		0x0054
#define CLDMA_AP_UL_RESUME_CMD		0x0058
#define CLDMA_AP_UL_STOP_CMD		0x005c
#define CLDMA_AP_UL_CFG			0x0074
#define CLDMA_AP_HPQR			0x0118
#define CLDMA_AP_ADDR_REMAP_FROM	0x0d44
#define CLDMA_AP_UL_CHECKSUM_EN	0x0140
#define CLDMA_AP_SO_START_CMD		0x03bc
#define CLDMA_AP_SO_RESUME_CMD		0x03c0
#define CLDMA_AP_SO_STOP_CMD		0x03c4
#define CLDMA_AP_CLDMA_VERSION		0x0400
#define CLDMA_AP_L2TISAR0		0x0410
#define CLDMA_AP_L2TIMR0		0x0418
#define CLDMA_AP_L2TIMCR0		0x0420
#define CLDMA_AP_L2TIMSR0		0x0428
#define CLDMA_AP_L2RISAR0		0x0450
#define CLDMA_AP_L3TISAR0		0x0430
#define CLDMA_AP_L3TIMR0		0x0438
#define CLDMA_AP_L3RISAR0		0x0470
#define CLDMA_AP_L3RIMR0		0x0478
#define CLDMA_AP_CHNL_IDLE		0x04b0
#define CLDMA_AP_CLDMA_IP_BUSY		0x04b4

#define CLDMA_QUEUE_NUM		7	/* MT6755: queues 0..6 (q6 = IMS) */
#define CLDMA_RING_SIZE		32
#define CLDMA_PKT_SIZE		4096

#define CLDMA_GPD_FLAG_HWO	0x01
#define CLDMA_GPD_FLAG_BDP	0x02
#define CLDMA_GPD_FLAG_IOC	0x80

#define CLDMA_INT_DONE		0x000000ff
#define CLDMA_INT_ERROR		0x00ff0000

#define TQSAR(q)	(CLDMA_AP_UL_START_ADDR_0 + (4 * (q)))
#define TQSABAK(q)	(0x0804 + (4 * (q))) /* CLDMA_AP_UL_START_ADDR_BK_0 */
#define TQCPBAK(q)	(0x0828 + (4 * (q))) /* CLDMA_AP_UL_CURRENT_ADDR_BK_0 */
#define RQSAR(q)	(CLDMA_AP_SO_START_ADDR_0 + (4 * (q)))

/* MD1 boot registers, from stock mt6755/cldma_platform.c + modem_reg_base.h */
#define MD_BOOT_VECTOR_EN	0x20000024
#define MD_RGU_BASE		0x200f0100
#define L1_RGU_BASE		0x26010000
#define MD_CLKSW_BASE		0x20150000
#define MD_CLKSW_LEN		0x118
#define MDTOP_PLLMIXED_BASE	0x20140000
#define MD_GLOBAL_CON_DCM_BASE	0x20130000
#define MD_GLOBAL_CON_DCM_LEN	0x1004
#define MDSYS_CLKCTL_BASE	0x20120000
#define MDSYS_CLKCTL_LEN	0xd0
#define MD_PERI_MISC_BASE	0x20060000
#define MD_PERI_MISC_LEN	0xd0
#define MDL1A0_BASE		0x260f0000
#define MDL1A0_LEN		0x200
#define PSMCU_MISC_BASE		0x20200000
#define INFRA_AO_BASE		0x10001000
#define INFRA_RST0_REG_AO	0x0140
#define INFRA_RST1_REG_AO	0x0144
#define INFRA_RST0_REG_PD	0x0150
#define INFRA_RST1_REG_PD	0x0154
#define CLDMA_AO_RST_MASK	BIT(6)
#define CLDMA_PD_RST_MASK	BIT(2)

#define R_CLKSEL_CTL		0x0024
#define R_FLEXCKGEN_SEL0	0x0028
#define R_FLEXCKGEN_SEL1	0x002c
#define R_FLEXCKGEN_SEL2	0x0044
#define R_PLL_STS		0x0040
#define R_FLEXCKGEN_STS0	0x0030
#define R_FLEXCKGEN_STS1	0x0034
#define R_FLEXCKGEN_STS2	0x0048
#define R_L1_PMS		0x00c4
#define R_PSMCU_AO_CLK_CTL	0x00c0
#define R_L1MCU_PWR_AWARE	0x0190
#define R_L1AO_PWR_AWARE	0x0194
#define R_BUSL2DCM_CON3		0x0198
#define R_L1MCU_DCM_CON		0x0180
#define R_L1MCU_DCM_CON2	0x0184
#define REG_DCM_PLLCK_SEL	0x0188
#define MD_GLOBAL_CON_DUMMY	0x1000
#define MD_PLL_MAGIC_NUM	0x67550000
#define WDT_MD_MODE_KEY		0x55000008
#define L1_WDT_MD_MODE_KEY	0x00002200

/* Layout reserved and programmed by LK (stock dmesg):
 *   ccci_md0    : 0x8c000000 - 0x92ffffff (0x7000000)
 *   ccci_share  : 0x96000000 - 0x9614ffff (0x150000)
 * LK also loads the firmware and sets MD1_BANK0/4_MAP, so the kernel must
 * not reload the image nor reprogram the remap.  MD view of the shared
 * memory starts at 0x40000000 (smem_offset_AP_to_MD = 0x56000000). */
#define MD1_MD_IMAGE_BASE	0x8c000000
#define MD1_MD_IMAGE_SIZE	0x7000000
#define MD1_MD_IMAGE_PAYLOAD	0x7000000
#define MD1_SMEM_BASE		0x96000000
/* LK smem_layout tag: ap_md1=0x20000, md1_md3=0x60000@0x20000,
 * ap_md3=0xd0000@0x80000; total 0x150000. */
#define MD1_SMEM_MAP_SIZE	0x150000
#define MD1_SMEM_AP_SIZE	0x20000
#define MD1_SMEM_MD1MD3_OFFSET	0x20000
#define MD1_SMEM_MD1MD3_SIZE	0x60000
#define MD1_SMEM_MD_VIEW	0x40000000
#define MD1_SMEM_EXC_OFFSET	0x00000
#define MD1_SMEM_EXC_SIZE	0x10000
#define MD1_SMEM_RT_OFFSET	0x10000
#define MD1_SMEM_RT_AP_SIZE	0x800
#define MD1_SMEM_RT_MD_SIZE	0x800
/* Stock CCCI_SMEM_MD1_DBM_OFFSET (tail of the 64K exception region). */
#define MD1_SMEM_DBM_OFFSET	0xffc8

extern int md1_image_load(void);
extern size_t md1_image_payload_size(void);
extern phys_addr_t md1_image_base(void);
extern size_t md1_image_size(void);
extern void *md1_image_virt(void);

enum md1_cldma_window {
	W_AO_AP,
	W_AO_MD,
	W_PDN_AP,
	W_PDN_MD,
	W_AP_CCIF,
	W_MD_CCIF,
	W_NUM,
};

struct md1_ccci_header {
	u32 data[2];
	u16 channel;
	u16 seq_num : 15;
	u16 assert_bit : 1;
	u32 reserved;
} __packed;

struct md1_gpd_tx {
	u8 flags;
	u8 checksum;
	u16 debug_id;
	u32 next;
	u32 data_ptr;
	u16 data_len;
	u8 ext_len;
	u8 non_used;
} __packed;

struct md1_gpd_rx {
	u8 flags;
	u8 checksum;
	u16 allow_len;
	u32 next;
	u32 data_ptr;
	u16 data_len;
	u16 debug_id;
} __packed;

struct md1_request {
	void *gpd;
	dma_addr_t gpd_addr;
	struct sk_buff *skb;
	dma_addr_t data_addr;
};

struct md1_ring {
	struct md1_request req[CLDMA_RING_SIZE];
	int nr;
	int done_idx;
	int next_idx;
	u32 packets;
	u32 bytes;
	u32 errors;
	spinlock_t lock;
	struct completion tx_done;
};

typedef void (*md1_cldma_rx_cb_t)(struct sk_buff *skb, void *priv);

struct md1_cldma {
	struct device *dev;
	void __iomem *win[W_NUM];
	struct dma_pool *pool;
	struct workqueue_struct *wq;
	struct work_struct tx_work;
	struct work_struct rx_work;
	struct md1_ring tx[CLDMA_QUEUE_NUM];
	struct md1_ring rx[CLDMA_QUEUE_NUM];
	struct {
		md1_cldma_rx_cb_t cb;
		void *priv;
	} rx_hook[CLDMA_QUEUE_NUM];
	u32 md_id;
	u32 capability;
	u32 smem_size;
	unsigned int irq[3];
	u8 q_raw[128];
	u16 seq_out[64];
	spinlock_t seq_lock;
	int q_len;
	u8 q_features[64];
	bool have_query;
	unsigned int mdlog_mode;
	md1_cldma_rx_cb_t q1_cb;
	void *q1_priv;
	bool started;
	/* Persistent view of the shared memory: the CCIF ISR must not
	 * memremap() (vmalloc BUG_ON(in_interrupt())). */
	void *smem;
	bool exception;
	/* Persistent crash log at the tail of the ccci-md1 reserved region. */
	void __iomem *crash;
	/* Uplink context restore after suspend (PDN-domain TQSAR loss). */
	u32 restore_count;
	u32 restore_failures;
};

static void md1_tx_work(struct work_struct *work);
static void md1_rx_work(struct work_struct *work);
static void md1_cldma_stop_locked(struct md1_cldma *c);

static void md1_cldma_hw_stop_irq(struct md1_cldma *c);
int md1_cldma_send_skb(unsigned int queue, struct sk_buff *skb,
		       unsigned long timeout);

static unsigned int md1_mdlog_mode = 2;
module_param_named(mdlog_mode, md1_mdlog_mode, uint, 0644);

/* Runtime-feature knobs for bring-up experiments.  They can be changed at
 * runtime and pushed with the "resend" sysfs attribute. */
static unsigned short md1_wm_id = 0x39;
module_param_named(wm_id, md1_wm_id, ushort, 0644);
static unsigned int md1_sbp_code;
module_param_named(sbp_code, md1_sbp_code, uint, 0644);
static unsigned int md1_feat4 = 2;
module_param_named(feature4, md1_feat4, uint, 0644);
static unsigned int md1_feat12 = 1;
module_param_named(feature12, md1_feat12, uint, 0644);

/* Optional MD log (queue 2 / CCCI_MD_LOG_RX) capture ring exposed in debugfs. */
#define MD1_Q2_BUF_SIZE (64 * 1024 * 1024)
static u8 *md1_q2_buf;
static size_t md1_q2_len;
static bool md1_q2_capture;
static DEFINE_SPINLOCK(md1_q2_lock);
static struct delayed_work md1_mdlog_work;
static u8 md1_splm_token;

static struct md1_cldma *md1_cldma_ctrl;
static DEFINE_MUTEX(md1_cldma_api_lock);
static struct platform_device *md1_cldma_fallback;

static struct md1_cldma *to_cldma_from_work(struct work_struct *work, bool tx)
{
	if (tx)
		return container_of(work, struct md1_cldma, tx_work);
	return container_of(work, struct md1_cldma, rx_work);
}

/* Stock md_cldma_hw_reset(): assert then deassert the CLDMA AO/PD resets
 * in INFRA_AO.  A wedged queue keeps L2RISAR0 latched and ignores new
 * START commands until this is done. */
static void md1_cldma_hw_reset(void)
{
	void __iomem *infra = ioremap(INFRA_AO_BASE, 0x1000);
	u32 v;

	if (!infra) {
		pr_warn("md1_cldma: cannot map INFRA_AO for CLDMA reset\n");
		return;
	}

	v = readl(infra + INFRA_RST0_REG_AO);
	v &= ~CLDMA_AO_RST_MASK;
	v |= CLDMA_AO_RST_MASK;
	writel(v, infra + INFRA_RST0_REG_AO);
	v = readl(infra + INFRA_RST1_REG_AO);
	v &= ~CLDMA_AO_RST_MASK;
	v |= CLDMA_AO_RST_MASK;
	writel(v, infra + INFRA_RST1_REG_AO);

	v = readl(infra + INFRA_RST0_REG_PD);
	v &= ~CLDMA_PD_RST_MASK;
	v |= CLDMA_PD_RST_MASK;
	writel(v, infra + INFRA_RST0_REG_PD);
	v = readl(infra + INFRA_RST1_REG_PD);
	v &= ~CLDMA_PD_RST_MASK;
	v |= CLDMA_PD_RST_MASK;
	writel(v, infra + INFRA_RST1_REG_PD);
	iounmap(infra);
}

static void md1_hw_reset(struct md1_cldma *c)
{
	void __iomem *ao = c->win[W_AO_AP];
	void __iomem *pdn = c->win[W_PDN_AP];

	/* Stock cldma_reset(): enable AP OUT DMA, split mode, no checksum,
	 * no high priority queue, and the MD_CACHE_TO_NONECACHE remap that
	 * MT6755 enables unconditionally. */
	writel(readl(ao + CLDMA_AP_SO_CFG) | 0x5, ao + CLDMA_AP_SO_CFG);
	writel(readl(ao + CLDMA_AP_BUS_CFG) | 0x2, ao + CLDMA_AP_BUS_CFG);
	writel(0, pdn + CLDMA_AP_HPQR);
	writel(0, pdn + CLDMA_AP_UL_CHECKSUM_EN);
	writel(0, ao + CLDMA_AP_SO_CHECKSUM_EN);
	writel(0xf0000000, ao + CLDMA_AP_ADDR_REMAP_FROM);
}

static int md1_ring_alloc(struct md1_cldma *c, struct md1_ring *ring, bool tx,
			  unsigned int queue)
{
	int i;

	ring->nr = CLDMA_RING_SIZE;
	ring->done_idx = 0;
	ring->next_idx = 0;
	spin_lock_init(&ring->lock);
	init_completion(&ring->tx_done);

	for (i = 0; i < ring->nr; i++) {
		struct md1_request *req = &ring->req[i];
		struct md1_gpd_tx *tgpd;
		struct md1_gpd_rx *rgpd;
		struct sk_buff *skb;

		req->gpd = dma_pool_zalloc(c->pool, GFP_KERNEL, &req->gpd_addr);
		if (!req->gpd)
			return -ENOMEM;

		if (tx) {
			tgpd = req->gpd;
			tgpd->flags = CLDMA_GPD_FLAG_IOC;
		} else {
			skb = alloc_skb(CLDMA_PKT_SIZE, GFP_KERNEL);
			if (!skb)
				return -ENOMEM;
			req->skb = skb;
			req->data_addr = dma_map_single(c->dev, skb->data,
							CLDMA_PKT_SIZE,
							DMA_FROM_DEVICE);
			if (dma_mapping_error(c->dev, req->data_addr)) {
				dev_kfree_skb(skb);
				req->skb = NULL;
				return -EIO;
			}
			rgpd = req->gpd;
			rgpd->flags = CLDMA_GPD_FLAG_HWO | CLDMA_GPD_FLAG_IOC;
			rgpd->allow_len = CLDMA_PKT_SIZE;
			rgpd->data_ptr = (u32)req->data_addr;
		}
	}

	/* All GPDs are allocated now; link them into a ring. */
	for (i = 0; i < ring->nr; i++) {
		dma_addr_t next = ring->req[(i + 1) % ring->nr].gpd_addr;

		if (tx) {
			struct md1_gpd_tx *t = ring->req[i].gpd;

			t->next = (u32)next;
		} else {
			struct md1_gpd_rx *r = ring->req[i].gpd;

			r->next = (u32)next;
		}
	}

	return 0;
}

static void md1_ring_free(struct md1_cldma *c, struct md1_ring *ring, bool tx)
{
	int i;

	for (i = 0; i < ring->nr; i++) {
		struct md1_request *req = &ring->req[i];

		if (req->skb) {
			if (!dma_mapping_error(c->dev, req->data_addr))
				dma_unmap_single(c->dev, req->data_addr,
						 CLDMA_PKT_SIZE,
						 DMA_FROM_DEVICE);
			dev_kfree_skb(req->skb);
			req->skb = NULL;
		}
		if (req->gpd)
			dma_pool_free(c->pool, req->gpd, req->gpd_addr);
		req->gpd = NULL;
	}
}

static void md1_tx_collect(struct md1_cldma *c, struct md1_ring *ring,
			   unsigned int queue)
{
	unsigned long flags;

	while (1) {
		struct md1_request *req;
		struct md1_gpd_tx *gpd;
		struct sk_buff *skb;

		spin_lock_irqsave(&ring->lock, flags);
		req = &ring->req[ring->done_idx];
		gpd = req->gpd;
		if ((gpd->flags & CLDMA_GPD_FLAG_HWO) || !req->skb) {
			spin_unlock_irqrestore(&ring->lock, flags);
			break;
		}
		skb = req->skb;
		ring->packets++;
		ring->bytes += gpd->data_len;
		req->skb = NULL;
		if (!dma_mapping_error(c->dev, req->data_addr))
			dma_unmap_single(c->dev, req->data_addr,
					 skb->len, DMA_TO_DEVICE);
		req->data_addr = 0;
		ring->done_idx = (ring->done_idx + 1) % ring->nr;
		spin_unlock_irqrestore(&ring->lock, flags);

		dev_kfree_skb(skb);
		complete(&ring->tx_done);
	}
	writel(1u << queue, c->win[W_PDN_AP] + CLDMA_AP_L2TIMCR0);
	readl(c->win[W_PDN_AP] + CLDMA_AP_L2TIMCR0); /* dummy read */
}

static void md1_rx_refill(struct md1_cldma *c, struct md1_ring *ring,
			  unsigned int queue)
{
	unsigned long flags;
	int collected = 0;

	while (1) {
		struct md1_request *req;
		struct md1_gpd_rx *gpd;
		struct sk_buff *skb;
		dma_addr_t dma;
		int idx;

		spin_lock_irqsave(&ring->lock, flags);
		idx = ring->done_idx;
		req = &ring->req[idx];
		gpd = req->gpd;
		if (gpd->flags & CLDMA_GPD_FLAG_HWO) {
			spin_unlock_irqrestore(&ring->lock, flags);
			break;
		}

		/* RX completed: account for it, then re-arm this GPD. */
		ring->packets++;
		ring->bytes += gpd->data_len;
		collected++;
		{
			struct sk_buff *done_skb = req->skb;
			md1_cldma_rx_cb_t cb = c->rx_hook[queue].cb;
			void *priv = c->rx_hook[queue].priv;

			if (done_skb) {
				dma_unmap_single(c->dev, req->data_addr,
						 CLDMA_PKT_SIZE, DMA_FROM_DEVICE);
				req->skb = NULL;
				/* Stock cldma_gpd_rx_collect(): the RX skb starts
				 * with len=0; HW reports the received size in
				 * data_len, so put() it rather than trim(). */
				if (gpd->data_len && gpd->data_len <= CLDMA_PKT_SIZE)
					skb_put(done_skb, gpd->data_len);
			}
			spin_unlock_irqrestore(&ring->lock, flags);
			if (done_skb) {
				if (cb)
					cb(done_skb, priv);
				else
					dev_kfree_skb(done_skb);
			}
			spin_lock_irqsave(&ring->lock, flags);
		}
		skb = alloc_skb(CLDMA_PKT_SIZE, GFP_ATOMIC);
		if (!skb) {
			req->skb = NULL;
			ring->errors++;
			spin_unlock_irqrestore(&ring->lock, flags);
			break;
		}
		dma = dma_map_single(c->dev, skb->data, CLDMA_PKT_SIZE,
				     DMA_FROM_DEVICE);
		if (dma_mapping_error(c->dev, dma)) {
			dev_kfree_skb(skb);
			req->skb = NULL;
			ring->errors++;
			spin_unlock_irqrestore(&ring->lock, flags);
			break;
		}
		req->skb = skb;
		req->data_addr = dma;
		gpd->data_ptr = (u32)dma;
		gpd->data_len = 0;
		gpd->allow_len = CLDMA_PKT_SIZE;
		dma_wmb();
		gpd->flags |= CLDMA_GPD_FLAG_HWO;
		ring->done_idx = (idx + 1) % ring->nr;
		spin_unlock_irqrestore(&ring->lock, flags);
	}

	/* Resume the RX queue only when this round collected something. */
	if (collected) {
		writel(1u << queue, c->win[W_PDN_AP] + CLDMA_AP_SO_RESUME_CMD);
		readl(c->win[W_PDN_AP] + CLDMA_AP_SO_RESUME_CMD); /* dummy read */
		writel(readl(c->win[W_PDN_AP] + CLDMA_AP_CLDMA_IP_BUSY),
		       c->win[W_PDN_AP] + CLDMA_AP_CLDMA_IP_BUSY);
	}

	/* Always re-open this queue's DONE interrupt, even if the ring was
	 * already drained by an earlier rx_work round; otherwise a stale
	 * L2RISAR0 bit can leave the queue masked forever. */
	writel(1u << queue, c->win[W_AO_AP] + CLDMA_AP_L2RIMCR0);
	readl(c->win[W_AO_AP] + CLDMA_AP_L2RIMCR0); /* dummy read */
}

struct md1_feature_support {
	u8 support_mask : 4;
	u8 version : 4;
} __packed;

struct md1_runtime_feature {
	u8 feature_id;
	struct md1_feature_support support_info;
	u8 reserved[2];
	u32 data_len;
} __packed;

struct md1_runtime_shm {
	u32 addr;
	u32 size;
} __packed;

/* Stock struct ap_query_md_feature (v2 handshake). */
struct md1_ap_query {
	u32 head_pattern;
	struct md1_feature_support feature_set[64];
	u32 share_memory_support;
	u32 ap_runtime_data_addr;
	u32 ap_runtime_data_size;
	u32 md_runtime_data_addr;
	u32 md_runtime_data_size;
	u32 set_md_mpu_start_addr;
	u32 set_md_mpu_total_size;
	u32 tail_pattern;
} __packed;

/* Mirrors config_ap_side_feature() from stock port_kernel.c. */
static const u8 md1_ap_support[64] = {
	[0]  = 2, /* BOOT_INFO */
	[1]  = 2, /* EXCEPTION_SHARE_MEMORY */
	[2]  = 1, /* CCIF_SHARE_MEMORY: NOT_SUPPORT on MD_SYS1 */
	[3]  = 1, /* DHL_SHARE_MEMORY */
	[4]  = 2, /* MD1MD3_SHARE_MEMORY */
	[5]  = 2, /* MISC_INFO_HIF_DMA_REMAP */
	[6]  = 1, /* MISC_INFO_RTC_32K_LESS */
	[7]  = 2, /* MISC_INFO_RANDOM_SEED_NUM */
	[8]  = 2, /* MISC_INFO_GPS_COCLOCK */
	[9]  = 2, /* MISC_INFO_SBP_ID */
	[10] = 2, /* MISC_INFO_CCCI */
	[11] = 2, /* MISC_INFO_CLIB_TIME */
	[12] = 1, /* MISC_INFO_C2K: no MD3/C2K in this bring-up */
	[13] = 3, /* MD_IMAGE_START_MEMORY: OPTIONAL_SUPPORT */
	[14] = 1, /* CCISM_SHARE_MEMORY */
	[15] = 1, /* CCB_SHARE_MEMORY */
	[16] = 1, /* DHL_RAW_SHARE_MEMORY */
	[17] = 1, /* DT_NETD_SHARE_MEMORY */
	[18] = 1, /* DT_USB_SHARE_MEMORY */
	[19] = 1, /* EE_AFTER_EPOF */
	[20] = 1, /* CCMNI_MTU */
	[21] = 1, /* MISC_INFO_CUSTOMER_VAL */
};

/* The modem enables sequence checking (feature 10 = SEQ_CHECK) and verifies
 * every AP->MD packet: seq_num must advance per channel and assert_bit marks
 * the single-task boot phase. */
static u32 md1_chword(struct md1_cldma *c, unsigned int ch)
{
	unsigned long flags;
	u16 seq;

	spin_lock_irqsave(&c->seq_lock, flags);
	seq = c->seq_out[ch & 63]++;
	spin_unlock_irqrestore(&c->seq_lock, flags);

	return (ch & 0xffffu) | ((u32)(seq & 0x7fffu) << 16) | 0x80000000u;
}

/* Sequence numbers are owned by the CLDMA instance, not by a consumer
 * module: md1_ccmni can be reloaded without rewinding the modem's
 * per-channel RX sequence counter, and recover resets them atomically. */
u32 md1_cldma_seq_word(unsigned int ch)
{
	struct md1_cldma *c = READ_ONCE(md1_cldma_ctrl);

	if (!c)
		return (ch & 0xffffu) | 0x80000000u;
	return md1_chword(c, ch);
}
EXPORT_SYMBOL_GPL(md1_cldma_seq_word);

/* The stock ccci_mdinit sends this struct (through the monitor ioctl)
 * before the modem boots: it tells the modem where the runtime blob in
 * shared memory lives. */
static void md1_send_runtime_query(struct md1_cldma *c)
{
	struct md1_ccci_header *h;
	struct md1_ap_query *q;
	struct sk_buff *skb;
	size_t len = sizeof(*h) + sizeof(*q);
	u32 chw;

	skb = alloc_skb(len, GFP_ATOMIC);
	if (!skb)
		return;
	h = skb_put(skb, sizeof(*h));
	memset(h, 0, sizeof(*h));
	h->data[0] = 0;
	h->data[1] = len;
	chw = md1_chword(c, 1); /* CCCI_CONTROL_TX */
	h->channel = chw & 0xffff;
	h->seq_num = (chw >> 16) & 0x7fff;
	h->assert_bit = 1;
	h->reserved = 0x5555ffff; /* MD_INIT_CHK_ID */

	q = skb_put(skb, sizeof(*q));
	memset(q, 0, sizeof(*q));
	q->head_pattern = 0x43434349; /* AP_FEATURE_QUERY_PATTERN */
	q->tail_pattern = 0x43434349;
	q->share_memory_support = 1;
	q->ap_runtime_data_addr = MD1_SMEM_MD_VIEW + MD1_SMEM_RT_OFFSET;
	q->ap_runtime_data_size = MD1_SMEM_RT_AP_SIZE;
	q->md_runtime_data_addr = MD1_SMEM_MD_VIEW + MD1_SMEM_RT_OFFSET +
				  MD1_SMEM_RT_AP_SIZE;
	q->md_runtime_data_size = MD1_SMEM_RT_MD_SIZE;
	q->set_md_mpu_start_addr = MD1_SMEM_MD_VIEW;
	q->set_md_mpu_total_size = 0x20000;

	md1_cldma_send_skb(0, skb, 0);
}

static void md1_send_runtime_data(struct md1_cldma *c, const u8 *md_features)
{
	u8 *rt = NULL;
	void *smem = NULL;
	int i;

	if (!md_features)
		return;

	smem = memremap(MD1_SMEM_BASE, MD1_SMEM_MAP_SIZE, MEMREMAP_WC);
	if (smem) {
		u32 *dbm = (u32 *)((u8 *)smem + MD1_SMEM_DBM_OFFSET);

		rt = (u8 *)smem + MD1_SMEM_RT_OFFSET;
		memset(rt, 0, MD1_SMEM_RT_AP_SIZE);
		/* Stock eccci_smem_sub_region_init() + PBM init_md1_section_level():
		 * guard patterns around the MD1 DBM block and the section-level
		 * table values logged by the reference stock kernel. */
		dbm[0] = 0x44444444;	/* guard head */
		dbm[1] = 0x44444444;
		for (i = 2; i < 12; i++)
			dbm[i] = 0;
		dbm[7] = 0x011befbf;	/* SECTION_LEVLE_2G  */
		dbm[8] = 0x00d84a75;	/* SECTION_LEVLE_3G  */
		dbm[9] = 0x00d84a75;	/* SECTION_LEVLE_4G  */
		dbm[10] = 0x00d84a75;	/* SECTION_LEVLE_TDD */
		dbm[12] = 0x44444444;	/* guard tail */
		dbm[13] = 0x44444444;
	} else {
		pr_warn("md1_cldma: cannot map shared memory 0x%x\n",
			MD1_SMEM_BASE);
	}

	/* Byte-for-byte layout of the stock runtime blob (verified through
	 * the CCCI AAT interface on the reference device).  The modem reads
	 * this region directly; there is no reply packet to MD_INIT. */
	for (i = 0; i < 64; i++) {
		u8 md_mask = md_features[i] & 0xf;
		u8 md_ver = md_features[i] >> 4;
		u8 ap_sup = md1_ap_support[i];
		u8 resp = 1; /* NOT_SUPPORT */
		struct md1_runtime_feature f;
		u32 data[4] = { };

		if (i == 4)
			ap_sup = md1_feat4;
		else if (i == 12)
			ap_sup = md1_feat12;

		memset(&f, 0, sizeof(f));
		f.feature_id = i;
		if (md_mask == 2 || md_mask == 0) {
			resp = md_mask;
		} else if (md_mask == 3) {
			if (md_ver == 0 && ap_sup >= 2)
				resp = 2;
		} else if (md_mask == 4) {
			resp = 2;
		}
		f.support_info.support_mask = resp;

		if (resp == 2) {
			switch (i) {
			case 0: /* BOOT_INFO */
				f.data_len = 16;
				data[0] = 0; /* CCCI_CONTROL_RX */
				/* booting_start_id = (mdlog_flag << 8) |
				 * NORMAL_BOOT_ID; MODE_USB=1 to get modem log */
				data[1] = (c->mdlog_mode << 8);
				break;
			case 1: /* EXCEPTION_SHARE_MEMORY */
			case 4: /* MD1MD3_SHARE_MEMORY */
			case 13: /* MD_IMAGE_START_MEMORY */
			{
				struct md1_runtime_shm *sh = (void *)data;

				f.data_len = sizeof(*sh);
				if (i == 1) {
					sh->addr = MD1_SMEM_MD_VIEW +
						   MD1_SMEM_EXC_OFFSET;
					sh->size = MD1_SMEM_EXC_SIZE;
				} else if (i == 4) {
					/* MD1<->MD3 smem from LK smem_layout */
					sh->addr = MD1_SMEM_MD_VIEW +
						   MD1_SMEM_MD1MD3_OFFSET;
					sh->size = MD1_SMEM_MD1MD3_SIZE;
				} else {
					sh->addr = MD1_MD_IMAGE_BASE;
					sh->size = md1_image_payload_size();
				}
				break;
			}
			case 5: /* HIF_DMA_REMAP */
			case 8: /* GPS_COCLOCK */
				f.data_len = 16;
				break;
			case 7: /* RANDOM_SEED */
				f.data_len = 16;
				get_random_bytes(&data[0], 4);
				break;
			case 9: /* SBP_ID: sbp_code, wm_id */
				f.data_len = 16;
				data[0] = md1_sbp_code;
				data[1] = md1_wm_id;
				break;
			case 10: /* CCCI: SEQ_CHECK | POLL_MD */
				f.data_len = 16;
				data[0] = 0x3;
				break;
			case 11: /* CLIB_TIME (seconds, tz) */
			{
				struct timespec64 ts;

				ktime_get_real_ts64(&ts);
				f.data_len = 16;
				data[0] = (u32)ts.tv_sec;
				data[1] = (u32)(ts.tv_sec >> 32);
				break;
			}
			case 12: /* C2K: C2K + SRLTE */
				f.data_len = 16;
				data[0] = 0x5;
				break;
			case 19: /* EE_AFTER_EPOF */
				f.data_len = 16;
				break;
			case 20: /* CCMNI_MTU */
				f.data_len = 4;
				data[0] = 3584 - 16;
				break;
			default:
				f.data_len = 0;
				break;
			}
		}

		if (rt) {
			memcpy(rt, &f, sizeof(f));
			rt += sizeof(f);
			if (f.data_len) {
				memcpy(rt, data, f.data_len);
				rt += f.data_len;
			}
		}
	}

	if (smem) {
		pr_info("md1_cldma: runtime data written at 0x%x (wm_id=0x%x sbp_code=%u feat4=%u feat12=%u)\n",
			MD1_SMEM_BASE + MD1_SMEM_RT_OFFSET, md1_wm_id,
			md1_sbp_code, md1_feat4, md1_feat12);
		memunmap(smem);
	}
	md1_send_runtime_query(c);
}

#define CCCI_CH_UART2_RX	10
#define CCCI_CH_FS_RX		14
#define CCCI_CH_RPC_RX		32
#define CCCI_CH_IPC_RX		34
#define CCCI_CH_UART1_RX	6
#define CCCI_CH_UART1_TX	8
#define CCCI_CH_RPC_TX		33
#define CCCI_CH_UART1_RX	6
#define CCCI_CH_UART1_TX	8
/* AP CCIF0 (see the stock mdcldma DT node): AP->MD data goes through
 * CLDMA, but the modem must be poked through CCIF after every queued
 * packet, exactly like md_cd_ccif_send(md, AP_MD_PEER_WAKEUP). */
#define APCCIF_CON	0x00
#define APCCIF_BUSY	0x04
#define APCCIF_TCHNUM	0x0c
#define APCCIF_RCHNUM	0x10
#define APCCIF_ACK	0x14
#define AP_MD_PEER_WAKEUP 5

static void md1_ccif_init(struct md1_cldma *c)
{
	void __iomem *ap = c->win[W_AP_CCIF];

	writel(0x1, ap + APCCIF_CON);	/* arbitration */
	writel(0xffff, ap + APCCIF_ACK);
}

static void __maybe_unused md1_ccif_wakeup(struct md1_cldma *c)
{
	void __iomem *ap = c->win[W_AP_CCIF];
	u32 busy = readl(ap + APCCIF_BUSY);

	if (busy & (1u << AP_MD_PEER_WAKEUP))
		return;
	writel(1u << AP_MD_PEER_WAKEUP, ap + APCCIF_BUSY);
	writel(AP_MD_PEER_WAKEUP, ap + APCCIF_TCHNUM);
}

#define CCCI_CH_FS_TX		15
#define RPC_API_RESP_ID		0xFFFF0000u
#define FS_API_RESP_ID		0xFFFF0000u
#define MD1_FS_TX_QUEUE		1
#define FS_CCCI_OP_OPEN		0x1001
#define FS_CCCI_OP_SEEK		0x1002
#define FS_CCCI_OP_READ		0x1003
#define FS_CCCI_OP_CLOSE	0x1005
#define FS_CCCI_OP_CLOSEALL	0x1006
#define FS_CCCI_OP_GETFILESIZE	0x1009
#define FS_CCCI_OP_GETATTRIBUTES	0x1010
#define FS_CCCI_OP_CREATEDIR	0x1007
#define FS_CCCI_OP_WRITE		0x1004
#define FS_CCCI_OP_CMPT_READ	0x1022
#define FS_CCCI_OP_COPY		0x100c
#define FS_CCCI_OP_FINDFIRST	0x1012
#define FS_CCCI_OP_FINDNEXT	0x1013
#define FS_CCCI_OP_FINDCLOSE	0x1014
#define FS_CCCI_OP_GETDISKINFO	0x100E
#define FS_ATTR_DIR		0x10
#define FS_ATTR_ARCHIVE		0x20

static void md1_dump_tx(const char *tag, const u8 *p, size_t len)
{
	size_t i, n = min_t(size_t, len, 48);

	pr_info("md1_cldma: %s tx %zu:", tag, len);
	for (i = 0; i + 4 <= n; i += 4) {
		u32 v;

		memcpy(&v, p + i, 4);
		pr_cont(" %08x", v);
	}
	pr_cont("\n");
}

/* FS/RPC replies use the same 5-word CCCI header: data0, length, channel,
 * reqBuf and the op id, followed by npacks and (len, data) packs. */
static void md1_fs_send(struct md1_cldma *c, struct sk_buff *skb, u32 op_id,
			int npacks, const void **packs, const u32 *lens)
{
	u32 chword, *w;
	size_t len = 20 + 4;
	struct sk_buff *out;
	u8 *o;
	int i, ret;

	for (i = 0; i < npacks; i++)
		len += 4 + ((lens[i] + 3) & ~3u);

	out = alloc_skb(len, GFP_ATOMIC);
	if (!out)
		return;
	o = skb_put(out, len);
	memset(o, 0, len);

	*(u32 *)(o + 0) = 0;
	*(u32 *)(o + 4) = len;
	chword = md1_chword(c, CCCI_CH_FS_TX);
	*(u32 *)(o + 8) = chword;
	memcpy(o + 12, skb->data + 12, 4);	/* reqBuf */
	*(u32 *)(o + 16) = op_id | FS_API_RESP_ID;
	*(u32 *)(o + 20) = npacks;

	w = (u32 *)(o + 24);
	for (i = 0; i < npacks; i++) {
		*w++ = lens[i];
		if (lens[i]) {
			memcpy(w, packs[i], lens[i]);
			w = (u32 *)((u8 *)w + ((lens[i] + 3) & ~3u));
		}
	}

	md1_dump_tx("fs", o, len);
	/* Called from the RX workqueue: never block on TX completion here,
	 * tx_work runs on the same workqueue and would deadlock. */
	ret = md1_cldma_send_skb(MD1_FS_TX_QUEUE, out, 0);
	if (ret)
		pr_err("md1_cldma: fs reply op=0x%x q%d not sent: %d\n",
		       op_id, MD1_FS_TX_QUEUE, ret);
}

struct md1_disk_info {
	char label[24];
	char drive_letter;
	char write_protect;
	char reserved[2];
	u32 serial_number;
	u32 first_physical_sector;
	u32 fat_type;
	u32 fat_count;
	u32 max_dir_entries;
	u32 bytes_per_sector;
	u32 sectors_per_cluster;
	u32 total_clusters;
	u32 bad_clusters;
	u32 free_clusters;
	u32 files;
	u32 file_chains;
	u32 free_chains;
	u32 largest_free_chain;
} __packed;

struct md1_cmpt_read {
	u32 op;
	u32 ret0;
	u32 ret1;
	u32 openflag;
	u32 filesize;
	u32 offset;
	u32 from;
	u32 ptr;
	u32 length;
	u32 bytesread;
} __packed;

#define MD1_FS_ROOT		"/root/md1-fs"
#define MD1_FS_MAX_FILES	8
#define MD1_FS_MAX_DATA		3500

static struct file *md1_fs_tab[MD1_FS_MAX_FILES];
static DEFINE_MUTEX(md1_fs_lock);

/* "Z:\NVRAM\CALIBRAT\AV01_000" (UTF-16LE) -> MD1_FS_ROOT/NVRAM/CALIBRAT/... */
static int md1_fs_mkpath(const u8 *p, u32 len, char *out, size_t outlen)
{
	char raw[192];
	u32 i, n = 0;
	char *q;

	if (!p || len < 4 || len >= sizeof(raw) * 2)
		return -EINVAL;
	for (i = 0; i + 1 < len && n < sizeof(raw) - 1; i += 2) {
		raw[n++] = p[i];
		if (!p[i])
			break;
	}
	raw[n] = 0;

	{
		static const struct {
			char letter;
			const char *base;
		} drives[] = {
			{ 'Z', MD1_FS_ROOT },
			{ 'X', MD1_FS_ROOT "-x" },
			{ 'Y', MD1_FS_ROOT "-y" },
			{ 'V', MD1_FS_ROOT "-v" },
			{ 'U', MD1_FS_ROOT "-u" },
			{ 'T', MD1_FS_ROOT "-t" },
			{ 'S', MD1_FS_ROOT "-s" },
			{ 'W', MD1_FS_ROOT "-w" },
		};
		const char *base = NULL;
		unsigned int d;

		for (d = 0; d < ARRAY_SIZE(drives); d++) {
			if (raw[0] == drives[d].letter) {
				base = drives[d].base;
				break;
			}
		}
		if (!base || raw[1] != ':')
			return -EINVAL;
		q = raw + 2;
		while (*q == '\\' || *q == '/')
			q++;
		snprintf(out, outlen, "%s/%s", base, q);
		for (q = out; *q; q++)
			if (*q == '\\')
				*q = '/';
		return 0;
	}
}

struct md1_fs_param {
	const u8 *p;
	u32 len;
};

static int md1_fs_params(struct sk_buff *skb, struct md1_fs_param *par, int max)
{
	u32 num = 0, off = 24, plen;
	int i;

	if (skb->len >= 24)
		memcpy(&num, skb->data + 20, 4);
	if (num > max)
		num = max;
	for (i = 0; i < num; i++) {
		if (off + 4 > skb->len)
			return i;
		memcpy(&plen, skb->data + off, 4);
		off += 4;
		if (off + plen > skb->len)
			return i;
		par[i].p = skb->data + off;
		par[i].len = plen;
		off += (plen + 3) & ~3u;
	}
	return num;
}

static struct file *md1_fs_get(u32 h)
{
	struct file *f = NULL;

	if (!h || h > MD1_FS_MAX_FILES)
		return NULL;
	mutex_lock(&md1_fs_lock);
	f = md1_fs_tab[h - 1];
	mutex_unlock(&md1_fs_lock);
	return f;
}


/* ---- directory enumeration (FINDFIRST / FINDNEXT) ---- */
struct md1_dosdir {
	char name[8];
	char ext[3];
	u8 attr;
	u8 ntres;
	u8 ctime10;
	s32 create_dt;
	u16 last_access;
	u16 first_cluster_hi;
	s32 dt;
	u16 first_cluster;
	u32 file_size;
	u32 cluster;
	u32 index;
	u32 stamp;
	u32 drive;
	u32 serial;
} __packed;

#define MD1_FIND_MAX	192

struct md1_find_ctx {
	char dir[192];
	char names[MD1_FIND_MAX][40];
	u8 isdir[MD1_FIND_MAX];
	int count;
	int idx;
	bool active;
};

struct md1_dir_walk {
	struct dir_context ctx;
	struct md1_find_ctx *fc;
};

static struct md1_find_ctx md1_find;

static bool md1_dir_actor(struct dir_context *ctx, const char *name, int namlen,
			  loff_t off, u64 ino, unsigned int d_type)
{
	struct md1_dir_walk *w = container_of(ctx, struct md1_dir_walk, ctx);
	struct md1_find_ctx *fc = w->fc;

	(void)off;
	(void)ino;
	if (fc->count >= MD1_FIND_MAX || namlen <= 0 || namlen >= 40)
		return true;
	memcpy(fc->names[fc->count], name, namlen);
	fc->names[fc->count][namlen] = 0;
	fc->isdir[fc->count] = (d_type == DT_DIR);
	fc->count++;
	return true;
}

static int md1_find_scan(const char *dir, struct md1_find_ctx *fc)
{
	struct md1_dir_walk w = {
		.ctx = { .actor = md1_dir_actor },
		.fc = fc,
	};
	struct file *f;
	int ret;

	fc->count = 0;
	f = filp_open(dir, O_RDONLY, 0);
	if (IS_ERR(f))
		return PTR_ERR(f);
	if (!S_ISDIR(file_inode(f)->i_mode)) {
		fput(f);
		return -ENOTDIR;
	}
	ret = iterate_dir(f, &w.ctx);
	fput(f);
	return ret;
}

static char md1_up(char c)
{
	return (c >= 'a' && c <= 'z') ? c - 'a' + 'A' : c;
}

static char md1_lo(char c)
{
	return (c >= 'A' && c <= 'Z') ? c - 'A' + 'a' : c;
}

static bool md1_wild(const char *pat, const char *name)
{
	while (*pat) {
		if (*pat == '*') {
			while (*pat == '*')
				pat++;
			if (!*pat)
				return true;
			while (*name) {
				if (md1_wild(pat, name))
					return true;
				name++;
			}
			return false;
		}
		if (!*name)
			return false;
		if (*pat != '?' && md1_lo(*pat) != md1_lo(*name))
			return false;
		pat++;
		name++;
	}
	return !*name;
}

static void md1_mk83(const char *name, struct md1_dosdir *d, bool is_dir)
{
	const char *dot = strrchr(name, '.');
	size_t nl = dot ? (size_t)(dot - name) : strlen(name);
	size_t el = dot ? strlen(dot + 1) : 0;
	size_t i;

	memset(d->name, ' ', sizeof(d->name));
	memset(d->ext, ' ', sizeof(d->ext));
	for (i = 0; i < nl && i < sizeof(d->name); i++)
		d->name[i] = md1_up(name[i]);
	for (i = 0; i < el && i < sizeof(d->ext); i++)
		d->ext[i] = md1_up(dot[1 + i]);
	d->attr = is_dir ? FS_ATTR_DIR : FS_ATTR_ARCHIVE;
	d->drive = 'Z';
}

static void md1_find_reply(struct md1_cldma *c, struct sk_buff *skb, u32 op,
			   int idx, const char *base, u32 maxlen, u32 retval)
{
	struct md1_dosdir d;
	const void *pk[4];
	u32 lens[4];
	u8 *u16;
	u32 i, ret = retval;
	size_t nl = strlen(md1_find.names[idx]);

	memset(&d, 0, sizeof(d));
	md1_mk83(md1_find.names[idx], &d, md1_find.isdir[idx]);
	d.ntres = 1;	/* LFN match */

	u16 = kmalloc(2 * 65, GFP_ATOMIC);
	if (!u16) {
		u32 err = (u32)-44;

		pk[0] = &err;
		lens[0] = 4;
		md1_fs_send(c, skb, op, 1, pk, lens);
		return;
	}
	for (i = 0; i < nl && i < 63; i++) {
		u16[2 * i] = md1_find.names[idx][i];
		u16[2 * i + 1] = 0;
	}
	u16[2 * i] = 0;
	u16[2 * i + 1] = 0;

	pk[0] = &ret;
	lens[0] = 4;
	pk[1] = &d;
	lens[1] = sizeof(d);
	pk[2] = u16;
	lens[2] = min_t(u32, 2 * (i + 1), (maxlen + 1) * 2);
	md1_fs_send(c, skb, op, 3, pk, lens);
	kfree(u16);
	(void)base;
}

static void md1_fs_reply(struct md1_cldma *c, struct sk_buff *skb);

/* Multi-GPD CCCI FS requests: bit31 of the CCCI header's data[0] means
 * "send again", i.e. another GPD follows.  The first fragment carries
 * header + op_id + the start of the FS argument buffer; continuation
 * fragments carry header + op_id + the next raw chunk.  Reassemble them
 * before running the normal FS dispatcher. */
#define MD1_FS_REASM_PORTS	8
#define MD1_FS_REASM_MAX	16384
struct md1_fs_reasm {
	u8 *buf;
	u32 len;
};
static struct md1_fs_reasm md1_fs_reasm[MD1_FS_REASM_PORTS];

static void md1_fs_rx(struct md1_cldma *c, struct sk_buff *skb)
{
	struct md1_ccci_header *h = (void *)skb->data;
	struct md1_fs_reasm *r;
	struct sk_buff *out;
	struct md1_ccci_header *oh;
	u32 port, plen;

	if (skb->len < 20)
		goto drop;
	port = h->reserved;
	if (port >= MD1_FS_REASM_PORTS)
		goto normal;
	r = &md1_fs_reasm[port];

	if (h->data[0] & 0x80000000u) {
		if (!r->buf) {
			r->buf = kmalloc(MD1_FS_REASM_MAX, GFP_KERNEL);
			if (!r->buf)
				goto drop;
			r->len = 0;
		}
		if (!r->len) {
			if (skb->len > MD1_FS_REASM_MAX)
				goto reset;
			memcpy(r->buf, skb->data, skb->len);
			r->len = skb->len;
		} else {
			plen = skb->len - 20;	/* skip CCCI header + op_id */
			if (r->len + plen > MD1_FS_REASM_MAX)
				goto reset;
			memcpy(r->buf + r->len, skb->data + 20, plen);
			r->len += plen;
		}
		dev_kfree_skb(skb);
		return;

reset:
		kfree(r->buf);
		r->buf = NULL;
		r->len = 0;
		goto drop;
	}

	if (!r->len)
		goto normal;

	/* Last fragment. */
	plen = skb->len - 20;
	if (r->len + plen > MD1_FS_REASM_MAX)
		goto reset;
	memcpy(r->buf + r->len, skb->data + 20, plen);
	r->len += plen;

	out = alloc_skb(r->len, GFP_KERNEL);
	if (!out)
		goto reset;
	oh = skb_put(out, r->len);
	memcpy(oh, r->buf, r->len);
	oh->data[0] = 0;
	oh->data[1] = out->len;
	kfree(r->buf);
	r->buf = NULL;
	r->len = 0;
	dev_kfree_skb(skb);
	md1_fs_reply(c, out);
	return;

normal:
	md1_fs_reply(c, skb);
	return;
drop:
	dev_kfree_skb(skb);
}

static void md1_fs_reply(struct md1_cldma *c, struct sk_buff *skb)
{
	struct md1_fs_param par[6];
	struct md1_disk_info di;
	char path[192];
	const void *pk[3];
	u32 lens[3];
	u32 op = 0, v0 = 0, v1 = 0, h = 0;
	int num, i;

	if (skb->len >= 20)
		memcpy(&op, skb->data + 16, 4);
	num = md1_fs_params(skb, par, 6);

	pr_info("md1_cldma: fs op=0x%x n=%d len=%u:", op, num, skb->len);
	for (i = 0; i < num; i++) {
		if (par[i].len && par[i].p[1] == 0 && par[i].p[0] >= 0x20) {
			char tmp[96];
			u32 k, m = 0;

			for (k = 0; k + 1 < par[i].len && m < sizeof(tmp) - 1; k += 2)
				tmp[m++] = par[i].p[k];
			tmp[m] = 0;
			pr_cont(" '%s'", tmp);
		} else if (par[i].len >= 4) {
			u32 v;

			memcpy(&v, par[i].p, 4);
			pr_cont(" %u", v);
		}
	}
	pr_cont("\n");

	switch (op) {
	case FS_CCCI_OP_GETDISKINFO:
		/* Byte-identical to the stock answer: success plus an almost
		 * empty DiskInfo (only geometry and cluster counts). */
		memset(&di, 0, sizeof(di));
		di.bytes_per_sector = 512;
		di.sectors_per_cluster = 8;
		di.total_clusters = 7036;
		di.free_clusters = 512;
		v0 = 0;
		pk[0] = &v0;
		lens[0] = 4;
		pk[1] = &di;
		lens[1] = sizeof(di);
		md1_fs_send(c, skb, op, 2, pk, lens);
		goto out;

	case FS_CCCI_OP_GETATTRIBUTES:
	case FS_CCCI_OP_OPEN: {
		struct file *f;
		u32 flags = 0;

		if (num < 1 || md1_fs_mkpath(par[0].p, par[0].len, path,
					    sizeof(path))) {
			v0 = (u32)-19;	/* PATH_NOT_FOUND */
			break;
		}
		if (op == FS_CCCI_OP_OPEN && num >= 2 && par[1].len >= 4)
			memcpy(&flags, par[1].p, 4);

		if (op == FS_CCCI_OP_GETATTRIBUTES) {
			umode_t mode;

			f = filp_open(path, O_RDONLY, 0);
			if (IS_ERR(f)) {
				v0 = (u32)-9;
				break;
			}
			mode = file_inode(f)->i_mode;
			/* stock returns the attribute mask as the only pack */
			v0 = S_ISDIR(mode) ? FS_ATTR_DIR : FS_ATTR_ARCHIVE;
			fput(f);
			break;
		}

		{
			int oflags = O_RDONLY;

			if (flags & 0x10000)	/* FS_CREATE */
				oflags = O_RDWR | O_CREAT;
			if (flags & 0x20000)	/* FS_CREATE_ALWAYS */
				oflags = O_RDWR | O_CREAT | O_TRUNC;
			if (!(flags & 0x100))	/* not FS_READ_ONLY */
				oflags |= O_RDWR;

			f = filp_open(path, oflags, 0660);
			if (IS_ERR(f)) {
				v0 = (u32)-9;
				break;
			}
			mutex_lock(&md1_fs_lock);
			for (i = 0; i < MD1_FS_MAX_FILES; i++) {
				if (!md1_fs_tab[i]) {
					md1_fs_tab[i] = f;
					v0 = i + 1;
					break;
				}
			}
			mutex_unlock(&md1_fs_lock);
			if (i == MD1_FS_MAX_FILES) {
				fput(f);
				v0 = (u32)-5;
			}
		}
		break;
	}

	case FS_CCCI_OP_GETFILESIZE: {
		struct file *f;

		if (num < 1 || par[0].len < 4) {
			v0 = (u32)-10;
			break;
		}
		memcpy(&h, par[0].p, 4);
		f = md1_fs_get(h);
		if (!f) {
			v0 = (u32)-10;
			break;
		}
		v0 = 0;
		v1 = i_size_read(file_inode(f));
		pk[0] = &v0;
		lens[0] = 4;
		pk[1] = &v1;
		lens[1] = 4;
		md1_fs_send(c, skb, op, 2, pk, lens);
		goto out;
	}

	case FS_CCCI_OP_READ: {
		struct file *f;
		u8 *buf;
		u32 want = MD1_FS_MAX_DATA;
		ssize_t got;

		if (num < 1 || par[0].len < 4) {
			v0 = (u32)-10;
			break;
		}
		memcpy(&h, par[0].p, 4);
		if (num >= 2 && par[1].len >= 4)
			memcpy(&want, par[1].p, 4);
		if (want > MD1_FS_MAX_DATA)
			want = MD1_FS_MAX_DATA;
		f = md1_fs_get(h);
		if (!f) {
			v0 = (u32)-10;
			break;
		}
		buf = kmalloc(want, GFP_ATOMIC);
		if (!buf) {
			v0 = (u32)-44;
			break;
		}
		mutex_lock(&md1_fs_lock);
		got = kernel_read(f, buf, want, &f->f_pos);
		mutex_unlock(&md1_fs_lock);
		if (got < 0) {
			kfree(buf);
			v0 = (u32)got;
			break;
		}
		v0 = 0;
		v1 = got;
		pk[0] = &v0;
		lens[0] = 4;
		pk[1] = &v1;
		lens[1] = 4;
		pk[2] = buf;
		lens[2] = got;
		md1_fs_send(c, skb, op, 3, pk, lens);
		kfree(buf);
		goto out;
	}

	case FS_CCCI_OP_SEEK: {
		struct file *f;
		u32 off2 = 0, whence = 0;

		if (num < 3 || par[0].len < 4) {
			v0 = (u32)-10;
			break;
		}
		memcpy(&h, par[0].p, 4);
		memcpy(&off2, par[1].p, 4);
		memcpy(&whence, par[2].p, 4);
		f = md1_fs_get(h);
		if (!f) {
			v0 = (u32)-10;
			break;
		}
		mutex_lock(&md1_fs_lock);
		if (whence == 0)
			f->f_pos = off2;
		else if (whence == 1)
			f->f_pos += off2;
		else
			f->f_pos = i_size_read(file_inode(f)) + off2;
		mutex_unlock(&md1_fs_lock);
		v0 = 0;
		break;
	}

	case FS_CCCI_OP_WRITE: {
		struct file *f;
		u32 nbytes;
		ssize_t n;

		if (num < 3 || par[0].len < 4 || par[2].len < 4) {
			v0 = (u32)-10;
			break;
		}
		memcpy(&h, par[0].p, 4);
		memcpy(&nbytes, par[2].p, 4);
		if (nbytes > par[1].len)
			nbytes = par[1].len;
		f = md1_fs_get(h);
		if (!f) {
			v0 = (u32)-10;
			break;
		}
		mutex_lock(&md1_fs_lock);
		n = kernel_write(f, par[1].p, nbytes, &f->f_pos);
		mutex_unlock(&md1_fs_lock);
		if (n < 0) {
			v0 = (u32)n;
			v1 = 0;
		} else {
			v0 = 0;
			v1 = n;
		}
		pk[0] = &v0;
		lens[0] = 4;
		pk[1] = &v1;
		lens[1] = 4;
		md1_fs_send(c, skb, op, 2, pk, lens);
		goto out;
	}

	case FS_CCCI_OP_CLOSE: {
		struct file *f = NULL;

		if (num >= 1 && par[0].len >= 4) {
			memcpy(&h, par[0].p, 4);
			if (h && h <= MD1_FS_MAX_FILES) {
				mutex_lock(&md1_fs_lock);
				f = md1_fs_tab[h - 1];
				md1_fs_tab[h - 1] = NULL;
				mutex_unlock(&md1_fs_lock);
			}
		}
		if (f) {
			fput(f);
			v0 = 0;
		} else {
			v0 = (u32)-10;
		}
		break;
	}


	case FS_CCCI_OP_FINDFIRST: {
		char pat[192], *base, *mask;
		u32 maxlen = 32;
		int k;

		if (num < 1 || md1_fs_mkpath(par[0].p, par[0].len, pat,
					    sizeof(pat))) {
			v0 = (u32)-19;
			break;
		}
		if (num >= 4 && par[3].len >= 4)
			memcpy(&maxlen, par[3].p, 4);
		if (maxlen == 0 || maxlen > 64)
			maxlen = 64;

		mask = strrchr(pat, '/');
		if (!mask) {
			v0 = (u32)-19;
			break;
		}
		*mask++ = 0;
		base = pat;
		strscpy(md1_find.dir, base, sizeof(md1_find.dir));
		if (md1_find_scan(base, &md1_find) < 0) {
			v0 = (u32)-9;
			break;
		}
		for (k = 0; k < md1_find.count; k++)
			if (md1_find.names[k][0] != '.' &&
			    md1_wild(mask, md1_find.names[k]))
				break;
		if (k == md1_find.count) {
			v0 = (u32)-6;	/* NO_MORE_FILES */
			break;
		}
		md1_find.idx = k + 1;
		md1_find.active = true;
		md1_find_reply(c, skb, op, k, base, maxlen, 1);
		goto out;
	}

	case FS_CCCI_OP_FINDNEXT: {
		char *base = md1_find.dir, *mask;
		u32 maxlen = 32;
		int k;

		if (!md1_find.active) {
			v0 = (u32)-10;
			break;
		}
		if (num >= 2 && par[1].len >= 4)
			memcpy(&maxlen, par[1].p, 4);
		if (maxlen == 0 || maxlen > 64)
			maxlen = 64;
		/* pattern is not kept between calls; match everything */
		mask = (char *)"*";
		for (k = md1_find.idx; k < md1_find.count; k++)
			if (md1_find.names[k][0] != '.')
				break;
		if (k >= md1_find.count) {
			v0 = (u32)-6;
			break;
		}
		md1_find.idx = k + 1;
		md1_find_reply(c, skb, op, k, base, maxlen, 0);
		goto out;
	}

	case FS_CCCI_OP_FINDCLOSE:
		md1_find.active = false;
		v0 = 0;
		break;

	case FS_CCCI_OP_CREATEDIR: {
		struct file *f;

		if (num < 1 || md1_fs_mkpath(par[0].p, par[0].len, path,
					    sizeof(path))) {
			v0 = (u32)-19;
			break;
		}
		f = filp_open(path, O_RDONLY | O_DIRECTORY, 0);
		if (!IS_ERR(f)) {
			fput(f);
			v0 = 0;	/* already there (drive roots pre-created) */
		} else {
			v0 = (u32)PTR_ERR(f);
		}
		break;
	}

	case FS_CCCI_OP_CMPT_READ: {
		struct md1_cmpt_read cr;
		struct file *f;
		loff_t pos;
		u8 *buf = NULL;
		ssize_t got = 0;
		u32 ops = 0;
		int oflags = O_RDONLY;
		u32 ret0, ret1 = 0, fsize = 0, bread = 0;
		u32 pk0[2];

		if (num < 2 || par[1].len < sizeof(cr) ||
		    md1_fs_mkpath(par[0].p, par[0].len, path,
				  sizeof(path))) {
			ret0 = 0;
			ret1 = (u32)-19;
			goto cmpt_reply;
		}
		memcpy(&cr, par[1].p, sizeof(cr));

		if (cr.openflag & 0x10000)
			oflags = O_RDWR | O_CREAT;
		if (cr.openflag & 0x20000)
			oflags = O_RDWR | O_CREAT | O_TRUNC;

		f = filp_open(path, oflags, 0660);
		if (IS_ERR(f)) {
			ret0 = 0;
			ret1 = (u32)PTR_ERR(f);
			goto cmpt_reply;
		}
		ops |= 0x1; /* OPEN */

		fsize = i_size_read(file_inode(f));
		ops |= 0x2; /* GETFILESIZE */

		if (cr.from == 2)
			pos = fsize + cr.offset;
		else
			pos = cr.offset;
		ops |= 0x4; /* SEEK */

		if ((cr.op & 0x8) && cr.length) {
			u32 want = cr.length;

			if (want > MD1_FS_MAX_DATA)
				want = MD1_FS_MAX_DATA;
			buf = kmalloc(want, GFP_ATOMIC);
			if (buf) {
				got = kernel_read(f, buf, want, &pos);
				if (got < 0) {
					ret0 = ops;
					ret1 = (u32)got;
					got = 0;
					fput(f);
					goto cmpt_reply;
				}
				bread = got;
			}
			ops |= 0x8; /* READ */
		}

		fput(f);
		ops |= 0x10; /* CLOSE */
		ret0 = ops;
		pr_info("md1_cldma: cmpt %s op=%x off=%u from=%u len=%u fs=%u br=%zd\n",
			path, cr.op, cr.offset, cr.from, cr.length, fsize, got);
		/* fallthrough to reply */

cmpt_reply:
		pk0[0] = ret0;
		pk0[1] = ret1;
		pk[0] = pk0;
		lens[0] = 8;
		pk[1] = &fsize;
		lens[1] = 4;
		pk[2] = &bread;
		lens[2] = 4;
		pk[3] = buf;
		lens[3] = (buf && got > 0) ? got : 0;
		md1_fs_send(c, skb, op, 4, pk, lens);
		kfree(buf);
		goto out;
	}

	case FS_CCCI_OP_COPY: {
		char spath[192], dpath[192];
		struct file *sf, *df;
		u8 *buf;
		loff_t spos = 0, dpos = 0;
		ssize_t n;
		u32 flag = 1;

		if (num < 2 ||
		    md1_fs_mkpath(par[0].p, par[0].len, spath, sizeof(spath)) ||
		    md1_fs_mkpath(par[1].p, par[1].len, dpath, sizeof(dpath))) {
			v0 = (u32)-19;
			break;
		}
		if (num >= 3 && par[2].len >= 4)
			memcpy(&flag, par[2].p, 4);

		/* The modem has been seen to pass (backup, working) in
		 * either order; use whichever side exists as the source. */
		sf = filp_open(spath, O_RDONLY, 0);
		if (IS_ERR(sf)) {
			char t[192];
			struct file *f2;

			f2 = filp_open(dpath, O_RDONLY, 0);
			if (IS_ERR(f2)) {
				v0 = (u32)-9;
				break;
			}
			fput(f2);
			memcpy(t, spath, sizeof(t));
			memcpy(spath, dpath, sizeof(spath));
			memcpy(dpath, t, sizeof(dpath));
			sf = filp_open(spath, O_RDONLY, 0);
			if (IS_ERR(sf)) {
				v0 = (u32)-9;
				break;
			}
		}
		df = filp_open(dpath,
			       O_WRONLY | O_CREAT |
			       (flag ? O_TRUNC : O_EXCL), 0660);
		if (IS_ERR(df)) {
			fput(sf);
			v0 = (u32)-9;
			break;
		}
		buf = kmalloc(4096, GFP_KERNEL);
		if (!buf) {
			fput(df);
			fput(sf);
			v0 = (u32)-12;
			break;
		}
		while ((n = kernel_read(sf, buf, 4096, &spos)) > 0) {
			ssize_t w = kernel_write(df, buf, n, &dpos);

			if (w != n) {
				v0 = (u32)-5;
				break;
			}
		}
		if (n < 0)
			v0 = (u32)-5;
		kfree(buf);
		fput(df);
		fput(sf);
		pr_info("md1_cldma: fs copy %s -> %s ret=%d\n",
			spath, dpath, (int)v0);
		break;
	}

	case 0x101c: /* FS_CCCI_OP_SETDISKFLAG: stock acks without data */
		v0 = 0;
		break;

	case FS_CCCI_OP_CLOSEALL:
		mutex_lock(&md1_fs_lock);
		for (i = 0; i < MD1_FS_MAX_FILES; i++) {
			if (md1_fs_tab[i]) {
				fput(md1_fs_tab[i]);
				md1_fs_tab[i] = NULL;
			}
		}
		mutex_unlock(&md1_fs_lock);
		v0 = 0;
		break;

	default:
		v0 = (u32)-18;
		break;
	}

	pk[0] = &v0;
	lens[0] = 4;
	md1_fs_send(c, skb, op, 1, pk, lens);
out:
	dev_kfree_skb(skb);
}

/* Values of MD1_SIM1_HOT_PLUG_EINT@0 from the stock DTS, indexed by the
 * SIM_HOT_PLUG_EINT_* type the modem asks for. */
static const u32 md1_eint_attr[7] = {
	0,   /* EINT_NUMBER: interrupts[0] */
	100000, /* DEBOUNCETIME: stock reads debounce[1] = 0x186a0 */
	0,   /* POLARITY: IRQ_TYPE_LEVEL_LOW -> 0 */
	0,   /* SENSITIVITY: -> 0 */
	0,   /* SOCKETTYPE */
	0,   /* DEDICATEDEN */
	1,   /* SRCPIN */
};

/* --- RPC replies ------------------------------------------------------ */

#define MD1_RPC_RESP_ID		0xFFFF0000u
#define MD1_FS_NO_OP		(-1)
#define MD1_FS_PARAM_ERROR	(-2)
#define MD1_FS_FUNC_FAIL	(-5)

#define MD1_RPC_REQ_GPIO_PIN	0x01
#define MD1_RPC_REQ_GPIO_VALUE	0x02
#define MD1_RPC_REQ_ADC_PIN	0x10
#define MD1_RPC_REQ_ADC_VALUE	0x20

/* Stock answers for the M5 Note.  The vendor DTS rf_clock_buffer node has
 * clkbuf-config <2 0 1 1> and driving-current <2 2 2 2>; the clk-buf driver
 * reports swctrl {1,0,1,1} while the modem is on (flight mode off). */
#define MD1_CLKBUF_COUNT	4
static const u8 md1_clkbuf_status[MD1_CLKBUF_COUNT] = { 2, 0, 1, 1 };
static const u8 md1_clkbuf_swctrl[MD1_CLKBUF_COUNT] = { 1, 0, 1, 1 };
static const u16 md1_clkbuf_driving[MD1_CLKBUF_COUNT] = { 2, 2, 2, 2 };

struct md1_rpc_clkbuf_result {
	u16 count;
	u8 status[MD1_CLKBUF_COUNT];
	u8 swctrl[MD1_CLKBUF_COUNT];
	u16 driving[MD1_CLKBUF_COUNT];
} __packed;

#define MD1_GPIO_MAX		3
#define MD1_GPIO_MAX_V2		10
#define MD1_GPIO_NAME_LEN	34
#define MD1_ADC_NAME_LEN	33

struct md1_rpc_gpio_adc_in {
	u8 req_mask;
	u8 valid_mask;
	char gpio_name[MD1_GPIO_MAX][MD1_GPIO_NAME_LEN];
	u32 gpio_num[MD1_GPIO_MAX];
	char adc_name[MD1_ADC_NAME_LEN];
	u32 adc_num;
	u32 adc_count;
} __packed;

struct md1_rpc_gpio_adc_out {
	u32 gpio_num[MD1_GPIO_MAX];
	u32 gpio_val[MD1_GPIO_MAX];
	u32 adc_num;
	u32 adc_sum;
} __packed;

struct md1_rpc_gpio_adc_in_v2 {
	u16 req_mask;
	u16 valid_mask;
	char gpio_name[MD1_GPIO_MAX_V2][MD1_GPIO_NAME_LEN];
	u32 gpio_num[MD1_GPIO_MAX_V2];
	char adc_name[MD1_ADC_NAME_LEN];
	u32 adc_num;
	u32 adc_count;
} __packed;

struct md1_rpc_gpio_adc_out_v2 {
	u32 gpio_num[MD1_GPIO_MAX_V2];
	u32 gpio_val[MD1_GPIO_MAX_V2];
	u32 adc_num;
	u32 adc_sum;
} __packed;

/* SPM_BSI_EN_SR: stock clk_buf_save_afc_val() stores the modem's AFC DAC
 * here when the clock buffers are driven by the RF (VCTCXO) domain. */
#define MD1_SPM_BSI_EN_SR	0x10006414

static void md1_rpc_save_afc(u32 afc)
{
	void __iomem *bsi = ioremap(MD1_SPM_BSI_EN_SR, 4);

	if (!bsi)
		return;
	writel(afc, bsi);
	pr_info("md1_cldma: clkbuf afc=0x%x bsi=0x%x\n", afc, readl(bsi));
	iounmap(bsi);
}

/* SPM_MDBSI_CON: stock clk_buf_set_by_flightmode(false) programs the
 * modem-on state {1,0,1,1} into bits 0..2 (buffers 2..4); flight mode
 * uses {1,0,1,0}. */
#define MD1_SPM_MDBSI_CON	0x10006404

static void md1_clkbuf_set(bool modem_on)
{
	void __iomem *spm = ioremap(MD1_SPM_MDBSI_CON & ~0xfff, 0x1000);
	u32 old, v;

	if (!spm)
		return;
	old = readl(spm + (MD1_SPM_MDBSI_CON & 0xfff));
	v = old & ~0x7u;
	if (modem_on) {
		v |= (u32)md1_clkbuf_swctrl[1] << 0;
		v |= (u32)md1_clkbuf_swctrl[2] << 1;
		v |= (u32)md1_clkbuf_swctrl[3] << 2;
	} else {
		/* clk_buf_swctrl: {1,0,1,0} */
		v |= 1u << 1;
	}
	if (v != old)
		writel(v, spm + (MD1_SPM_MDBSI_CON & 0xfff));
	pr_info("md1_cldma: mdbsi_con 0x%x -> 0x%x (%s)\n", old, v,
		modem_on ? "modem on" : "flight");
	iounmap(spm);
}

static void md1_rpc_clkbuf_on(void)
{
	md1_clkbuf_set(true);
}

/* Stock gpio_usage_mapping node: 1ST_PIN=62, 2ND_PIN=61.  Those vendor
 * numbers are what the modem expects to see in the replies. */
static const u32 md1_band_gpio_num[2] = { 0x3e, 0x3d };

static int md1_rpc_band_index(const char *name, size_t max)
{
	static const char * const names[2] = {
		"GPIO_FDD_Band_Support_Detection_1",
		"GPIO_FDD_Band_Support_Detection_2",
	};
	size_t len = strnlen(name, max);
	int i;

	if (!len)
		return -1;
	for (i = 0; i < 2; i++)
		if (!strncmp(name, names[i], len))
			return i;
	return -1;
}

static int md1_rpc_num_index(u32 num)
{
	int i;

	for (i = 0; i < 2; i++)
		if (num == md1_band_gpio_num[i])
			return i;
	return -1;
}

/* Direct read of the GPIO block (0x10005000) for the band straps.  The
 * stock __gpio_get_value() only reads the DI bit, but request() has also
 * put the pin into GPIO mode and input direction, so do the same here. */
#define MD1_GPIO_BASE		0x10005000
#define MD1_GPIO_DIR(bank)	(0x000 + 0x10 * (bank))
#define MD1_GPIO_DIN(bank)	(0x200 + 0x10 * (bank))
#define MD1_GPIO_MODE(pin)	(0x300 + 0x10 * ((pin) / 10))

static int md1_rpc_band_gpio(int idx)
{
	static const unsigned int pins[2] = { 62, 61 };
	unsigned int pin, within, shift, bank, bit;
	void __iomem *g;
	u32 v;
	int ret;

	if (idx < 0 || idx >= 2)
		return -1;
	pin = pins[idx];
	bank = pin / 32;
	bit = pin % 32;
	within = pin % 10;
	shift = within < 5 ? within * 3 : 16 + (within - 5) * 3;

	g = ioremap(MD1_GPIO_BASE, 0x1000);
	if (!g)
		return -1;

	/* mode 0 = GPIO function */
	v = readl(g + MD1_GPIO_MODE(pin));
	v &= ~(0x7u << shift);
	writel(v, g + MD1_GPIO_MODE(pin));
	/* direction 0 = input */
	writel(readl(g + MD1_GPIO_DIR(bank)) & ~BIT(bit),
	       g + MD1_GPIO_DIR(bank));

	ret = !!(readl(g + MD1_GPIO_DIN(bank)) & BIT(bit));
	iounmap(g);
	return ret;
}

static int md1_rpc_adc_info(const char *name, size_t max)
{
	size_t len = strnlen(name, max);
	static const char want[] = "ADC_FDD_Rf_Params_Dynamic_Custom";

	if (len && len <= strlen(want) &&
	    !strncasecmp(name, want, len) && len == strlen(want))
		return 12;	/* adc_fdd_rf_params_dynamic_custom_ch */

	return -1;
}

static void md1_rpc_fill_band(struct md1_cldma *c, u8 req, u8 valid,
			      const char *names, size_t stride, int max,
			      const u32 *in_num, u32 *out_num, u32 *out_val)
{
	int i;

	for (i = 0; i < max; i++) {
		int idx;

		if (!(valid & (1 << i)))
			continue;
		if (req & MD1_RPC_REQ_GPIO_PIN) {
			idx = md1_rpc_band_index(names + (size_t)i * stride,
						 stride);
			if (idx < 0)
				continue;
			out_num[i] = md1_band_gpio_num[idx];
		} else if (req & MD1_RPC_REQ_GPIO_VALUE) {
			idx = md1_rpc_num_index(in_num[i]);
			if (idx < 0)
				continue;
		} else {
			continue;
		}
		if (req & MD1_RPC_REQ_GPIO_VALUE) {
			int v = md1_rpc_band_gpio(idx);

			if (v >= 0)
				out_val[i] = v;
		}
	}
}

static void md1_rpc_log_band(u8 valid, int max, const u32 *num,
			     const u32 *val)
{
	int i;

	for (i = 0; i < max; i++)
		if (valid & (1 << i))
			pr_info("md1_cldma: band pin[%d] num=0x%x val=0x%x\n",
				i, num[i], val[i]);
}

struct md1_rpc_pack {
	u32 len;
	const void *data;
};

static void md1_rpc_send(struct md1_cldma *c, const struct md1_ccci_header *h,
			 u32 op_id, const struct md1_rpc_pack *packs, int n)
{
	size_t len = 16 + 4 + 4;
	struct sk_buff *out;
	u8 *o;
	int i;

	for (i = 0; i < n; i++)
		len += 4 + ALIGN(packs[i].len, 4);

	out = alloc_skb(len, GFP_ATOMIC);
	if (!out)
		return;
	o = skb_put(out, len);
	memset(o, 0, len);
	*(u32 *)(o + 0) = 0;
	*(u32 *)(o + 4) = len;
	*(u32 *)(o + 8) = md1_chword(c, CCCI_CH_RPC_TX);
	*(u32 *)(o + 12) = h->reserved;
	*(u32 *)(o + 16) = op_id | MD1_RPC_RESP_ID;
	*(u32 *)(o + 20) = n;
	o += 24;
	for (i = 0; i < n; i++) {
		*(u32 *)o = packs[i].len;
		o += 4;
		memcpy(o, packs[i].data, packs[i].len);
		o += ALIGN(packs[i].len, 4);
	}
	{
		int ret = md1_cldma_send_skb(1, out, 0);

		if (ret)
			pr_err("md1_cldma: rpc reply not sent: %d\n", ret);
	}
}

static void md1_rpc_dump_params(const u8 *p0, u32 l0, u32 n, u32 op)
{
	pr_info("md1_cldma: rpc req op=0x%x n=%u p0len=%u\n", op, n, l0);
	if (!p0 || op != 0x4009)
		return;

	if (l0 == sizeof(struct md1_rpc_gpio_adc_in)) {
		const struct md1_rpc_gpio_adc_in *in = (const void *)p0;
		int i;

		pr_info("md1_cldma: gpio_adc req=0x%x valid=0x%x adc='%.*s' cnt=%u\n",
			in->req_mask, in->valid_mask, MD1_ADC_NAME_LEN,
			in->adc_name, in->adc_count);
		for (i = 0; i < MD1_GPIO_MAX; i++)
			if (in->valid_mask & (1 << i))
				pr_info("md1_cldma: gpio[%d]='%.*s'\n", i,
					MD1_GPIO_NAME_LEN, in->gpio_name[i]);
	} else if (l0 == sizeof(struct md1_rpc_gpio_adc_in_v2)) {
		const struct md1_rpc_gpio_adc_in_v2 *in = (const void *)p0;
		int i;

		pr_info("md1_cldma: gpio_adc v2 req=0x%x valid=0x%x adc='%.*s' cnt=%u\n",
			in->req_mask, in->valid_mask, MD1_ADC_NAME_LEN,
			in->adc_name, in->adc_count);
		for (i = 0; i < MD1_GPIO_MAX_V2; i++)
			if (in->valid_mask & (1 << i))
				pr_info("md1_cldma: gpio[%d]='%.*s'\n", i,
					MD1_GPIO_NAME_LEN, in->gpio_name[i]);
	}
}

static void md1_rpc_reply(struct md1_cldma *c, struct sk_buff *skb)
{
	struct md1_ccci_header *h = (void *)skb->data;
	static const u32 sint = 0xFFFFFFFFu;
	u32 op_id = 0, para_num = 0, type = 0;
	u32 off, plen;
	const u8 *p0 = NULL;
	u32 l0 = 0;

	if (skb->len < 24) {
		pr_info("md1_cldma: rpc short pkt len=%u ch=%u\n", skb->len,
			h->channel);
		dev_kfree_skb(skb);
		return;
	}
	memcpy(&op_id, skb->data + 16, 4);
	memcpy(&para_num, skb->data + 20, 4);

	/* params: u32 len + data, 4-byte aligned; the last one is the type */
	off = 24;
	if (para_num && para_num <= 6) {
		u32 i;

		for (i = 0; i < para_num && off + 4 <= skb->len; i++) {
			memcpy(&plen, skb->data + off, 4);
			off += 4;
			if (i == 0) {
				p0 = skb->data + off;
				l0 = plen;
			}
			if (i == para_num - 1 && plen >= 4 && off + 4 <= skb->len)
				memcpy(&type, skb->data + off, 4);
			off += ALIGN(plen, 4);
			if (off > skb->len)
				break;
		}
	}

	md1_rpc_dump_params(p0, l0, para_num, op_id);

	switch (op_id) {
	case 0x4002:	/* GPIO number by name */
	case 0x4003: {	/* ADC channel by name */
		u32 ret = (u32)MD1_FS_FUNC_FAIL;
		struct md1_rpc_pack pk[2];

		if (p0 && l0) {
			if (op_id == 0x4002) {
				int idx = md1_rpc_band_index((const char *)p0, l0);

				if (idx >= 0)
					ret = md1_band_gpio_num[idx];
			} else {
				int ch = md1_rpc_adc_info((const char *)p0, l0);

				if (ch >= 0)
					ret = ch;
			}
		}
		pk[0] = (struct md1_rpc_pack){ 4, &ret };
		pk[1] = (struct md1_rpc_pack){ 4, &ret };
		md1_rpc_send(c, h, op_id, pk, 2);
		break;
	}
	case 0x4006:	/* GPIO value by number */
	case 0x4007: {	/* ADC value by channel */
		u32 val = sint;
		struct md1_rpc_pack pk[2];

		if (p0 && l0 >= 4) {
			u32 num;

			memcpy(&num, p0, 4);
			if (op_id == 0x4006) {
				int v = md1_rpc_band_gpio(md1_rpc_num_index(num));

				if (v >= 0)
					val = v;
			}
		}
		pk[0] = (struct md1_rpc_pack){ 4, &val };
		pk[1] = (struct md1_rpc_pack){ 4, &val };
		md1_rpc_send(c, h, op_id, pk, 2);
		break;
	}
	case 0x4005: {	/* EINT attribute */
		u32 val = sint, ret = sint;
		struct md1_rpc_pack pk[2];

		if (type < 7) {
			val = md1_eint_attr[type];
			ret = 0;
		}
		pk[0] = (struct md1_rpc_pack){ 4, &ret };
		pk[1] = (struct md1_rpc_pack){ 4, &val };
		md1_rpc_send(c, h, op_id, pk, 2);
		break;
	}
	case 0x4008: {	/* RF clock buffer */
		struct md1_rpc_clkbuf_result r;
		u32 count = 0, afc = 0, ret = 0;
		struct md1_rpc_pack pk[2];

		if (p0 && l0 >= 2)
			memcpy(&count, p0, 2);
		if (p0 && l0 >= 6)
			memcpy(&afc, p0 + 2, 4);

		memset(&r, 0, sizeof(r));
		if (count == MD1_CLKBUF_COUNT) {
			int i;

			r.count = MD1_CLKBUF_COUNT;
			for (i = 0; i < MD1_CLKBUF_COUNT; i++) {
				r.status[i] = md1_clkbuf_status[i];
				r.swctrl[i] = md1_clkbuf_swctrl[i];
				r.driving[i] = md1_clkbuf_driving[i];
			}
			md1_rpc_save_afc(afc);
			md1_rpc_clkbuf_on();
		} else {
			pr_err("md1_cldma: rpc 0x4008 wrong count %u\n", count);
			r.count = 0xFF;
		}
		pr_info("md1_cldma: rpc 0x4008 count=%u afc=0x%x\n", count, afc);
		pk[0] = (struct md1_rpc_pack){ 4, &ret };
		pk[1] = (struct md1_rpc_pack){ sizeof(r), &r };
		md1_rpc_send(c, h, op_id, pk, 2);
		break;
	}
	case 0x4009: {	/* GPIO / ADC */
		u32 ret = 0;
		struct md1_rpc_pack pk[2];

		if (l0 == sizeof(struct md1_rpc_gpio_adc_in)) {
			struct md1_rpc_gpio_adc_in in;
			struct md1_rpc_gpio_adc_out out;

			memcpy(&in, p0, sizeof(in));
			/* 0xF in every field is the stock "not found". */
			memset(&out, 0x0f, sizeof(out));
			md1_rpc_fill_band(c, in.req_mask, in.valid_mask,
					  &in.gpio_name[0][0],
					  MD1_GPIO_NAME_LEN, MD1_GPIO_MAX,
					  in.gpio_num, out.gpio_num,
					  out.gpio_val);
			if (in.req_mask & MD1_RPC_REQ_ADC_PIN) {
				int ch = md1_rpc_adc_info(in.adc_name,
							  sizeof(in.adc_name));

				if (ch >= 0)
					out.adc_num = ch;
			}
			md1_rpc_log_band(in.valid_mask, MD1_GPIO_MAX,
					 out.gpio_num, out.gpio_val);
			pk[0] = (struct md1_rpc_pack){ 4, &ret };
			pk[1] = (struct md1_rpc_pack){ sizeof(out), &out };
			md1_rpc_send(c, h, op_id, pk, 2);
		} else if (l0 == sizeof(struct md1_rpc_gpio_adc_in_v2)) {
			struct md1_rpc_gpio_adc_in_v2 in;
			struct md1_rpc_gpio_adc_out_v2 out;

			memcpy(&in, p0, sizeof(in));
			memset(&out, 0x0f, sizeof(out));
			md1_rpc_fill_band(c, in.req_mask, in.valid_mask,
					  &in.gpio_name[0][0],
					  MD1_GPIO_NAME_LEN,
					  MD1_GPIO_MAX_V2, in.gpio_num,
					  out.gpio_num, out.gpio_val);
			if (in.req_mask & MD1_RPC_REQ_ADC_PIN) {
				int ch = md1_rpc_adc_info(in.adc_name,
							  sizeof(in.adc_name));

				if (ch >= 0)
					out.adc_num = ch;
			}
			md1_rpc_log_band(in.valid_mask, MD1_GPIO_MAX_V2,
					 out.gpio_num, out.gpio_val);
			pk[0] = (struct md1_rpc_pack){ 4, &ret };
			pk[1] = (struct md1_rpc_pack){ sizeof(out), &out };
			md1_rpc_send(c, h, op_id, pk, 2);
		} else {
			u32 err = MD1_FS_PARAM_ERROR;

			pr_err("md1_cldma: rpc 0x4009 unknown size %u\n", l0);
			pk[0] = (struct md1_rpc_pack){ 4, &err };
			pk[1] = (struct md1_rpc_pack){ 4, &err };
			md1_rpc_send(c, h, op_id, pk, 2);
		}
		break;
	}
	case 0x400a: {	/* USIM2NFC: stock echoes lock_vsim1 */
		u32 ret = 0;
		u8 lock = 0;
		struct md1_rpc_pack pk[2];

		if (p0 && l0 >= 1)
			lock = p0[0];
		pr_info("md1_cldma: rpc 0x400a lock_vsim1=%u\n", lock);
		pk[0] = (struct md1_rpc_pack){ 4, &ret };
		pk[1] = (struct md1_rpc_pack){ 1, &lock };
		md1_rpc_send(c, h, op_id, pk, 2);
		break;
	}
	case 0x400b: {	/* DSP EMI MPU setting: success, request=0 */
		u32 ret = 0, req = 0;
		struct md1_rpc_pack pk[2];

		pk[0] = (struct md1_rpc_pack){ 4, &ret };
		pk[1] = (struct md1_rpc_pack){ 4, &req };
		md1_rpc_send(c, h, op_id, pk, 2);
		break;
	}
	default: {	/* like stock: one pack with FS_NO_OP */
		u32 ret = MD1_FS_NO_OP;
		struct md1_rpc_pack pk[1] = { { 4, &ret } };

		pr_info("md1_cldma: rpc op=0x%x not supported\n", op_id);
		md1_rpc_send(c, h, op_id, pk, 1);
		break;
	}
	}
	dev_kfree_skb(skb);
}

static void md1_q1_print_raw(struct md1_cldma *c, struct sk_buff *skb);

static void md1_q1_demux_cb(struct sk_buff *skb, void *priv)
{
	struct md1_cldma *c = priv;
	struct md1_ccci_header *h = (void *)skb->data;

	if (skb->len < sizeof(*h)) {
		pr_info("md1_cldma: q1 short pkt len=%u\n", skb->len);
		dev_kfree_skb(skb);
		return;
	}
	if (h->channel == CCCI_CH_UART2_RX && c->q1_cb) {
		c->q1_cb(skb, c->q1_priv);
		return;
	}
	if (h->channel == CCCI_CH_UART1_RX) {
		md1_q1_print_raw(c, skb);
		dev_kfree_skb(skb);
		return;
	}
	if (h->channel == CCCI_CH_RPC_RX) {
		md1_rpc_reply(c, skb);
		return;
	}
	if (h->channel == CCCI_CH_IPC_RX) {
		pr_info_ratelimited("md1_cldma: q1 IPC task=0x%x len=%u\n",
				    h->reserved, skb->len);
		dev_kfree_skb(skb);
		return;
	}
	if (h->channel == CCCI_CH_FS_RX) {
		md1_fs_rx(c, skb);
		return;
	}
	{
		u32 *w = (void *)skb->data;
		int n = min_t(int, skb->len, 64) / 4;
		int i;

		pr_info("md1_cldma: q1 unhandled ch=%u len=%u:", h->channel,
			skb->len);
		for (i = 0; i < n; i++)
			pr_cont(" %08x", w[i]);
		pr_cont("\n");
	}
	dev_kfree_skb(skb);
}

static unsigned int md1_q2_seen;

static void md1_q2_debug_cb(struct sk_buff *skb, void *priv)
{
	unsigned long flags;

	if (md1_q2_capture && md1_q2_buf) {
		spin_lock_irqsave(&md1_q2_lock, flags);
		if (skb->len <= MD1_Q2_BUF_SIZE - md1_q2_len) {
			memcpy(md1_q2_buf + md1_q2_len, skb->data, skb->len);
			md1_q2_len += skb->len;
		}
		spin_unlock_irqrestore(&md1_q2_lock, flags);
	}
	if (md1_q2_seen < 12) {
		u32 *w = (u32 *)skb->data;
		int n = min_t(int, skb->len, 96) / 4;
		int i;

		pr_info("md1_cldma: q2 pkt %u len=%u:", md1_q2_seen, skb->len);
		for (i = 0; i < n; i++)
			pr_cont(" %08x", w[i]);
		pr_cont("\n");
	}
	md1_q2_seen++;
	dev_kfree_skb(skb);
}

struct md1_splm_hdr {
	u8 magic;	/* 0x59 */
	u8 zero1;
	u16 len;	/* payload length */
	u8 zero2[5];
	u8 msgid;
	u8 token;
	u8 checksum;
} __packed;

static int md1_splm_send(struct md1_cldma *c, u8 msgid, const void *pay,
			 size_t plen)
{
	struct md1_ccci_header *h;
	struct sk_buff *skb;
	struct md1_splm_hdr *sp;
	u8 *p;
	u32 chw;
	size_t total = 16 + sizeof(*sp) + plen;
	u8 token = ++md1_splm_token;
	u8 sum;

	if (plen > 0xffff)
		return -EINVAL;
	skb = alloc_skb(total, GFP_ATOMIC);
	if (!skb)
		return -ENOMEM;
	h = skb_put(skb, 16);
	memset(h, 0, 16);
	h->data[0] = 0;
	h->data[1] = total;
	chw = md1_chword(c, CCCI_CH_UART1_TX);
	h->channel = chw & 0xffff;
	h->seq_num = (chw >> 16) & 0x7fff;
	h->assert_bit = (chw >> 31) & 1;
	h->reserved = 0;
	sp = skb_put(skb, sizeof(*sp));
	memset(sp, 0, sizeof(*sp));
	sp->magic = 0x59;
	sp->len = plen;
	sp->msgid = msgid;
	sp->token = token;
	sum = (u8)plen ^ (u8)(plen >> 8) ^ msgid ^ token ^ 0x59;
	sp->checksum = sum;
	p = skb_put(skb, plen);
	if (plen && pay)
		memcpy(p, pay, plen);
	pr_info("md1_cldma: splm tx msg=0x%x len=%zu token=%u\n",
		msgid, plen, token);
	return md1_cldma_send_skb(1, skb, HZ);
}

static void md1_mdlog_work_fn(struct work_struct *work)
{
	struct md1_cldma *c = md1_cldma_ctrl;
	u32 v;

	if (!c || !md1_mdlog_mode)
		return;
	msleep(200);
	v = 3;
	md1_splm_send(c, 0x0e, NULL, 0);	/* QUERY_MD_VERSION */
	msleep(100);
	md1_splm_send(c, 0x05, &v, 4);	/* RESET_SPLM_STATE */
	msleep(100);
	v = 0;
	md1_splm_send(c, 0x0f, &v, 4);	/* SAVE_LOCATION */
	msleep(100);
	v = md1_mdlog_mode - 1;		/* mode index for IS_READY */
	if (md1_mdlog_mode >= 3)
		md1_splm_send(c, 0x09, &v, 4);	/* AP_LOGGING_IS_READY_V2 */
	else
		md1_splm_send(c, 0x00, &v, 4);	/* AP_LOGGING_IS_READY */
}

static void md1_q1_print_raw(struct md1_cldma *c, struct sk_buff *skb)
{
	u32 *w = (void *)skb->data;
	int n = min_t(int, skb->len, 160) / 4;
	int i;

	pr_info("md1_cldma: q1 ch6 sp len=%u:", skb->len);
	for (i = 0; i < n; i++)
		pr_cont(" %08x", w[i]);
	pr_cont("\n");
}

static void md1_rx_log_cb(struct sk_buff *skb, void *priv)
{
	struct md1_ccci_header *h = (void *)skb->data;

	if (skb->len >= sizeof(*h))
		pr_debug_ratelimited("md1_cldma: rx drop ch=%u seq=%u len=%u\n",
				     h->channel, h->seq_num, skb->len);
	else
		pr_debug_ratelimited("md1_cldma: rx drop short len=%u\n", skb->len);
	dev_kfree_skb(skb);
}

static void md1_md_ex_request(struct md1_cldma *c)
{
	struct md1_ccci_header *h;
	struct sk_buff *skb;
	u32 chw;

	skb = alloc_skb(sizeof(*h), GFP_ATOMIC);
	if (!skb)
		return;
	h = skb_put(skb, sizeof(*h));
	memset(h, 0, sizeof(*h));
	h->data[0] = 0xffffffff; /* CCCI_MAGIC_NUM */
	h->data[1] = 0x4;	 /* MD_EX */
	chw = md1_chword(c, 1);	 /* CCCI_CONTROL_TX */
	h->channel = chw & 0xffff;
	h->seq_num = (chw >> 16) & 0x7fff;
	h->assert_bit = 1;
	h->reserved = 0x45584350; /* MD_EX_CHK_ID */
	pr_info("md1_cldma: request MD exception record\n");
	md1_cldma_send_skb(0, skb, 0);
}

#define CCCI_SYSTEM_RX_CH	2
#define CCCI_SYSTEM_TX_CH	3
#define CCCI_MAGIC_NUM		0xffffffffu
#define MD_GET_BATTERY_INFO	0x105

static int md1_battery_mv(void)
{
	struct power_supply *psy;
	union power_supply_propval val = { };
	int mv = 3800;

	psy = power_supply_get_by_name("mt6351-battery");
	if (psy) {
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					       &val) && val.intval > 0)
			mv = val.intval / 1000;
		power_supply_put(psy);
	}
	return mv;
}

static void md1_ctrl_sys_msg(struct md1_cldma *c, const struct md1_ccci_header *h)
{
	if (h->channel == CCCI_SYSTEM_RX_CH &&
	    h->data[1] == MD_GET_BATTERY_INFO) {
		struct md1_ccci_header *rh;
		struct sk_buff *rskb;
		u32 chw;
		int mv;

		mv = md1_battery_mv();
		rskb = alloc_skb(sizeof(*rh), GFP_ATOMIC);
		if (!rskb)
			return;
		rh = skb_put(rskb, sizeof(*rh));
		memset(rh, 0, sizeof(*rh));
		rh->data[0] = CCCI_MAGIC_NUM;
		rh->data[1] = MD_GET_BATTERY_INFO;
		chw = md1_chword(c, CCCI_SYSTEM_TX_CH);
		rh->channel = chw & 0xffff;
		rh->seq_num = (chw >> 16) & 0x7fff;
		rh->assert_bit = (chw >> 31) & 1;
		rh->reserved = (u32)mv;
		pr_info("md1_cldma: sys MD_GET_BATTERY_INFO -> %d mV\n", mv);
		md1_cldma_send_skb(0, rskb, 0);
	}
}

static void md1_ctrl_debug_cb(struct sk_buff *skb, void *priv)
{
	struct md1_cldma *c = priv;
	u32 *w = (void *)skb->data;
	int n = min_t(int, skb->len, 128);
	int i;

	if (skb->len >= sizeof(struct md1_ccci_header))
		md1_ctrl_sys_msg(c, (const struct md1_ccci_header *)skb->data);

	pr_info("md1_cldma: CTRL rx %d bytes:", skb->len);
	for (i = 0; i < n / 4; i++) {
		if (i && !(i % 8))
			pr_cont("\n md1_cldma:  ");
		pr_cont(" %08x", w[i]);
	}
	pr_cont("\n");

	if (skb->len >= 16 && w[1] == 0x4 && w[3] == 0x45584350)
		md1_md_ex_request(c);
	if (skb->len >= 16 && w[1] == 0x6 && w[3] == 0x45524543) {
		int n = min_t(int, skb->len, 512);
		int i;

		pr_info("md1_cldma: MD exception record (%d bytes):\n", skb->len);
		for (i = 0; i < n; i += 4) {
			if (!(i % 32))
				pr_cont("\n md1_cldma:  %04x:", i);
			pr_cont(" %08x", w[i / 4]);
		}
		pr_cont("\n");
	}

	if (skb->len >= 88 && w[0] == 0xffffffff && w[1] == 0 &&
	    w[3] == 0x5555ffff) {
		c->q_len = min_t(int, skb->len, (int)sizeof(c->q_raw));
		memcpy(c->q_raw, skb->data, c->q_len);
		memcpy(c->q_features, (u8 *)skb->data + 20,
		       sizeof(c->q_features));
		c->have_query = true;
		md1_send_runtime_data(c, c->q_features);
	}
	if (skb->len == sizeof(struct md1_ccci_header) &&
	    w[0] == 0xffffffff && w[1] == 0 &&
	    ((struct md1_ccci_header *)skb->data)->reserved == 0 &&
	    md1_mdlog_mode)
		schedule_delayed_work(&md1_mdlog_work, HZ / 2);

	dev_kfree_skb(skb);
}

static void md1_tx_work(struct work_struct *work)
{
	struct md1_cldma *c = to_cldma_from_work(work, true);
	int i;

	if (READ_ONCE(c->exception))
		return;
	for (i = 0; i < CLDMA_QUEUE_NUM; i++)
		md1_tx_collect(c, &c->tx[i], i);
}

static void md1_rx_work(struct work_struct *work)
{
	struct md1_cldma *c = to_cldma_from_work(work, false);
	int i;

	if (READ_ONCE(c->exception))
		return;
	for (i = 0; i < CLDMA_QUEUE_NUM; i++)
		md1_rx_refill(c, &c->rx[i], i);
}

/* The CCIF IRQ is level-low: acking RCHNUM is mandatory, otherwise the
 * line stays asserted and the CPU lives in an interrupt storm (this is
 * what likely wedged the device during the last MD_EX). */
static void md1_ccif_send(struct md1_cldma *c, unsigned int ch)
{
	void __iomem *ap = c->win[W_AP_CCIF];

	writel(1u << (ch & 0x1f), ap + APCCIF_BUSY);
	writel(ch & 0x1f, ap + APCCIF_TCHNUM);
}

static void md1_cldma_hw_stop_irq(struct md1_cldma *c)
{
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];

	/* Mask CLDMA interrupts and stop both DMA directions immediately.
	 * The modem resets its rings during the exception flow; leaving
	 * the AP side DMA running wedges the interconnect. */
	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, ao + CLDMA_AP_L2RIMSR0);
	writel(0x7f, pdn + CLDMA_AP_UL_STOP_CMD);
	writel(0x7f, pdn + CLDMA_AP_SO_STOP_CMD);
	readl(pdn + CLDMA_AP_UL_STOP_CMD);
	readl(pdn + CLDMA_AP_SO_STOP_CMD);
}

static void md1_cldma_dump_exception(struct md1_cldma *c)
{
	u8 *sm = c->smem;
	u32 core_num, i;

	if (!sm) {
		pr_emerg("md1_cldma: MD exception (smem not mapped)\n");
		return;
	}

	core_num = *(u32 *)(sm + 0x800);
	pr_emerg("md1_cldma: MD exception record core_num=%u\n", core_num);
	for (i = 0; i < 8; i++) {
		u8 *mr = sm + 0x804 + i * 16;
		u32 off = *(u32 *)mr;
		u8 is_off = mr[4];
		char *name = (char *)(mr + 5);
		u8 *pl;
		u32 ex_type;

		if (!is_off)
			continue;
		if (!off || off > 0x10000 - 0x400) {
			pr_emerg("md1_cldma:  offender[%u] core=%.11s bad off=0x%x\n",
				 i, name, off);
			continue;
		}
		pl = sm + 0x800 + off;
		ex_type = pl[4];
		pr_emerg("md1_cldma:  offender[%u] core=%.11s off=0x%x sw=%.32s\n",
			 i, name, off, pl + 8);
		pr_emerg("md1_cldma:   ex_type=%u nvram=%u serial=%u lr=0x%x sp=0x%x\n",
			 ex_type, pl[5], *(u16 *)(pl + 6), *(u32 *)(pl + 280),
			 *(u32 *)(pl + 140));
		pr_emerg("md1_cldma:   stack=%08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
			 *(u32 *)(pl + 144), *(u32 *)(pl + 148),
			 *(u32 *)(pl + 152), *(u32 *)(pl + 156),
			 *(u32 *)(pl + 160), *(u32 *)(pl + 164),
			 *(u32 *)(pl + 168), *(u32 *)(pl + 172),
			 *(u32 *)(pl + 176), *(u32 *)(pl + 180));
		if (ex_type >= 16 && ex_type <= 18) {
			pr_emerg("md1_cldma:   filepath=%.200s\n", pl + 320);
			pr_emerg("md1_cldma:   assert=%.63s:%u params=%u,%u,%u\n",
				 pl + 576, *(u32 *)(pl + 640),
				 *(u32 *)(pl + 644), *(u32 *)(pl + 648),
				 *(u32 *)(pl + 652));
		} else {
			pr_emerg("md1_cldma:   code=%08x %08x %08x\n",
				 *(u32 *)(pl + 320), *(u32 *)(pl + 324),
				 *(u32 *)(pl + 328));
		}
	}
}

static irqreturn_t md1_ccif_isr(int irq, void *data)
{
	struct md1_cldma *c = data;
	u32 ch = readl(c->win[W_AP_CCIF] + APCCIF_RCHNUM);

	writel(ch, c->win[W_AP_CCIF] + APCCIF_ACK);
	pr_info_ratelimited("md1_cldma: ccif irq ch=0x%x acked\n", ch);

	/* MD exception flow: the modem waits for these handshake acks,
	 * otherwise it keeps re-raising the level IRQ. */
	if (ch & (1 << 1)) {	/* D2H_EXCEPTION_INIT */
		/* The modem resets its CLDMA rings during the exception
		 * flow; touching them from the AP afterwards wedges the
		 * bus, so stop all ring work until the next power-on. */
		WRITE_ONCE(c->exception, true);
		md1_cldma_hw_stop_irq(c);
		md1_ccif_send(c, 1);	/* H2D_EXCEPTION_ACK */
		if (c->crash) {
			memcpy_toio(c->crash, "MD1CRSH2", 8);
			memcpy_toio(c->crash + 0x1000, c->smem, 0x2000);
			dsb(sy);
		}
		pr_emerg("md1_cldma: MD1 exception (AP kept alive; use sysfs recover)\n");
		md1_cldma_dump_exception(c);
	}
	if (ch & (1 << 3))	/* D2H_EXCEPTION_CLEARQ_DONE */
		md1_ccif_send(c, 2);	/* H2D_EXCEPTION_CLEARQ_ACK */
	if (ch & (1 << 6)) {	/* AP_MD_SEQ_ERROR */
		if (c->smem)
			pr_err("md1_cldma: MD seq error, smem[0x34]=0x%x\n",
			       *(u32 *)((u8 *)c->smem + 0x34));
		else
			pr_err("md1_cldma: MD seq error (smem not mapped)\n");
	}
	return IRQ_HANDLED;
}

static irqreturn_t md1_md_wdt_isr(int irq, void *data)
{
	pr_err("md1_cldma: MD WDT IRQ\n");
	return IRQ_HANDLED;
}

static irqreturn_t md1_cldma_isr(int irq, void *data)
{
	struct md1_cldma *c = data;
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];
	u32 raw_tis, raw_ris, timr, rimr, tis, ris;
	unsigned int i;

	raw_tis = readl(pdn + CLDMA_AP_L2TISAR0);
	raw_ris = readl(pdn + CLDMA_AP_L2RISAR0);
	timr = readl(pdn + CLDMA_AP_L2TIMR0);
	rimr = readl(ao + CLDMA_AP_L2RIMR0);
	tis = raw_tis & ~timr;
	ris = raw_ris & ~rimr;

	if (unlikely((raw_tis | raw_ris) & CLDMA_INT_ERROR))
		pr_info_ratelimited("md1_cldma: CLDMA error T=%08x R=%08x L3T=%08x L3R=%08x\n",
				    raw_tis, raw_ris,
				    readl(pdn + CLDMA_AP_L3TISAR0),
				    readl(pdn + CLDMA_AP_L3RISAR0));

	if (!tis && !ris)
		return IRQ_NONE;

	if (tis)
		writel(tis, pdn + CLDMA_AP_L2TISAR0);
	if (ris)
		writel(ris, pdn + CLDMA_AP_L2RISAR0);
	/* Errors are masked, but clear the latched bits too (stock acks
	 * them because it leaves error interrupts enabled). */
	if (raw_tis & CLDMA_INT_ERROR)
		writel(raw_tis & CLDMA_INT_ERROR, pdn + CLDMA_AP_L2TISAR0);
	if (raw_ris & CLDMA_INT_ERROR)
		writel(raw_ris & CLDMA_INT_ERROR, pdn + CLDMA_AP_L2RISAR0);
	if (ris & CLDMA_INT_DONE)
		writel(readl(pdn + CLDMA_AP_CLDMA_IP_BUSY),
		       pdn + CLDMA_AP_CLDMA_IP_BUSY);

	/* Mask the queue that just completed before waking the worker.  It
	 * is reopened after the ring has been collected/rearmed. */
	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		if (tis & BIT(i))
			writel(BIT(i), pdn + CLDMA_AP_L2TIMSR0);
		if (ris & BIT(i))
			writel(BIT(i), ao + CLDMA_AP_L2RIMSR0);
	}

	if (tis & CLDMA_INT_DONE)
		queue_work(c->wq, &c->tx_work);
	if (ris & CLDMA_INT_DONE)
		queue_work(c->wq, &c->rx_work);

	return IRQ_HANDLED;
}

/* Full stock md1_pll_on(): enable MDPLL1 from the APMIXED side and
 * program the MD PLL software control window (md1_pll_on_1/2).
 * APMIXED is at 0x1000c000; 0x10209000 is the AP CCIF and must not be
 * touched here. */
static void md1_pll_on(struct md1_cldma *c)
{
	void __iomem *ap = ioremap(0x1000c000, 0x1000);
	void __iomem *clk = ioremap(MD_CLKSW_BASE, MD_CLKSW_LEN);
	void __iomem *top = ioremap(MDTOP_PLLMIXED_BASE, 4);
	u32 v;

	if (!ap)
		goto out;

	writel(0x2e8, ap + 0x2c8);

	/* md1_pll_on_1(): MD PLL into software mode, clock gate off. */
	if (clk) {
		v = readl(clk + 0x20);
		writel(v | (1 << 26), clk + 0x20);
	}
	if (top) {
		v = readl(top + 0x10);
		writel(v | (1 << 16), top + 0x10);
		v = readl(top + 0x14);
		writel(v | (1 << 16), top + 0x14);
	}

	v = readl(ap + 0x2c8);
	writel(v | 0x1, ap + 0x2c8);
	v = readl(ap + 0x0);
	writel(v | (1 << 1), ap + 0x0);
	udelay(200);
	v = readl(ap + 0x2c8);
	v &= ~0x1;
	v &= ~0x80;
	writel(v, ap + 0x2c8);

	/* md1_pll_on_2(): hand PLL control back to hardware. */
	if (top) {
		v = readl(top + 0x10);
		writel(v & ~(1 << 16), top + 0x10);
		v = readl(top + 0x14);
		writel(v & ~(1 << 16), top + 0x14);
	}
	if (clk) {
		v = readl(clk + 0x20);
		writel(v & ~(1 << 26), clk + 0x20);
	}

	v = readl(ap + 0x2c8);
	v &= ~(1 << 9);
	writel(v, ap + 0x2c8);

out:
	if (ap)
		iounmap(ap);
	if (clk)
		iounmap(clk);
	if (top)
		iounmap(top);
}

static int md1_cldma_start_locked(struct md1_cldma *c)
{
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];
	u32 mask;
	int i;

	if (c->started)
		return -EBUSY;

	/* Stock md_cd_power_on(): the MD1 source clock must be running
	 * before any MD-domain register (PLL/CLKSW) is touched.  When the
	 * modem rails were just power-cycled the AP bus hangs otherwise. */
	pr_info("md1_cldma: start: srcclkena\n");
	{
		void __iomem *infra = ioremap(0x10001000, 0x1000);

		if (infra) {
			u32 v = readl(infra + 0xf0c);

			v &= ~0xff;
			v |= 0x29;
			writel(v, infra + 0xf0c);
			iounmap(infra);
		}
	}

	pr_info("md1_cldma: start: md pll\n");
	md1_pll_on(c);

	pr_info("md1_cldma: start: cldma hw reset\n");
	md1_cldma_hw_reset();
	pr_info("md1_cldma: start: hw reset\n");
	md1_hw_reset(c);
	pr_info("md1_cldma: start: ccif init\n");
	md1_ccif_init(c);
	pr_info("md1_cldma: start: rings\n");
	mask = (1u << CLDMA_QUEUE_NUM) - 1;

	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		writel(c->tx[i].req[0].gpd_addr, pdn + TQSAR(i));
		/* MT6755 keeps the CLDMA AP side clock always on
		 * (ENABLE_CLDMA_AP_SIDE): the backup address register must
		 * point at the same TGPD or the modem never sees the ring. */
		writel(c->tx[i].req[0].gpd_addr, ao + TQSABAK(i));
		writel(c->rx[i].req[0].gpd_addr, ao + RQSAR(i));
	}
	wmb();
	writel(mask, pdn + CLDMA_AP_UL_START_CMD);
	readl(pdn + CLDMA_AP_UL_START_CMD); /* dummy read */
	writel(mask, pdn + CLDMA_AP_SO_START_CMD);
	readl(pdn + CLDMA_AP_SO_START_CMD);
	/* Mask everything and drop stale status, then unmask DONE for our
	 * six queues.  Error interrupts stay masked: we only log them, and
	 * an uncleared queue error otherwise keeps the level IRQ asserted
	 * and starves CPU0 (seen during SIM/RF init). */
	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, ao + CLDMA_AP_L2RIMSR0);
	writel(0xffffffff, pdn + CLDMA_AP_L2TISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L2RISAR0);
	writel(mask, pdn + CLDMA_AP_L2TIMCR0);
	writel(mask, ao + CLDMA_AP_L2RIMCR0);

	c->started = true;
	/* The runtime query is sent once, when the modem asks for it:
	 * sending it earlier makes the AP sequence counter advance on a
	 * packet the modem never receives (=> AP_MD_SEQ_ERROR at HS2). */
	return 0;
}

static void md1_cldma_stop_locked(struct md1_cldma *c)
{
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];
	u32 val;
	int i;

	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, ao + CLDMA_AP_L2RIMSR0);

	writel(0x7f, pdn + CLDMA_AP_UL_STOP_CMD);
	readl(pdn + CLDMA_AP_UL_STOP_CMD);
	for (i = 0; i < 100000; i++) {
		val = readl(pdn + CLDMA_AP_UL_STATUS);
		if (!val)
			break;
		udelay(1);
	}

	writel(0x7f, pdn + CLDMA_AP_SO_STOP_CMD);
	readl(pdn + CLDMA_AP_SO_STOP_CMD);
	for (i = 0; i < 100000; i++) {
		val = readl(ao + CLDMA_AP_SO_STATUS);
		if (!val)
			break;
		udelay(1);
	}

	/* Drop pending status/error bits and the IP-busy latch before the
	 * next start.  Without this a post-error recover can leave the RX
	 * engine stopped with L2RISAR0's queue-error bit stuck. */
	writel(0xffffffff, pdn + CLDMA_AP_L2TISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L2RISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L3TISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L3RISAR0);
	writel(readl(pdn + CLDMA_AP_CLDMA_IP_BUSY),
	       pdn + CLDMA_AP_CLDMA_IP_BUSY);
	c->started = false;
}

/*
 * MT6755 keeps the CLDMA AP uplink start/backup registers in the MD PDN
 * domain while the RX side lives in AO.  A suspend/resume cycle can clear
 * TQSAR while RX stays alive: the UL engine then never consumes TGPDs,
 * HWO remains set and every upload ends in -ETIMEDOUT/-EBUSY.  Restore the
 * uplink start points from the software rings and restart only UL.
 */
static int md1_cldma_restore_uplink_locked(struct md1_cldma *c,
					   const char *reason)
{
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];
	unsigned long flags;
	u32 mask = (1u << CLDMA_QUEUE_NUM) - 1;
	u32 old_start0, old_cur0, old_bak0, old_ul_status;
	bool lost = false;
	int i, q;

	if (!c->started)
		return -ENODEV;

	for (q = 0; q < CLDMA_QUEUE_NUM; q++) {
		if (!readl(pdn + TQSAR(q))) {
			lost = true;
			break;
		}
	}
	if (!lost)
		return 0;

	old_start0 = readl(pdn + TQSAR(0));
	old_cur0 = readl(pdn + CLDMA_AP_UL_CURRENT_ADDR_0);
	old_bak0 = readl(ao + TQCPBAK(0));
	old_ul_status = readl(pdn + CLDMA_AP_UL_STATUS);
	pr_info("md1_cldma: uplink context lost (%s): start0=%#x cur0=%#x bak0=%#x ul_status=%#x so_start0=%#x\n",
		reason, old_start0, old_cur0, old_bak0, old_ul_status,
		readl(ao + RQSAR(0)));

	/* Reclaim descriptors completed before the loss so waiters are
	 * released and HWO slots are not mistaken for pending work. */
	for (i = 0; i < CLDMA_QUEUE_NUM; i++)
		md1_tx_collect(c, &c->tx[i], i);

	/* Keep TX interrupts quiet while the engine is reprogrammed. */
	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, pdn + CLDMA_AP_L2TISAR0);
	writel(0, pdn + CLDMA_AP_HPQR);
	writel(0, pdn + CLDMA_AP_UL_CHECKSUM_EN);

	for (q = 0; q < CLDMA_QUEUE_NUM; q++) {
		struct md1_ring *ring = &c->tx[q];
		u32 addr = 0;
		u32 bak = readl(ao + TQCPBAK(q));

		spin_lock_irqsave(&ring->lock, flags);
		/* First pending HWO descriptor from the oldest slot.  If the
		 * ring is idle, point the engine at the next slot to fill.
		 * The AO backup is only used if it names an HWO descriptor of
		 * this ring; stale values must not redirect DMA. */
		for (i = 0; i < ring->nr; i++) {
			int idx = (ring->done_idx + i) % ring->nr;
			struct md1_gpd_tx *t = ring->req[idx].gpd;

			if (t && (t->flags & CLDMA_GPD_FLAG_HWO)) {
				addr = (u32)ring->req[idx].gpd_addr;
				break;
			}
		}
		if (!addr && bak) {
			for (i = 0; i < ring->nr; i++) {
				struct md1_gpd_tx *t = ring->req[i].gpd;

				if (t && (u32)ring->req[i].gpd_addr == bak &&
				    (t->flags & CLDMA_GPD_FLAG_HWO)) {
					addr = bak;
					break;
				}
			}
		}
		if (!addr)
			addr = (u32)ring->req[ring->next_idx].gpd_addr;
		spin_unlock_irqrestore(&ring->lock, flags);

		writel(addr, pdn + TQSAR(q));
		writel(addr, ao + TQSABAK(q));
	}
	wmb();

	writel(mask, pdn + CLDMA_AP_UL_START_CMD);
	readl(pdn + CLDMA_AP_UL_START_CMD); /* dummy read */
	/* Re-open DONE interrupts only; error IRQs stay masked, matching
	 * md1_cldma_start_locked(). */
	writel(mask, pdn + CLDMA_AP_L2TIMCR0);
	readl(pdn + CLDMA_AP_L2TIMCR0);

	/* Verify the PDN registers survived the start command. */
	for (q = 0; q < CLDMA_QUEUE_NUM; q++) {
		if (!readl(pdn + TQSAR(q))) {
			c->restore_failures++;
			pr_err("md1_cldma: uplink restore failed (%s): start0=%#x old=%#x cur=%#x ul_status=%#x TISAR0=%#x TIMR0=%#x SO_START0=%#x\n",
			       reason, readl(pdn + TQSAR(0)), old_start0,
			       readl(pdn + CLDMA_AP_UL_CURRENT_ADDR_0),
			       readl(pdn + CLDMA_AP_UL_STATUS),
			       readl(pdn + CLDMA_AP_L2TISAR0),
			       readl(pdn + CLDMA_AP_L2TIMR0),
			       readl(ao + RQSAR(0)));
			return -EIO;
		}
	}
	c->restore_count++;
	pr_info("md1_cldma: uplink restored (%s): start0=%#x->%#x cur0=%#x bak0=%#x ul_status=%#x so_start0=%#x TISAR0=%#x\n",
		reason, old_start0, readl(pdn + TQSAR(0)),
		readl(pdn + CLDMA_AP_UL_CURRENT_ADDR_0),
		readl(ao + TQCPBAK(0)),
		readl(pdn + CLDMA_AP_UL_STATUS),
		readl(ao + RQSAR(0)),
		readl(pdn + CLDMA_AP_L2TISAR0));
	return 0;
}

int md1_cldma_register_rx(unsigned int queue, md1_cldma_rx_cb_t cb, void *priv)
{
	struct md1_cldma *c;
	int ret = 0;

	if (queue >= CLDMA_QUEUE_NUM)
		return -EINVAL;
	mutex_lock(&md1_cldma_api_lock);
	c = md1_cldma_ctrl;
	if (!c || !c->started) {
		ret = -ENODEV;
	} else if (queue == 1) {
		/* keep the queue-1 demultiplexer, remember the AT callback */
		c->q1_cb = cb;
		c->q1_priv = priv;
		c->rx_hook[1].cb = md1_q1_demux_cb;
		c->rx_hook[1].priv = c;
	} else {
		c->rx_hook[queue].cb = cb;
		c->rx_hook[queue].priv = priv;
	}
	mutex_unlock(&md1_cldma_api_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(md1_cldma_register_rx);

void md1_cldma_unregister_rx(unsigned int queue)
{
	struct md1_cldma *c;

	if (queue >= CLDMA_QUEUE_NUM)
		return;
	mutex_lock(&md1_cldma_api_lock);
	c = md1_cldma_ctrl;
	if (c && queue == 1) {
		c->q1_cb = NULL;
		c->q1_priv = NULL;
	} else if (c) {
		c->rx_hook[queue].cb = NULL;
		c->rx_hook[queue].priv = NULL;
	}
	mutex_unlock(&md1_cldma_api_lock);
}
EXPORT_SYMBOL_GPL(md1_cldma_unregister_rx);

/* Takes ownership of skb. Returns 0 when TX_DONE arrives. */
int md1_cldma_send_skb(unsigned int queue, struct sk_buff *skb,
		       unsigned long timeout)
{
	struct md1_cldma *c;
	struct md1_ring *ring;
	struct md1_request *req = NULL;
	struct md1_gpd_tx *gpd;
	unsigned long flags;
	unsigned int i;
	int ret;
	bool collected = false;

	if (queue >= CLDMA_QUEUE_NUM || !skb)
		return -EINVAL;
	mutex_lock(&md1_cldma_api_lock);
	c = md1_cldma_ctrl;
	if (!c || !c->started || READ_ONCE(c->exception)) {
		mutex_unlock(&md1_cldma_api_lock);
		dev_kfree_skb(skb);
		return -ENODEV;
	}
	ret = md1_cldma_restore_uplink_locked(c, "send");
	if (ret) {
		mutex_unlock(&md1_cldma_api_lock);
		dev_kfree_skb(skb);
		return ret;
	}
	ring = &c->tx[queue];

retry:
	spin_lock_irqsave(&ring->lock, flags);
	for (i = 0; i < ring->nr; i++) {
		struct md1_request *r = &ring->req[(ring->next_idx + i) % ring->nr];
		struct md1_gpd_tx *t = r->gpd;

		if (!(t->flags & CLDMA_GPD_FLAG_HWO) && !r->skb) {
			req = r;
			ring->next_idx = (ring->next_idx + i + 1) % ring->nr;
			break;
		}
	}
	if (!req) {
		spin_unlock_irqrestore(&ring->lock, flags);
		if (!collected) {
			/* The TX done work may be starved by a fast RX burst:
			 * reclaim completed descriptors synchronously. */
			collected = true;
			md1_tx_collect(c, ring, queue);
			goto retry;
		}
		mutex_unlock(&md1_cldma_api_lock);
		dev_kfree_skb(skb);
		return -EBUSY;
	}

	req->data_addr = dma_map_single(c->dev, skb->data, skb->len,
					DMA_TO_DEVICE);
	if (dma_mapping_error(c->dev, req->data_addr)) {
		spin_unlock_irqrestore(&ring->lock, flags);
		mutex_unlock(&md1_cldma_api_lock);
		dev_kfree_skb(skb);
		return -EIO;
	}
	req->skb = skb;
	gpd = req->gpd;
	gpd->data_ptr = (u32)req->data_addr;
	gpd->data_len = skb->len;
	gpd->non_used = 1;
	dma_wmb();
	gpd->flags |= CLDMA_GPD_FLAG_HWO;
	reinit_completion(&ring->tx_done);
	spin_unlock_irqrestore(&ring->lock, flags);

	writel(1 << queue, c->win[W_PDN_AP] + CLDMA_AP_UL_RESUME_CMD);
	readl(c->win[W_PDN_AP] + CLDMA_AP_UL_RESUME_CMD); /* dummy read */
	if (!timeout) {
		/* Fire-and-forget: the packet is queued, tx_work frees it. */
		mutex_unlock(&md1_cldma_api_lock);
		return 0;
	}
	ret = wait_for_completion_timeout(&ring->tx_done, timeout) ? 0 : -ETIMEDOUT;
	mutex_unlock(&md1_cldma_api_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(md1_cldma_send_skb);

static void md1_set_md_pll(void)
{
	void __iomem *clk = ioremap(MD_CLKSW_BASE, MD_CLKSW_LEN);
	void __iomem *top = ioremap(MDTOP_PLLMIXED_BASE, 4);
	void __iomem *peri = ioremap(MD_PERI_MISC_BASE, MD_PERI_MISC_LEN);
	void __iomem *sysclk = ioremap(MDSYS_CLKCTL_BASE, MDSYS_CLKCTL_LEN);
	void __iomem *l1 = ioremap(MDL1A0_BASE, MDL1A0_LEN);
	void __iomem *dcm = ioremap(MD_GLOBAL_CON_DCM_BASE, MD_GLOBAL_CON_DCM_LEN);
	u32 v;
	int i;

	if (!clk || !top || !peri || !sysclk || !l1 || !dcm)
		goto out;

	/* md1_pll_init(): L1 permission and clock dividers. */
	v = readl(peri + R_L1_PMS); writel(v | 0x7, peri + R_L1_PMS);
	v = readl(sysclk + R_PSMCU_AO_CLK_CTL);
	writel(v | 0x83, sysclk + R_PSMCU_AO_CLK_CTL);
	v = readl(l1 + R_L1MCU_PWR_AWARE); writel(v | (1 << 16), l1 + R_L1MCU_PWR_AWARE);
	v = readl(l1 + R_L1AO_PWR_AWARE); writel(v | (1 << 16), l1 + R_L1AO_PWR_AWARE);
	writel(0x0000fde7, l1 + R_BUSL2DCM_CON3);
	writel(0x1000fde7, l1 + R_BUSL2DCM_CON3);
	writel(0x0001fde7, l1 + R_L1MCU_DCM_CON);
	writel(0x00000000, l1 + R_L1MCU_DCM_CON2);
	writel(0x80000000, l1 + R_L1MCU_DCM_CON2);

	for (i = 0; i < 100000 && !(readl(clk + R_PLL_STS) & 0x1); i++)
		;
	v = readl(clk + R_CLKSEL_CTL); writel(v | 0x2, clk + R_CLKSEL_CTL);
	for (i = 0; i < 100000 && !(readl(clk + R_PLL_STS) & 0x2); i++)
		;
	v = readl(clk + R_CLKSEL_CTL); writel(v | 0x100, clk + R_CLKSEL_CTL);
	writel(0x30302020, clk + R_FLEXCKGEN_SEL1);
	writel(0x00002030, clk + R_FLEXCKGEN_SEL2);
	for (i = 0; i < 100000 && !(readl(clk + R_PLL_STS) & 0x90); i++)
		;
	for (i = 0; i < 100000 && !(readl(clk + R_FLEXCKGEN_STS0) & 0x80800000); i++)
		;
	for (i = 0; i < 100000 && !(readl(clk + R_FLEXCKGEN_STS1) & 0x80808080); i++)
		;
	for (i = 0; i < 100000 && !(readl(clk + R_FLEXCKGEN_STS2) & 0x8080); i++)
		;
	v = readl(clk + R_CLKSEL_CTL); writel(v | 0x3fe00, clk + R_CLKSEL_CTL);
	writel(0x30203031, clk + R_FLEXCKGEN_SEL0);
	writel(MD_PLL_MAGIC_NUM, dcm + MD_GLOBAL_CON_DUMMY);
	v = readl(l1 + REG_DCM_PLLCK_SEL); writel(v | (1 << 7), l1 + REG_DCM_PLLCK_SEL);
	for (i = 0; i < 100000 && !(readl(clk + R_FLEXCKGEN_STS0) & 0x80); i++)
		;
	v = readl(clk + R_CLKSEL_CTL); writel(v | 0x1, clk + R_CLKSEL_CTL);

out:
	if (clk) iounmap(clk);
	if (top) iounmap(top);
	if (peri) iounmap(peri);
	if (sysclk) iounmap(sysclk);
	if (l1) iounmap(l1);
	if (dcm) iounmap(dcm);
}

extern int md1_image_reload(void);
extern int md1_image_vpa_enable(void);
extern phys_addr_t md1_image_base(void);
extern size_t md1_image_size(void);

static struct regmap *md1_pmic_regmap(void);

/* SIM1 signals live on GPIO39 (SCLK), GPIO40 (SRST), GPIO41 (SIO) and
 * must be muxed to the SIM function (mode 1).  The stock sim_switch_init()
 * also configures their directions and pulls through IOCFG_0 (PUPD register
 * at 0x100020d0, 3-bit pull field per pin): SCLK/SRST are outputs with
 * pull-down, SIO is an input with pull-up (open-drain data line), all pins
 * have input-enable (IES) set and Schmitt trigger (SMT) off.
 * SIM2 GPIO36..38 are configured the same way. */
struct md1_sim_pin_cfg {
	u8 pin;
	bool out;
	bool pull_up;
};

static void md1_sim_pins_mode(void)
{
	static const struct md1_sim_pin_cfg pins[] = {
		{ 39, true,  false }, /* SIM1 SCLK */
		{ 40, true,  false }, /* SIM1 SRST */
		{ 41, false, true  }, /* SIM1 SIO */
		{ 36, false, true  }, /* SIM2 SIO */
		{ 37, true,  false }, /* SIM2 SRST */
		{ 38, true,  false }, /* SIM2 SCLK */
	};
	void __iomem *g = ioremap(0x10005000, 0x1000);
	void __iomem *io = ioremap(0x10002000, 0x1000);
	unsigned int i;

	if (!g || !io) {
		pr_warn("md1_cldma: cannot map GPIO/IOCFG for SIM pins\n");
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(pins); i++) {
		const struct md1_sim_pin_cfg *pcfg = &pins[i];
		unsigned int pin = pcfg->pin;
		unsigned int within = pin % 10;
		unsigned int shift = within < 5 ? within * 3 :
				     16 + (within - 5) * 3;
		u32 reg = 0x300 + 0x10 * (pin / 10);
		u32 dreg = 0x10 * (pin / 32);
		u32 dbit = BIT(pin % 32);
		u32 pshift = (pin - 36) * 4;
		u32 gbit = BIT(pin >= 39 ? 12 : 11);
		u32 v, old_mode, old_dir, old_pupd, field;
		u32 ies, smt;

		/* PUPD field: bit0 = pull enable, bit2 = 0 up / 1 down. */
		v = readl(io + 0xd0);
		old_pupd = (v >> pshift) & 0x7;
		field = pcfg->pull_up ? 0x1 : 0x5;
		v &= ~(0xfu << pshift);
		v |= field << pshift;
		writel(v, io + 0xd0);

		/* IES on, SMT off (one bit per SIM interface group). */
		v = readl(io + 0x00);
		v |= gbit;
		writel(v, io + 0x00);
		v = readl(io + 0x10);
		v &= ~gbit;
		writel(v, io + 0x10);

		/* Direction and idle level before switching the mux. */
		v = readl(g + dreg);
		old_dir = (v & dbit) ? 1 : 0;
		if (pcfg->out)
			v |= dbit;
		else
			v &= ~dbit;
		writel(v, g + dreg);
		v = readl(g + 0x100 + dreg);
		v &= ~dbit;
		writel(v, g + 0x100 + dreg);

		/* Finally mux the pin to its SIM function (mode 1). */
		v = readl(g + reg);
		old_mode = (v >> shift) & 0x7;
		v &= ~(0x7u << shift);
		v |= 1u << shift;
		writel(v, g + reg);

		ies = (readl(io + 0x00) & gbit) ? 1 : 0;
		smt = (readl(io + 0x10) & gbit) ? 1 : 0;
		pr_info("md1_cldma: SIM pin %u mode %u->1 dir %u->%u pupd 0x%x->0x%x ies=%u smt=%u\n",
			pin, old_mode, old_dir, pcfg->out ? 1 : 0, old_pupd,
			field, ies, smt);
	}

	/* SIM hot-plug inputs GPIO45 (SIM1) and GPIO46 (SIM2) are in
	 * IOCFG_1: mode 1, input, pull-up, IES on, SMT off (stock values). */
	writel(readl(io + 0x260) | BIT(5) | BIT(6), io + 0x260);
	writel(readl(io + 0x280) | BIT(5) | BIT(6), io + 0x280);
	writel(readl(io + 0x000) | BIT(2), io + 0x000);
	writel(readl(io + 0x010) & ~BIT(2), io + 0x010);
	{
		u32 hpins[2] = { 45, 46 };
		unsigned int j;

		for (j = 0; j < 2; j++) {
			unsigned int pin = hpins[j];
			unsigned int within = pin % 10;
			unsigned int shift = within < 5 ? within * 3 :
					     16 + (within - 5) * 3;
			u32 reg = 0x300 + 0x10 * (pin / 10);
			u32 dreg = 0x10 * (pin / 32);
			u32 dbit = BIT(pin % 32);
			u32 v;

			v = readl(g + dreg);
			writel(v & ~dbit, g + dreg);
			v = readl(g + 0x100 + dreg);
			writel(v & ~dbit, g + 0x100 + dreg);
			v = readl(g + reg);
			v = (v & ~(0x7u << shift)) | (1u << shift);
			writel(v, g + reg);
		}
		pr_info("md1_cldma: SIM hotplug pins 45/46 mode=1, din45=%u din46=%u\n",
			readl(g + 0x200 + 0x10) & BIT(13) ? 1 : 0,
			readl(g + 0x200 + 0x10) & BIT(14) ? 1 : 0);
	}

	pr_info("md1_cldma: IOCFG0 pupd=0x%08x ies=0x%08x smt=0x%08x\n",
		readl(io + 0xd0), readl(io + 0x00), readl(io + 0x10));
	pr_info("md1_cldma: IOCFG1 pulls=0x%08x/%08x ies=0x%x smt=0x%x\n",
		readl(io + 0x260), readl(io + 0x280),
		readl(io + 0x000), readl(io + 0x010));
out:
	if (g)
		iounmap(g);
	if (io)
		iounmap(io);
}

/* Read-only view of the SIM LDO state, so a failing CPIN can be told
 * apart from a missing card without triggering another modem assert. */
static void md1_sim_ldo_log(void)
{
	struct regmap *map = md1_pmic_regmap();
	unsigned int v1 = 0, a1 = 0, v2 = 0, a2 = 0;

	if (!map) {
		pr_warn("md1_cldma: SIM LDO: PMIC regmap unavailable\n");
		return;
	}
	regmap_read(map, 0x0a1c, &v1);	/* VSIM1_CON0 */
	regmap_read(map, 0x0aee, &a1);	/* VSIM1_ANA_CON0 */
	regmap_read(map, 0x0a22, &v2);	/* VSIM2_CON0 */
	regmap_read(map, 0x0af2, &a2);	/* VSIM2_ANA_CON0 */
	pr_info("md1_cldma: SIM LDO VSIM1 con=0x%x ana=0x%x en=%u en_qi=%u vosel=%u\n",
		v1, a1, (v1 >> 1) & 1, (v1 >> 15) & 1, (a1 >> 8) & 7);
	pr_info("md1_cldma: SIM LDO VSIM2 con=0x%x ana=0x%x en=%u en_qi=%u vosel=%u\n",
		v2, a2, (v2 >> 1) & 1, (v2 >> 15) & 1, (a2 >> 8) & 7);
}

/* VSIM1/2_VOSEL table (vendor pmic.c mt6351_VSIM1_voltages[]):
 * 0=1.2V 1=1.3V 2=1.7V 3=1.8V 4=1.86V 5=2.76V 6=3.0V 7=3.1V.
 * The stock phone runs SIM1 at 1.8 V (VOSEL=3). */
static int sim_ldo_vosel = 3;
module_param(sim_ldo_vosel, int, 0644);
MODULE_PARM_DESC(sim_ldo_vosel, "VSIM1 voltage selector (3=1.8V, 6=3.0V)");

/* LDO_VSIMx_CON0 control bits from the stock PMIC state:
 * mode_set=1, en=bit1, mode_ctrl=0, on_ctrl=0, srclk_mode_sel=3,
 * stbtd=1, srclk_en_sel=3.  Bits 8/14/15 are analog readback. */
#define MD1_VSIM_CON_CTRL_MASK	0x3eef
#define MD1_VSIM_CON_CTRL_VAL	0x1a61

static int md1_sim_ldo_set(bool on)
{
	struct regmap *map = md1_pmic_regmap();
	unsigned int vsel, con;
	int ret;

	if (!map) {
		pr_warn("md1_cldma: SIM LDO: PMIC regmap unavailable\n");
		return -ENODEV;
	}
	vsel = (sim_ldo_vosel < 0 || sim_ldo_vosel > 7) ? 3 : sim_ldo_vosel;
	con = MD1_VSIM_CON_CTRL_VAL;
	if (on) {
		/* Use the same 3.0/1.8 V table as stock. */
		ret = regmap_update_bits(map, 0x0aee, 0x7 << 8, vsel << 8);
		con |= BIT(1);
		ret |= regmap_update_bits(map, 0x0a1c,
					   MD1_VSIM_CON_CTRL_MASK, con);
	} else {
		ret = regmap_update_bits(map, 0x0a1c,
					  MD1_VSIM_CON_CTRL_MASK, con);
	}
	/* Keep SIM2's rail off, as stock does when no card is in SIM2. */
	ret |= regmap_update_bits(map, 0x0a22, MD1_VSIM_CON_CTRL_MASK,
				  MD1_VSIM_CON_CTRL_VAL);
	if (ret)
		pr_warn("md1_cldma: SIM LDO %s failed: %d\n",
			on ? "enable" : "disable", ret);
	return ret;
}

static ssize_t sim_ldo_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	bool on;
	int val, ret;

	/* 1 / 30: on at 3.0 V, 18: on at 1.8 V, 0: off */
	if (sscanf(buf, "%d", &val) != 1)
		return -EINVAL;
	if (val == 18) {
		sim_ldo_vosel = 3;
		on = true;
	} else if (val == 30) {
		sim_ldo_vosel = 6;
		on = true;
	} else if (val == 0) {
		on = false;
	} else if (val == 1) {
		on = true;
	} else {
		return -EINVAL;
	}
	ret = md1_sim_ldo_set(on);
	md1_sim_ldo_log();
	return ret ? ret : count;
}

#define MT6351_TOP_RST_MISC	0x02b6

/* mtk-pmic-keys runs later than mt6755-keys and, without DT properties,
 * clears PWRKEY_RST_EN/TD (LP_DISABLE).  Put the 5 s one-key reset back
 * after it has probed. */
static void md1_pmic_lprst_restore(void)
{
	struct regmap *map = md1_pmic_regmap();
	unsigned int v = 0;

	if (!map)
		return;
	regmap_update_bits(map, MT6351_TOP_RST_MISC, 0x3 << 12, 3 << 12);
	regmap_update_bits(map, MT6351_TOP_RST_MISC, BIT(10), 0);
	regmap_update_bits(map, MT6351_TOP_RST_MISC, BIT(8), 0);
	regmap_update_bits(map, MT6351_TOP_RST_MISC, BIT(9), BIT(9));
	regmap_read(map, MT6351_TOP_RST_MISC, &v);
	pr_info("md1_cldma: TOP_RST_MISC restored to 0x%04x (one-key 5s reset)\n",
		v);
}

static int md1_boot_modem(struct md1_cldma *c)
{
	void __iomem *bpi, *rgu, *l1rgu, *bootvec;
	int ret;

	/* LK already loaded the MD1 image and programmed the bank remap
	 * (ccci_md0 at 0x8c000000, ccci_share_mem at 0x96000000).  Touching
	 * either from here would fight the bootloader, so only the power-on
	 * tail is repeated: PMIC, PLL, WDT keys and the boot vector. */

	md1_sim_pins_mode();
	md1_sim_ldo_log();
	md1_pmic_lprst_restore();

	/* Load the firmware from the phone's own partitions.  LK used to
	 * preload it, but doing it here makes the bring-up self-contained
	 * and lets recover() restart the modem after a rail power cycle. */
	ret = md1_image_reload();
	if (ret)
		pr_warn("md1_cldma: firmware reload failed: %d (keeping existing image)\n",
			ret);
	else
		pr_info("md1_cldma: firmware reloaded from md1rom/dsp/arm7 partitions\n");

	/* Stock md_cd_power_on() BPI setting. */
	bpi = ioremap(0x1021f600, 0x20);
	if (bpi) {
		writel(0xffff, bpi + 0x10);
		writel(0x4, bpi + 0x08);
		iounmap(bpi);
	}

	md1_pll_on(c);
	md1_set_md_pll();
	pr_info("md1_cldma: boot: pll/rgu\n");

	rgu = ioremap(MD_RGU_BASE, 0x40);
	l1rgu = ioremap(L1_RGU_BASE, 0x40);
	if (rgu) { writel(WDT_MD_MODE_KEY, rgu); iounmap(rgu); }
	if (l1rgu) { writel(L1_WDT_MD_MODE_KEY, l1rgu); iounmap(l1rgu); }

	/* Stock md_cd_power_on() SET_EMI_STEP_BY_STAGE tail:
	 * "set domain register".  L1_PMS lives at 0x200600c4 and the
	 * MD L1 domain/access control register at 0x260f0220. */
	{
		void __iomem *peri = ioremap(MD_PERI_MISC_BASE, 0x100);
		void __iomem *l1dom = ioremap(MDL1A0_BASE, 0x230);

		if (peri) {
			writel(0x7, peri + R_L1_PMS);
			iounmap(peri);
		}
		if (l1dom) {
			writel(0x1, l1dom + 0x220);
			writel(0x81, l1dom + 0x220);
			iounmap(l1dom);
		}
	}

	/* md_cd_let_md_go(): make boot vector take effect. */
	pr_info("md1_cldma: boot: vector\n");
	bootvec = ioremap(MD_BOOT_VECTOR_EN, 4);
	if (!bootvec)
		return -ENOMEM;
	/* After a rail power cycle the register may still read 1 from the
	 * previous boot; the modem needs a 0 -> 1 transition to start. */
	writel(0, bootvec);
	wmb();
	udelay(10);
	writel(1, bootvec);
	pr_info("md1_cldma: MD1 boot vector released (now 0x%x)\n",
		readl(bootvec));
	iounmap(bootvec);
	return 0;
}

/* --- MT6351 modem rail power cycle ---------------------------------- */

#define MT6351_BUCK_VMODEM_CON0		0x0628
#define MT6351_BUCK_VMODEM_CON2		0x062c
#define MT6351_BUCK_VMODEM_CON5		0x0632
#define MT6351_BUCK_VMODEM_CON9		0x063a
#define MT6351_BUCK_VMD1_CON0		0x063c
#define MT6351_BUCK_VMD1_CON2		0x0640
#define MT6351_BUCK_VMD1_CON9		0x064e
#define MT6351_BUCK_VSRAM_MD_CON0	0x0650
#define MT6351_BUCK_VSRAM_MD_CON2	0x0654
#define MT6351_BUCK_VSRAM_MD_CON5	0x065a
#define MT6351_BUCK_VSRAM_MD_CON9	0x0662

#define MT6351_BUCK_EN			BIT(0)	/* in CON2 */
#define MT6351_BUCK_VSLEEP		BIT(8)	/* in CON9 */
#define MT6351_BUCK_VOSEL_ON		0x7f	/* in CON5 */
#define MT6351_BUCK_VOSEL_CTRL		BIT(1)	/* in CON0 */

/* --- MD1 MTCMOS (SPM) ---------------------------------------------- */

#define MD1_SPM_BASE			0x10006000
#define MD1_INFRA_BASE			0x10001000
#define MD1_SPM_POWERON_CONFIG_EN	0x0000
#define MD1_SPM_PWR_STATUS		0x0180
#define MD1_SPM_PWR_STATUS_2ND		0x0184
#define MD1_SPM_MD1_PWR_CON		0x0320
#define MD1_SPM_MD_EXT_BUCK_ISO		0x0390
#define MD1_INFRA_TOPAXI_PROTECTEN_1	0x0250
#define MD1_INFRA_TOPAXI_PROTECTSTA1_1	0x0258
/* bits 16..21 and 28 (stock MD1_PROT_MASK) */
#define MD1_PROT_MASK			0x103f0000
#define MD1_PROT_CHECK_MASK		0x003f0000
#define MD1_SPM_PROJECT_CODE		0xb16

static int md1_wait_val(void __iomem *reg, u32 mask, u32 val, int ms)
{
	int i;

	for (i = 0; i < ms; i++) {
		if ((readl(reg) & mask) == val)
			return 0;
		udelay(1000);
	}
	return -ETIMEDOUT;
}

static int md1_mtcmos_md1(bool on)
{
	void __iomem *spm = ioremap(MD1_SPM_BASE, 0x1000);
	void __iomem *infra = ioremap(MD1_INFRA_BASE, 0x1000);
	u32 v;
	int ret = 0;

	if (!spm || !infra) {
		if (spm)
			iounmap(spm);
		if (infra)
			iounmap(infra);
		return -ENOMEM;
	}

	/* SPM register control on. */
	writel((MD1_SPM_PROJECT_CODE << 16) | 1,
	       spm + MD1_SPM_POWERON_CONFIG_EN);

	if (!on) {
		writel(readl(infra + MD1_INFRA_TOPAXI_PROTECTEN_1) |
		       MD1_PROT_MASK,
		       infra + MD1_INFRA_TOPAXI_PROTECTEN_1);
		ret |= md1_wait_val(infra + MD1_INFRA_TOPAXI_PROTECTSTA1_1,
				    MD1_PROT_CHECK_MASK, MD1_PROT_CHECK_MASK,
				    20);
		v = readl(spm + MD1_SPM_MD1_PWR_CON);
		writel(v | BIT(8), spm + MD1_SPM_MD1_PWR_CON);	/* SRAM PDN */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) | BIT(1),
		       spm + MD1_SPM_MD1_PWR_CON);		/* ISO */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) | BIT(4),
		       spm + MD1_SPM_MD1_PWR_CON);		/* CLK_DIS */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) & ~BIT(0),
		       spm + MD1_SPM_MD1_PWR_CON);		/* RST_B */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) & ~BIT(2),
		       spm + MD1_SPM_MD1_PWR_CON);		/* PWR_ON */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) & ~BIT(3),
		       spm + MD1_SPM_MD1_PWR_CON);		/* ON_2ND */
		ret |= md1_wait_val(spm + MD1_SPM_PWR_STATUS, BIT(0), 0, 20);
		ret |= md1_wait_val(spm + MD1_SPM_PWR_STATUS_2ND, BIT(0), 0, 20);
		writel(readl(spm + MD1_SPM_MD_EXT_BUCK_ISO) | BIT(0),
		       spm + MD1_SPM_MD_EXT_BUCK_ISO);
	} else {
		writel(readl(spm + MD1_SPM_MD_EXT_BUCK_ISO) & ~BIT(0),
		       spm + MD1_SPM_MD_EXT_BUCK_ISO);
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) | BIT(2),
		       spm + MD1_SPM_MD1_PWR_CON);		/* PWR_ON */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) | BIT(3),
		       spm + MD1_SPM_MD1_PWR_CON);		/* ON_2ND */
		ret |= md1_wait_val(spm + MD1_SPM_PWR_STATUS, BIT(0), BIT(0),
				    20);
		ret |= md1_wait_val(spm + MD1_SPM_PWR_STATUS_2ND, BIT(0),
				    BIT(0), 20);
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) & ~BIT(4),
		       spm + MD1_SPM_MD1_PWR_CON);		/* CLK_DIS */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) & ~BIT(1),
		       spm + MD1_SPM_MD1_PWR_CON);		/* ISO */
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) & ~BIT(8),
		       spm + MD1_SPM_MD1_PWR_CON);		/* SRAM PDN */
		writel(readl(infra + MD1_INFRA_TOPAXI_PROTECTEN_1) &
		       ~MD1_PROT_MASK,
		       infra + MD1_INFRA_TOPAXI_PROTECTEN_1);
		ret |= md1_wait_val(infra + MD1_INFRA_TOPAXI_PROTECTSTA1_1,
				    MD1_PROT_CHECK_MASK, 0, 20);
		writel(readl(spm + MD1_SPM_MD1_PWR_CON) | BIT(0),
		       spm + MD1_SPM_MD1_PWR_CON);		/* RST_B */
	}

	pr_info("md1_cldma: mtcmos md1 %s (%d)\n", on ? "on" : "off", ret);
	iounmap(infra);
	iounmap(spm);
	return ret;
}

static struct regmap *md1_pmic_regmap(void)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct mt6397_chip *chip;
	struct regmap *map = NULL;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6351-regulator");
	if (!np)
		return NULL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return NULL;
	chip = dev_get_drvdata(pdev->dev.parent);
	if (chip)
		map = chip->regmap;
	put_device(&pdev->dev);
	return map;
}

static int md1_pmic_modem_power(bool on)
{
	struct regmap *map = md1_pmic_regmap();
	int ret = 0;

	if (!map) {
		pr_err("md1_cldma: MT6351 regmap not found\n");
		return -ENODEV;
	}

	if (!on) {
		/* Stock md1_pmic_setting_off(): SW mode, then EN=0. */
		ret |= regmap_update_bits(map, MT6351_BUCK_VMODEM_CON9,
					  MT6351_BUCK_VSLEEP, 0);
		ret |= regmap_update_bits(map, MT6351_BUCK_VMODEM_CON2,
					  MT6351_BUCK_EN, 0);
		ret |= regmap_update_bits(map, MT6351_BUCK_VMD1_CON9,
					  MT6351_BUCK_VSLEEP, 0);
		ret |= regmap_update_bits(map, MT6351_BUCK_VMD1_CON2,
					  MT6351_BUCK_EN, 0);
		ret |= regmap_update_bits(map, MT6351_BUCK_VSRAM_MD_CON9,
					  MT6351_BUCK_VSLEEP, 0);
		ret |= regmap_update_bits(map, MT6351_BUCK_VSRAM_MD_CON2,
					  MT6351_BUCK_EN, 0);
		return ret ? -EIO : 0;
	}

	/* Stock md1_pmic_setting_on() for the E2 chip. */
	ret |= regmap_update_bits(map, MT6351_BUCK_VSRAM_MD_CON2,
				  MT6351_BUCK_EN, MT6351_BUCK_EN);
	ret |= regmap_update_bits(map, MT6351_BUCK_VSRAM_MD_CON9,
				  MT6351_BUCK_VSLEEP, MT6351_BUCK_VSLEEP);
	ret |= regmap_update_bits(map, MT6351_BUCK_VMD1_CON2,
				  MT6351_BUCK_EN, MT6351_BUCK_EN);
	ret |= regmap_update_bits(map, MT6351_BUCK_VMD1_CON9,
				  MT6351_BUCK_VSLEEP, MT6351_BUCK_VSLEEP);
	ret |= regmap_update_bits(map, MT6351_BUCK_VMODEM_CON2,
				  MT6351_BUCK_EN, MT6351_BUCK_EN);
	ret |= regmap_update_bits(map, MT6351_BUCK_VMODEM_CON9,
				  MT6351_BUCK_VSLEEP, MT6351_BUCK_VSLEEP);

	ret |= regmap_update_bits(map, MT6351_BUCK_VSRAM_MD_CON5,
				  MT6351_BUCK_VOSEL_ON, 0x50);	/* 1.1 V */
	ret |= regmap_update_bits(map, MT6351_BUCK_VMODEM_CON5,
				  MT6351_BUCK_VOSEL_ON, 0x40);	/* 1.0 V */
	udelay(300);
	ret |= regmap_update_bits(map, MT6351_BUCK_VSRAM_MD_CON0,
				  MT6351_BUCK_VOSEL_CTRL, MT6351_BUCK_VOSEL_CTRL);
	ret |= regmap_update_bits(map, MT6351_BUCK_VMD1_CON0,
				  MT6351_BUCK_VOSEL_CTRL, MT6351_BUCK_VOSEL_CTRL);
	ret |= regmap_update_bits(map, MT6351_BUCK_VMODEM_CON0,
				  MT6351_BUCK_VOSEL_CTRL, MT6351_BUCK_VOSEL_CTRL);
	if (ret)
		return -EIO;

	return md1_image_vpa_enable();
}

static ssize_t recover_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	int ret = 0;
	int i;

	mutex_lock(&md1_cldma_api_lock);
	WRITE_ONCE(c->exception, true);
	if (c->started)
		md1_cldma_stop_locked(c);
	mutex_unlock(&md1_cldma_api_lock);

	flush_workqueue(c->wq);

	mutex_lock(&md1_cldma_api_lock);
	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		md1_ring_free(c, &c->tx[i], true);
		md1_ring_free(c, &c->rx[i], false);
	}
	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		ret = md1_ring_alloc(c, &c->tx[i], true, i);
		if (ret)
			break;
		ret = md1_ring_alloc(c, &c->rx[i], false, i);
		if (ret)
			break;
	}
	spin_lock_irq(&c->seq_lock);
	memset(c->seq_out, 0, sizeof(c->seq_out));
	spin_unlock_irq(&c->seq_lock);

	if (!ret) {
		md1_clkbuf_set(false);
		md1_mtcmos_md1(false);
		ret = md1_pmic_modem_power(false);
	}
	if (!ret) {
		msleep(100);
		ret = md1_pmic_modem_power(true);
	}
	if (!ret) {
		msleep(20);
		md1_mtcmos_md1(true);
		md1_clkbuf_set(true);
		WRITE_ONCE(c->exception, false);
		ret = md1_cldma_start_locked(c);
		if (!ret)
			ret = md1_boot_modem(c);
	}
	mutex_unlock(&md1_cldma_api_lock);

	pr_info("md1_cldma: modem recover %s (%d)\n",
		ret ? "failed" : "done", ret);
	return ret ? ret : count;
}

/* Live view of MT6351 TOP_RST_MISC (vendor reg 0x02b6): bit 8 HOMEKEY_RST_EN,
 * bit 9 PWRKEY_RST_EN, bit 10 PWRRST_TMR_DIS, bits 12..13 PWRKEY_RST_TD
 * (0=8s 1=11s 2=14s 3=5s).  The mt6755-keys driver programs it at probe;
 * mtk-pmic-keys later overwrites it unless the DT keys node opts in, so
 * this attribute lets us see the live value and retry the setting. */

static ssize_t rst_misc_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct regmap *map = md1_pmic_regmap();
	unsigned int v = 0;
	int ret;

	if (!map)
		return -ENODEV;
	ret = regmap_read(map, MT6351_TOP_RST_MISC, &v);
	if (ret)
		return ret;
	return sysfs_emit(buf,
		"TOP_RST_MISC=0x%04x home_en=%u pwr_en=%u tmr_dis=%u td=%u\n",
		v, (v >> 8) & 1, (v >> 9) & 1, (v >> 10) & 1, (v >> 12) & 3);
}

static ssize_t rst_misc_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct regmap *map = md1_pmic_regmap();
	unsigned int v;
	int ret;

	if (!map)
		return -ENODEV;
	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	ret = regmap_write(map, MT6351_TOP_RST_MISC, v);
	if (ret)
		return ret;
	pr_info("md1_cldma: TOP_RST_MISC set to 0x%04x\n", v);
	return count;
}

static struct device_attribute rst_misc_attr =
	__ATTR(rst_misc, 0644, rst_misc_show, rst_misc_store);

static ssize_t info_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct md1_cldma *c = dev_get_drvdata(dev);

	return sysfs_emit(buf,
		"compatible=mediatek,mdcldma md_id=%u capability=%u smem_size=0x%x\n"
		"irq=%u,%u,%u started=%c restore_count=%u restore_failures=%u\n",
		c->md_id, c->capability, c->smem_size,
		c->irq[0], c->irq[1], c->irq[2],
		c->started ? 'y' : 'n',
		c->restore_count, c->restore_failures);
}

static ssize_t regs_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	void __iomem *ap_ao = c->win[W_AO_AP];
	void __iomem *ap_pdn = c->win[W_PDN_AP];
	int len = 0;

	len += sysfs_emit_at(buf, len, "UL: version=0x%08x cfg=0x%08x status=0x%08x\n",
			    readl(ap_pdn + CLDMA_AP_UL_VERSION),
			    readl(ap_pdn + CLDMA_AP_UL_CFG),
			    readl(ap_pdn + CLDMA_AP_UL_STATUS));
	len += sysfs_emit_at(buf, len, "UL: start[0]=0x%08x cur[0]=0x%08x\n",
			    readl(ap_pdn + CLDMA_AP_UL_START_ADDR_0),
			    readl(ap_pdn + CLDMA_AP_UL_CURRENT_ADDR_0));
	len += sysfs_emit_at(buf, len, "SO: cfg=0x%08x status=0x%08x\n",
			    readl(ap_ao + CLDMA_AP_SO_CFG),
			    readl(ap_ao + CLDMA_AP_SO_STATUS));
	len += sysfs_emit_at(buf, len, "SO: start[0]=0x%08x cur[0]=0x%08x\n",
			    readl(ap_ao + CLDMA_AP_SO_START_ADDR_0),
			    readl(ap_ao + CLDMA_AP_SO_CURRENT_ADDR_0));
	len += sysfs_emit_at(buf, len,
			    "MISC: version=0x%08x L2TISAR0=0x%08x L2RISAR0=0x%08x\n",
			    readl(ap_pdn + CLDMA_AP_CLDMA_VERSION),
			    readl(ap_pdn + CLDMA_AP_L2TISAR0),
			    readl(ap_pdn + CLDMA_AP_L2RISAR0));
	len += sysfs_emit_at(buf, len,
			    "MISC: L3TISAR0=0x%08x L3RISAR0=0x%08x L3TIMR0=0x%08x L3RIMR0=0x%08x\n",
			    readl(ap_pdn + CLDMA_AP_L3TISAR0),
			    readl(ap_pdn + CLDMA_AP_L3RISAR0),
			    readl(ap_pdn + CLDMA_AP_L3TIMR0),
			    readl(ap_pdn + CLDMA_AP_L3RIMR0));
	len += sysfs_emit_at(buf, len, "MISC: chnl_idle=0x%08x ip_busy=0x%08x\n",
			    readl(ap_pdn + CLDMA_AP_CHNL_IDLE),
			    readl(ap_pdn + CLDMA_AP_CLDMA_IP_BUSY));
	len += sysfs_emit_at(buf, len, "MASK: TIMR0=0x%08x TIMCR0=0x%08x TIMSR0=0x%08x RIMR0=0x%08x RIMCR0=0x%08x\n",
			    readl(ap_pdn + CLDMA_AP_L2TIMR0),
			    readl(ap_pdn + CLDMA_AP_L2TIMCR0),
			    readl(ap_pdn + CLDMA_AP_L2TIMSR0),
			    readl(ap_ao + CLDMA_AP_L2RIMR0),
			    readl(ap_ao + CLDMA_AP_L2RIMCR0));
	return len;
}

static ssize_t gpd_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	struct md1_gpd_tx *t = c->tx[1].req[0].gpd;
	struct md1_gpd_rx *r = c->rx[1].req[0].gpd;
	int len = 0;

	len += sysfs_emit_at(buf, len, "TX q1[0]: flags=0x%02x next=0x%08x ptr=0x%08x len=%u done=%d\n",
			    t->flags, t->next, t->data_ptr, t->data_len,
			    c->tx[1].done_idx);
	len += sysfs_emit_at(buf, len, "RX q1[0]: flags=0x%02x next=0x%08x ptr=0x%08x allow=%u len=%u done=%d\n",
			    r->flags, r->next, r->data_ptr, r->allow_len,
			    r->data_len, c->rx[1].done_idx);
	return len;
}

static ssize_t boot_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&md1_cldma_api_lock);
	ret = md1_boot_modem(c);
	mutex_unlock(&md1_cldma_api_lock);
	return ret ? ret : count;
}

static ssize_t start_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	int ret;

	ret = md1_cldma_start_locked(c);
	return ret ? ret : count;
}

static ssize_t stop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);

	md1_cldma_stop_locked(c);
	return count;
}

static ssize_t ring_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	int len = 0;
	int i;

	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		len += sysfs_emit_at(buf, len,
			"q%d tx: done=%u bytes=%u err=%u\n"
			"q%d rx: done=%u bytes=%u err=%u\n",
			i, c->tx[i].packets, c->tx[i].bytes, c->tx[i].errors,
			i, c->rx[i].packets, c->rx[i].bytes, c->rx[i].errors);
	}
	return len;
}

static ssize_t tx_test_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	unsigned int queue;
	struct md1_ring *ring;
	struct md1_request *req;
	struct md1_gpd_tx *gpd;
	struct sk_buff *skb;
	unsigned long flags;
	unsigned int i;
	int ret;

	if (kstrtouint(buf, 0, &queue) || queue >= CLDMA_QUEUE_NUM)
		return -EINVAL;
	if (!c->started)
		return -EINVAL;

	ring = &c->tx[queue];
	spin_lock_irqsave(&ring->lock, flags);
	req = NULL;
	for (i = 0; i < ring->nr; i++) {
		struct md1_request *r = &ring->req[(ring->next_idx + i) % ring->nr];
		struct md1_gpd_tx *t = r->gpd;

		if (!(t->flags & CLDMA_GPD_FLAG_HWO) && !r->skb) {
			req = r;
			ring->next_idx = (ring->next_idx + i + 1) % ring->nr;
			break;
		}
	}
	if (!req) {
		spin_unlock_irqrestore(&ring->lock, flags);
		return -EBUSY;
	}

	skb = alloc_skb(64, GFP_ATOMIC);
	if (!skb) {
		spin_unlock_irqrestore(&ring->lock, flags);
		return -ENOMEM;
	}
	memset(skb_put(skb, 64), 0x5a, 64);
	req->data_addr = dma_map_single(c->dev, skb->data, skb->len,
					DMA_TO_DEVICE);
	if (dma_mapping_error(c->dev, req->data_addr)) {
		dev_kfree_skb(skb);
		spin_unlock_irqrestore(&ring->lock, flags);
		return -EIO;
	}
	req->skb = skb;
	gpd = req->gpd;
	gpd->data_ptr = (u32)req->data_addr;
	gpd->data_len = skb->len;
	gpd->non_used = 1;
	dma_wmb();
	gpd->flags |= CLDMA_GPD_FLAG_HWO;
	reinit_completion(&ring->tx_done);
	spin_unlock_irqrestore(&ring->lock, flags);

	writel(1 << queue, c->win[W_PDN_AP] + CLDMA_AP_UL_RESUME_CMD);
	readl(c->win[W_PDN_AP] + CLDMA_AP_UL_RESUME_CMD); /* dummy read */
	ret = wait_for_completion_timeout(&ring->tx_done, HZ) ? 0 : -ETIMEDOUT;
	return ret ? ret : count;
}

static struct device_attribute info_attr = __ATTR_RO(info);
static struct device_attribute regs_attr = __ATTR_RO(regs);
static struct device_attribute ring_attr = __ATTR_RO(ring);
static struct device_attribute gpd_attr = __ATTR_RO(gpd);
static ssize_t irq_silence_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];
	u32 t = readl(pdn + CLDMA_AP_L2TISAR0);
	u32 r = readl(pdn + CLDMA_AP_L2RISAR0);
	u32 l3t = readl(pdn + CLDMA_AP_L3TISAR0);
	u32 l3r = readl(pdn + CLDMA_AP_L3RISAR0);

	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, ao + CLDMA_AP_L2RIMSR0);
	writel(0xffffffff, pdn + CLDMA_AP_L2TISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L2RISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L3TISAR0);
	writel(0xffffffff, pdn + CLDMA_AP_L3RISAR0);
	pr_info("md1_cldma: CLDMA IRQ silenced (L2 %08x/%08x L3 %08x/%08x)\n",
		t, r, l3t, l3r);
	return count;
}

static struct device_attribute irq_silence_attr = __ATTR_WO(irq_silence);
static struct device_attribute start_attr = __ATTR_WO(start);
static struct device_attribute stop_attr = __ATTR_WO(stop);
static struct device_attribute tx_test_attr = __ATTR_WO(tx_test);
static ssize_t query_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	int len = 0;
	int i;

	if (!c->have_query)
		return sysfs_emit(buf, "no query\n");

	len += sysfs_emit_at(buf, len, "len=%d\n", c->q_len);
	for (i = 0; i < c->q_len / 4; i++) {
		if (i && !(i % 8))
			len += sysfs_emit_at(buf, len, "\n");
		len += sysfs_emit_at(buf, len, " %08x",
				     ((u32 *)c->q_raw)[i]);
	}
	len += sysfs_emit_at(buf, len, "\nfeatures:");
	for (i = 0; i < 64; i++) {
		if (i && !(i % 16))
			len += sysfs_emit_at(buf, len, "\n");
		len += sysfs_emit_at(buf, len, " %02x", c->q_features[i]);
	}
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}

static ssize_t resend_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);

	if (!c->have_query)
		return -ENODATA;
	md1_send_runtime_data(c, c->q_features);
	return count;
}

static ssize_t poll_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct md1_cldma *c = dev_get_drvdata(dev);
	struct md1_ccci_header *h;
	struct sk_buff *skb;
	u32 chw;

	skb = alloc_skb(sizeof(*h), GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	h = skb_put(skb, sizeof(*h));
	memset(h, 0, sizeof(*h));
	h->data[0] = 0xffffffff; /* CCCI_MAGIC_NUM */
	h->data[1] = 0;		 /* MD status poll */
	chw = md1_chword(c, 68); /* CCCI_STATUS_TX */
	h->channel = chw & 0xffff;
	h->seq_num = (chw >> 16) & 0x7fff;
	h->assert_bit = 1;
	h->reserved = 0;
	pr_info("md1_cldma: status poll -> q0\n");
	md1_cldma_send_skb(0, skb, HZ);
	return count;
}

static struct device_attribute poll_attr = __ATTR_WO(poll);

static struct device_attribute query_attr = __ATTR_RO(query);
static struct device_attribute resend_attr = __ATTR_WO(resend);

static struct device_attribute boot_attr = __ATTR_WO(boot);
static struct device_attribute recover_attr = __ATTR_WO(recover);
static struct device_attribute sim_ldo_attr = __ATTR_WO(sim_ldo);

static struct attribute *md1_cldma_attrs[] = {
	&info_attr.attr,
	&regs_attr.attr,
	&ring_attr.attr,
	&gpd_attr.attr,
	&irq_silence_attr.attr,
	&start_attr.attr,
	&stop_attr.attr,
	&tx_test_attr.attr,
	&boot_attr.attr,
	&recover_attr.attr,
	&sim_ldo_attr.attr,
	&rst_misc_attr.attr,
	&query_attr.attr,
	&resend_attr.attr,
	&poll_attr.attr,
	NULL,
};
static ssize_t md1_q2_read(struct file *f, char __user *ubuf,
			   size_t count, loff_t *ppos)
{
	size_t len;

	spin_lock_irq(&md1_q2_lock);
	len = md1_q2_len;
	spin_unlock_irq(&md1_q2_lock);
	if (*ppos >= len)
		return 0;
	return simple_read_from_buffer(ubuf, count, ppos, md1_q2_buf, len);
}

static ssize_t md1_q2_ctrl_write(struct file *f, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	char c;

	if (!count || copy_from_user(&c, ubuf, 1))
		return -EINVAL;
	spin_lock_irq(&md1_q2_lock);
	if (c == '1') {
		md1_q2_len = 0;
		md1_q2_capture = true;
	} else if (c == '0') {
		md1_q2_capture = false;
	} else if (c == 'c') {
		md1_q2_len = 0;
	}
	spin_unlock_irq(&md1_q2_lock);
	return count;
}

static ssize_t md1_q2_ctrl_read(struct file *f, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	return simple_read_from_buffer(ubuf, count, ppos,
				       md1_q2_capture ? "1\n" : "0\n", 2);
}

static const struct file_operations md1_q2_fops = {
	.owner = THIS_MODULE,
	.read = md1_q2_read,
	.llseek = default_llseek,
};

static const struct file_operations md1_q2_ctrl_fops = {
	.owner = THIS_MODULE,
	.read = md1_q2_ctrl_read,
	.write = md1_q2_ctrl_write,
	.llseek = default_llseek,
};

#define MD1_LOG_TX_CH		43	/* CCCI_MD_LOG_TX */
#define MD1_FILTER_MAX		(1024 * 1024)

static int md1_log_chunk_tx(struct md1_cldma *c, unsigned int ch,
			    const void *data, size_t len)
{
	struct md1_ccci_header *h;
	struct sk_buff *skb;
	u32 chw;

	skb = alloc_skb(sizeof(*h) + len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	h = skb_put(skb, sizeof(*h));
	memset(h, 0, sizeof(*h));
	h->data[0] = 0;
	h->data[1] = sizeof(*h) + len;
	chw = md1_chword(c, ch);
	h->channel = chw & 0xffff;
	h->seq_num = (chw >> 16) & 0x7fff;
	h->assert_bit = (chw >> 31) & 1;
	h->reserved = 0;
	if (len)
		memcpy(skb_put(skb, len), data, len);
	return md1_cldma_send_skb(2, skb, HZ);
}

static ssize_t md1_filter_tx_write(struct file *f, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	char path[256];
	struct md1_cldma *c = md1_cldma_ctrl;
	struct file *filp;
	char *buf;
	loff_t pos = 0;
	size_t orig_count;
	ssize_t n, total = 0;
	int ret = 0, chunks = 0;

	if (!c || !count || count >= sizeof(path))
		return -EINVAL;
	if (copy_from_user(path, ubuf, count))
		return -EFAULT;
	orig_count = count;
	path[count] = '\0';
	while (count && (path[count - 1] == '\n' || path[count - 1] == '\r'))
		path[--count] = '\0';

	filp = filp_open(path, O_RDONLY | O_CLOEXEC, 0);
	if (IS_ERR(filp))
		return PTR_ERR(filp);
	buf = vmalloc(MD1_FILTER_MAX);
	if (!buf) {
		fput(filp);
		return -ENOMEM;
	}
	while (total < MD1_FILTER_MAX) {
		n = kernel_read(filp, buf + total, MD1_FILTER_MAX - total, &pos);
		if (n <= 0)
			break;
		total += n;
	}
	fput(filp);
	if (total <= 0) {
		ret = total ? (int)total : -EIO;
		goto out;
	}
	pr_info("md1_cldma: filter tx %s: %zd bytes\n", path, total);
	for (n = 0; n < total; n += 1024) {
		size_t len = min_t(size_t, 1024, total - n);

		ret = md1_log_chunk_tx(c, MD1_LOG_TX_CH, buf + n, len);
		if (ret) {
			pr_warn("md1_cldma: filter chunk %d failed: %d\n",
				chunks, ret);
			break;
		}
		chunks++;
		msleep(5);
	}
	pr_info("md1_cldma: filter tx done: %zd bytes, %d chunks, ret=%d\n",
		total, chunks, ret);
out:
	vfree(buf);
	return ret ? ret : orig_count;
}

static const struct file_operations md1_filter_tx_fops = {
	.owner = THIS_MODULE,
	.write = md1_filter_tx_write,
	.llseek = default_llseek,
};

ATTRIBUTE_GROUPS(md1_cldma);

static int md1_cldma_probe(struct platform_device *pdev)
{
	struct md1_cldma *c;
	int i, ret;

	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = &pdev->dev;

	pdev->dev.coherent_dma_mask = DMA_BIT_MASK(32);
	c->mdlog_mode = md1_mdlog_mode;
	ret = dma_set_mask(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* The stock reg windows overlap, so devm_ioremap_resource() would
	 * refuse the second claim.  Map them directly instead. */
	for (i = 0; i < W_NUM; i++) {
		struct resource *r = platform_get_resource(pdev, IORESOURCE_MEM, i);

		if (!r)
			return -ENODEV;
		c->win[i] = devm_ioremap(&pdev->dev, r->start, resource_size(r));
		if (!c->win[i])
			return -ENOMEM;
	}
	/* The fallback device only carries the CLDMA IRQ; CCIF/MD_WDT are
	 * deliberately not requested in this bring-up stage. */
	{
		int nr_irq = pdev->dev.of_node ? 3 : 1;

		for (i = 0; i < nr_irq; i++) {
			c->irq[i] = platform_get_irq(pdev, i);
			if (c->irq[i] < 0)
				return c->irq[i];
		}
	}
	if (pdev->dev.of_node) {
		of_property_read_u32(pdev->dev.of_node, "mediatek,md_id", &c->md_id);
		of_property_read_u32(pdev->dev.of_node, "mediatek,cldma_capability",
				     &c->capability);
		of_property_read_u32(pdev->dev.of_node, "mediatek,md_smem_size",
				     &c->smem_size);
	} else {
		/* Fallback device created from the stock DTB values. */
		c->md_id = 0;
		c->capability = CLDMA_QUEUE_NUM;
		c->smem_size = 0x100000;
	}

	c->pool = dma_pool_create("md1-cldma-gpd", &pdev->dev,
				  sizeof(struct md1_gpd_tx), 16, 0);
	if (!c->pool)
		return -ENOMEM;
	spin_lock_init(&c->seq_lock);

	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		ret = md1_ring_alloc(c, &c->tx[i], true, i);
		if (ret)
			goto err_rings;
		ret = md1_ring_alloc(c, &c->rx[i], false, i);
		if (ret)
			goto err_rings;
	}

	c->wq = alloc_workqueue("md1_cldma", WQ_UNBOUND | WQ_MEM_RECLAIM, 2);
	if (!c->wq) {
		ret = -ENOMEM;
		goto err_rings;
	}
	INIT_WORK(&c->tx_work, md1_tx_work);
	INIT_WORK(&c->rx_work, md1_rx_work);
	INIT_DELAYED_WORK(&md1_mdlog_work, md1_mdlog_work_fn);

	/* Stock DTB declares CLDMA IRQ as LEVEL_HIGH.  The fallback device has
	 * no of_node, so the trigger must be supplied here explicitly. */
	ret = devm_request_irq(&pdev->dev, c->irq[0], md1_cldma_isr,
			       IRQF_TRIGGER_HIGH, "md1-cldma", c);

	if (pdev->dev.of_node) {
		ret = devm_request_irq(&pdev->dev, c->irq[1], md1_ccif_isr,
				       0, "md1-ccif", c);
		if (ret)
			dev_warn(&pdev->dev, "CCIF irq request failed: %d\n",
				 ret);
		ret = devm_request_irq(&pdev->dev, c->irq[2], md1_md_wdt_isr,
				       0, "md1-wdt", c);
		if (ret)
			dev_warn(&pdev->dev, "MD WDT irq request failed: %d\n",
				 ret);
	}
	if (ret) {
		dev_err(&pdev->dev, "cannot request CLDMA irq %u (%d)\n",
			c->irq[0], ret);
		goto err_wq;
	}

	c->rx_hook[0].cb = md1_ctrl_debug_cb;
	c->rx_hook[0].priv = c;
	for (i = 1; i < CLDMA_QUEUE_NUM; i++) {
		c->rx_hook[i].cb = md1_rx_log_cb;
		c->rx_hook[i].priv = c;
	}
	/* Queue 1 carries UART2 (AT), RPC and others: demultiplex it. */
	c->rx_hook[1].cb = md1_q1_demux_cb;
	c->rx_hook[1].priv = c;
	c->rx_hook[2].cb = md1_q2_debug_cb;
	c->rx_hook[2].priv = c;

	platform_set_drvdata(pdev, c);
	md1_cldma_ctrl = c;
	/* Pre-map the shared memory so the CCIF ISR can read the sequence
	 * error status without calling vmalloc from interrupt context.
	 * The whole exception region is mapped: the panic path saves it. */
	c->smem = memremap(MD1_SMEM_BASE, MD1_SMEM_EXC_SIZE, MEMREMAP_WB);
	if (!c->smem) {
		dev_warn(&pdev->dev, "cannot map shared memory for ISR\n");
	} else if (!memcmp(c->smem, "CCCIEDBG", 8)) {
		char file[65], shortf[33];

		memcpy(file, (u8 *)c->smem + 0xa40, 64);
		file[64] = 0;
		memcpy(shortf, (u8 *)c->smem + 0xb40, 32);
		shortf[32] = 0;
		dev_err(&pdev->dev,
			"previous MD assert: %s (%s)\n", file, shortf);
	}

	{
		phys_addr_t base = md1_image_base();
		size_t size = md1_image_size();

		if (base && size > 0x8000) {
			char magic[9] = {};

			c->crash = ioremap(base + size - 0x4000, 0x4000);
			if (c->crash) {
				memcpy_fromio(magic, c->crash, 8);
				magic[8] = 0;
				dev_info(&pdev->dev,
					 "crash log at 0x%llx magic=%s\n",
					 (unsigned long long)(base + size - 0x4000),
					 magic);
			}
		}
	}
	ret = device_add_groups(&pdev->dev, md1_cldma_groups);
	if (ret)
		goto err_wq;
	if (!md1_q2_buf)
		md1_q2_buf = vzalloc(MD1_Q2_BUF_SIZE);
	if (md1_q2_buf) {
		debugfs_create_file("md1_q2", 0400, NULL, NULL, &md1_q2_fops);
		debugfs_create_file("md1_q2_ctrl", 0600, NULL, NULL,
				    &md1_q2_ctrl_fops);
		debugfs_create_file("md1_filter_tx", 0200, NULL, NULL,
				    &md1_filter_tx_fops);
	}

	dev_info(&pdev->dev, "MD1 CLDMA ready: md_id=%u capability=%u\n",
		 c->md_id, c->capability);
	return 0;

err_wq:
	destroy_workqueue(c->wq);
err_rings:
	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		md1_ring_free(c, &c->tx[i], true);
		md1_ring_free(c, &c->rx[i], false);
	}
	dma_pool_destroy(c->pool);
	return ret;
}

static int md1_cldma_remove(struct platform_device *pdev)
{
	struct md1_cldma *c = platform_get_drvdata(pdev);
	int i;

	if (!c)
		return 0;
	device_remove_groups(&pdev->dev, md1_cldma_groups);
	mutex_lock(&md1_cldma_api_lock);
	if (md1_cldma_ctrl == c)
		md1_cldma_ctrl = NULL;
	mutex_unlock(&md1_cldma_api_lock);
	if (c->started)
		md1_cldma_stop_locked(c);
	if (c->irq[0] >= 0)
		devm_free_irq(&pdev->dev, c->irq[0], c);
	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		md1_ring_free(c, &c->tx[i], true);
		md1_ring_free(c, &c->rx[i], false);
	}
	for (i = 0; i < MD1_FS_REASM_PORTS; i++) {
		kfree(md1_fs_reasm[i].buf);
		md1_fs_reasm[i].buf = NULL;
		md1_fs_reasm[i].len = 0;
	}
	if (c->wq)
		destroy_workqueue(c->wq);
	if (c->pool)
		dma_pool_destroy(c->pool);
	if (c->smem)
		memunmap(c->smem);
	if (c->crash)
		iounmap(c->crash);
	return 0;
}

static const struct of_device_id md1_cldma_of_ids[] = {
	{ .compatible = "mediatek,mdcldma" },
	{ },
};
MODULE_DEVICE_TABLE(of, md1_cldma_of_ids);

static struct platform_driver md1_cldma_driver = {
	.probe = md1_cldma_probe,
	.remove = md1_cldma_remove,
	.driver = {
		.name = "md1-cldma",
		.of_match_table = md1_cldma_of_ids,
	},
};

static int __init md1_cldma_init(void)
{
	struct irq_data *timer_irq = irq_get_irq_data(10); /* GICv2 arch timer */
	struct irq_fwspec fwspec = {
		.param_count = 3,
		.param = { 0, 222, 4 }, /* GIC_SPI 222, IRQ_TYPE_LEVEL_HIGH */
	};
	unsigned int cldma_virq;
	struct resource res[] = {
		DEFINE_RES_MEM(0x10014000, 0x1000),
		DEFINE_RES_MEM(0x10015000, 0x1000),
		DEFINE_RES_MEM(0x1021b000, 0x1000),
		DEFINE_RES_MEM(0x1021c000, 0x1000),
		DEFINE_RES_MEM(0x10209000, 0x1000),
		DEFINE_RES_MEM(0x1020a000, 0x1000),
		DEFINE_RES_IRQ(0),
	};
	struct device_node *np;
	int ret;

	/* The fallback device has no of_node, so create a mapping for the
	 * stock GIC SPI 222 (LEVEL_HIGH) directly. */
	if (timer_irq && timer_irq->domain)
		fwspec.fwnode = timer_irq->domain->fwnode;
	cldma_virq = irq_create_fwspec_mapping(&fwspec);
	if (!cldma_virq) {
		pr_err("md1_cldma: cannot map CLDMA hwirq 222\n");
		return -ENODEV;
	}
	res[6].start = res[6].end = cldma_virq;

	ret = platform_driver_register(&md1_cldma_driver);
	if (ret)
		return ret;

	/* If the kernel DT has no mdcldma node yet, create one from the stock
	 * DTB so the driver can be tested without reflashing the DTB.
	 */
	np = of_find_compatible_node(NULL, NULL, "mediatek,mdcldma");
	if (np) {
		of_node_put(np);
		return 0;
	}

	md1_cldma_fallback = platform_device_alloc("md1-cldma", -1);
	if (!md1_cldma_fallback) {
		platform_driver_unregister(&md1_cldma_driver);
		return -ENOMEM;
	}
	ret = platform_device_add_resources(md1_cldma_fallback, res,
					    ARRAY_SIZE(res));
	if (ret)
		goto err_free;
	ret = platform_device_add(md1_cldma_fallback);
	if (ret)
		goto err_free;

	pr_info("md1_cldma: using fallback platform device (stock DTB values)\n");
	return 0;

err_free:
	platform_device_put(md1_cldma_fallback);
	md1_cldma_fallback = NULL;
	platform_driver_unregister(&md1_cldma_driver);
	return ret;
}

static void __exit md1_cldma_exit(void)
{
	if (md1_cldma_fallback)
		platform_device_unregister(md1_cldma_fallback);
	platform_driver_unregister(&md1_cldma_driver);
}

module_init(md1_cldma_init);
module_exit(md1_cldma_exit);

MODULE_AUTHOR("MEIZU mainline port");
MODULE_DESCRIPTION("MT6755 MD1 CLDMA transport (bring-up)");
MODULE_LICENSE("GPL");
