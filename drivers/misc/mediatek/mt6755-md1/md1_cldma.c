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
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/syscalls.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

/* Stock mt6755/cldma_reg.h.  Different from t9xx/m9xx! */
#define CLDMA_AP_SO_CFG			0x0a04
#define CLDMA_AP_SO_CHECKSUM_EN	0x0a74
#define CLDMA_AP_SO_START_ADDR_0	0x0a78
#define CLDMA_AP_SO_CURRENT_ADDR_0	0x0a98
#define CLDMA_AP_SO_STATUS		0x0ab8
#define CLDMA_AP_BUS_CFG		0x0c90
#define CLDMA_AP_L2RIMR0		0x0c58
#define CLDMA_AP_L2RIMCR0		0x0c60
#define CLDMA_AP_L2RIMSR0		0x0c6c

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
#define CLDMA_AP_CHNL_IDLE		0x04b0
#define CLDMA_AP_CLDMA_IP_BUSY		0x04b4

#define CLDMA_QUEUE_NUM		6
#define CLDMA_RING_SIZE		32
#define CLDMA_PKT_SIZE		2048

#define CLDMA_GPD_FLAG_HWO	0x01
#define CLDMA_GPD_FLAG_BDP	0x02
#define CLDMA_GPD_FLAG_IOC	0x80

#define CLDMA_INT_DONE		0x000000ff
#define CLDMA_INT_ERROR		0x00ff0000

#define TQSAR(q)	(CLDMA_AP_UL_START_ADDR_0 + (4 * (q)))
#define TQSABAK(q)	(0x0804 + (4 * (q))) /* CLDMA_AP_UL_START_ADDR_BK_0 */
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
#define MD1_SMEM_SIZE		0x150000
#define MD1_SMEM_MD_VIEW	0x40000000
#define MD1_SMEM_EXC_OFFSET	0x00000
#define MD1_SMEM_EXC_SIZE	0x10000
#define MD1_SMEM_RT_OFFSET	0x10000
#define MD1_SMEM_RT_AP_SIZE	0x800
#define MD1_SMEM_RT_MD_SIZE	0x800

extern int md1_image_load(void);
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
	int q_len;
	u8 q_features[64];
	bool have_query;
	md1_cldma_rx_cb_t q1_cb;
	void *q1_priv;
	bool started;
};

static void md1_tx_work(struct work_struct *work);
static void md1_rx_work(struct work_struct *work);
int md1_cldma_send_skb(unsigned int queue, struct sk_buff *skb,
		       unsigned long timeout);

static struct md1_cldma *md1_cldma_ctrl;
static DEFINE_MUTEX(md1_cldma_api_lock);
static struct platform_device *md1_cldma_fallback;

static struct md1_cldma *to_cldma_from_work(struct work_struct *work, bool tx)
{
	if (tx)
		return container_of(work, struct md1_cldma, tx_work);
	return container_of(work, struct md1_cldma, rx_work);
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
}

static void md1_rx_refill(struct md1_cldma *c, struct md1_ring *ring,
			  unsigned int queue)
{
	unsigned long flags;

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

		writel(1 << queue, c->win[W_PDN_AP] + CLDMA_AP_SO_RESUME_CMD);
	}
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
	[4]  = 2, /* MD1MD3_SHARE_MEMORY (FEATURE_MD1MD3_SHARE_MEM) */
	[5]  = 2, /* MISC_INFO_HIF_DMA_REMAP */
	[6]  = 1, /* MISC_INFO_RTC_32K_LESS */
	[7]  = 2, /* MISC_INFO_RANDOM_SEED_NUM */
	[8]  = 2, /* MISC_INFO_GPS_COCLOCK */
	[9]  = 2, /* MISC_INFO_SBP_ID */
	[10] = 2, /* MISC_INFO_CCCI */
	[11] = 1, /* MISC_INFO_CLIB_TIME */
	[12] = 1, /* MISC_INFO_C2K: MD3 is not booted */
	[13] = 3, /* MD_IMAGE_START_MEMORY: OPTIONAL_SUPPORT */
	[14] = 1, /* CCISM_SHARE_MEMORY */
	[15] = 1, /* CCB_SHARE_MEMORY */
	[16] = 1, /* DHL_RAW_SHARE_MEMORY */
	[17] = 1, /* DT_NETD_SHARE_MEMORY */
	[18] = 1, /* DT_USB_SHARE_MEMORY */
	[19] = 2, /* EE_AFTER_EPOF */
	[20] = 2, /* CCMNI_MTU */
	[21] = 1, /* MISC_INFO_CUSTOMER_VAL */
};

/* The modem enables sequence checking (feature 10 = SEQ_CHECK) and verifies
 * every AP->MD packet: seq_num must advance per channel and assert_bit marks
 * the single-task boot phase. */
static u32 md1_chword(struct md1_cldma *c, unsigned int ch)
{
	u16 seq = c->seq_out[ch & 63]++;

	return (ch & 0xffffu) | ((u32)(seq & 0x7fffu) << 16) | 0x80000000u;
}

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
	q->set_md_mpu_total_size = MD1_SMEM_SIZE;

	md1_cldma_send_skb(0, skb, 0);
}

static void md1_send_runtime_data(struct md1_cldma *c, const u8 *md_features)
{
	u8 *rt = NULL;
	void *smem = NULL;
	int i;

	if (!md_features)
		return;

	smem = memremap(MD1_SMEM_BASE, MD1_SMEM_SIZE, MEMREMAP_WC);
	if (smem) {
		rt = (u8 *)smem + MD1_SMEM_RT_OFFSET;
		memset(rt, 0, MD1_SMEM_RT_AP_SIZE);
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
		u8 resp = 1; /* NOT_SUPPORT */
		struct md1_runtime_feature f;
		u32 data[4] = { };

		memset(&f, 0, sizeof(f));
		f.feature_id = i;
		if (md_mask == 2 || md_mask == 0) {
			resp = md_mask;
		} else if (md_mask == 3) {
			if (md_ver == 0 && md1_ap_support[i] >= 2)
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
				data[1] = 0; /* NORMAL_BOOT_ID */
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
					/* MD3 is not booted by this driver yet */
					sh->addr = 0;
					sh->size = 0;
				} else {
					sh->addr = MD1_MD_IMAGE_BASE;
					sh->size = MD1_MD_IMAGE_PAYLOAD;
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
				data[1] = 0;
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
		pr_info("md1_cldma: runtime data written at 0x%x\n",
			MD1_SMEM_BASE + MD1_SMEM_RT_OFFSET);
		memunmap(smem);
	}
	md1_send_runtime_query(c);
}

#define CCCI_CH_UART2_RX	10
#define CCCI_CH_FS_RX		14
#define CCCI_CH_RPC_RX		32
#define CCCI_CH_RPC_TX		33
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

static void md1_ccif_wakeup(struct md1_cldma *c)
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

			if (want > 1800)
				want = 1800;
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
	100, /* DEBOUNCETIME: 0x186a0 us / 1000 */
	0,   /* POLARITY: IRQ_TYPE_LEVEL_LOW -> 0 */
	0,   /* SENSITIVITY: -> 0 */
	0,   /* SOCKETTYPE */
	0,   /* DEDICATEDEN */
	1,   /* SRCPIN */
};

static void md1_rpc_reply(struct md1_cldma *c, struct sk_buff *skb)
{
	struct md1_ccci_header *h = (void *)skb->data;
	const size_t len = 16 + 4 + 4 + 2 * (4 + 4);
	struct sk_buff *out;
	u32 op_id = 0, para_num = 0, type = 0, val = 0xFFFFFFFFu;
	u32 off, plen, chword;
	u8 *o;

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
			if (i == para_num - 1 && plen >= 4 && off + 4 <= skb->len)
				memcpy(&type, skb->data + off, 4);
			off += (plen + 3) & ~3u;
		}
	}

	if (op_id == 0x4005 && type < 7)
		val = md1_eint_attr[type];

	out = alloc_skb(len, GFP_ATOMIC);
	if (!out) {
		dev_kfree_skb(skb);
		return;
	}
	o = skb_put(out, len);
	memset(o, 0, len);
	*(u32 *)(o + 0) = 0;
	*(u32 *)(o + 4) = len;
	/* Stock reuses the request buffer, so seq_num/assert_bit survive and
	 * only the channel is replaced. */
	chword = md1_chword(c, CCCI_CH_RPC_TX);
	*(u32 *)(o + 8) = chword;
	*(u32 *)(o + 12) = h->reserved;
	*(u32 *)(o + 16) = op_id | RPC_API_RESP_ID;
	*(u32 *)(o + 20) = 2;		/* ret + value */
	*(u32 *)(o + 24) = 4;
	*(u32 *)(o + 28) = (val == 0xFFFFFFFFu) ? 0xFFFFFFFFu : 0;
	*(u32 *)(o + 32) = 4;
	*(u32 *)(o + 36) = val;

	pr_info("md1_cldma: rpc op=0x%x type=%u val=0x%x\n", op_id, type, val);
	md1_dump_tx("rpc", o, len);
	dev_kfree_skb(skb);
	{
		int ret = md1_cldma_send_skb(1, out, 0);

		if (ret)
			pr_err("md1_cldma: rpc reply not sent: %d\n", ret);
	}
}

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
	if (h->channel == CCCI_CH_RPC_RX) {
		md1_rpc_reply(c, skb);
		return;
	}
	if (h->channel == CCCI_CH_FS_RX) {
		md1_fs_reply(c, skb);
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

static void md1_rx_log_cb(struct sk_buff *skb, void *priv){
	struct md1_ccci_header *h = (void *)skb->data;

	if (skb->len >= sizeof(*h))
		pr_info("md1_cldma: rx ch=%u seq=%u len=%u d0=%08x d1=%08x\n",
			h->channel, h->seq_num, skb->len, h->data[0], h->data[1]);
	else
		pr_info("md1_cldma: rx short len=%u\n", skb->len);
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

static void md1_ctrl_debug_cb(struct sk_buff *skb, void *priv)
{
	struct md1_cldma *c = priv;
	u32 *w = (void *)skb->data;
	int n = min_t(int, skb->len, 128);
	int i;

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

	dev_kfree_skb(skb);
}

static void md1_tx_work(struct work_struct *work)
{
	struct md1_cldma *c = to_cldma_from_work(work, true);
	int i;

	for (i = 0; i < CLDMA_QUEUE_NUM; i++)
		md1_tx_collect(c, &c->tx[i], i);
}

static void md1_rx_work(struct work_struct *work)
{
	struct md1_cldma *c = to_cldma_from_work(work, false);
	int i;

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

static irqreturn_t md1_ccif_isr(int irq, void *data)
{
	struct md1_cldma *c = data;
	u32 ch = readl(c->win[W_AP_CCIF] + APCCIF_RCHNUM);

	writel(ch, c->win[W_AP_CCIF] + APCCIF_ACK);
	pr_info_ratelimited("md1_cldma: ccif irq ch=0x%x acked\n", ch);

	/* MD exception flow: the modem waits for these handshake acks,
	 * otherwise it keeps re-raising the level IRQ. */
	if (ch & (1 << 1))	/* D2H_EXCEPTION_INIT */
		md1_ccif_send(c, 1);	/* H2D_EXCEPTION_ACK */
	if (ch & (1 << 3))	/* D2H_EXCEPTION_CLEARQ_DONE */
		md1_ccif_send(c, 2);	/* H2D_EXCEPTION_CLEARQ_ACK */
	if (ch & (1 << 6)) {	/* AP_MD_SEQ_ERROR */
		void *sm = memremap(MD1_SMEM_BASE, 0x1000, MEMREMAP_WB);

		if (sm) {
			pr_err("md1_cldma: MD seq error, smem[0x34]=0x%x\n",
			       *(u32 *)((u8 *)sm + 0x34));
			memunmap(sm);
		}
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
	u32 tis, ris, mask;

	tis = readl(pdn + CLDMA_AP_L2TISAR0);
	ris = readl(pdn + CLDMA_AP_L2RISAR0);
	mask = c->capability ? c->capability : CLDMA_QUEUE_NUM;
	if (mask > CLDMA_QUEUE_NUM)
		mask = CLDMA_QUEUE_NUM;
	mask = (1u << mask) - 1;
	tis &= mask | (CLDMA_INT_ERROR & (mask << 16));
	ris &= mask | (CLDMA_INT_ERROR & (mask << 16));

	if (!tis && !ris)
		return IRQ_NONE;

	writel(tis, pdn + CLDMA_AP_L2TISAR0);
	writel(ris, pdn + CLDMA_AP_L2RISAR0);

	if (tis & CLDMA_INT_DONE)
		queue_work(c->wq, &c->tx_work);
	if (ris & CLDMA_INT_DONE)
		queue_work(c->wq, &c->rx_work);
	if (tis & CLDMA_INT_ERROR)
		c->tx[0].errors++;
	if (ris & CLDMA_INT_ERROR)
		c->rx[0].errors++;

	return IRQ_HANDLED;
}

/* Subset of stock md1_pll_on(): enable MDPLL1 from the APMIXED side.
 * APMIXED is at 0x1000c000; 0x10209000 is the AP CCIF and must not be
 * touched here. */
static void md1_pll_on(struct md1_cldma *c)
{
	void __iomem *ap = ioremap(0x1000c000, 0x1000);
	u32 v;

	if (!ap)
		return;

	writel(0x2e8, ap + 0x2c8);
	v = readl(ap + 0x2c8);
	writel(v | 0x1, ap + 0x2c8);
	v = readl(ap + 0x0);
	writel(v | (1 << 1), ap + 0x0);
	udelay(200);
	v = readl(ap + 0x2c8);
	v &= ~0x1;
	v &= ~0x80;
	v &= ~(1 << 9);
	writel(v, ap + 0x2c8);
	iounmap(ap);
}

static int md1_cldma_start_locked(struct md1_cldma *c)
{
	void __iomem *pdn = c->win[W_PDN_AP];
	void __iomem *ao = c->win[W_AO_AP];
	u32 mask;
	int i;

	if (c->started)
		return -EBUSY;

	md1_pll_on(c);

	/* Stock md_cd_power_on(): enable MD1 source clock in infracfg_ao. */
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

	md1_hw_reset(c);
	md1_ccif_init(c);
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
	/* Mask everything, then unmask DONE|ERROR for our six queues. */
	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, ao + CLDMA_AP_L2RIMSR0);
	writel(mask | (mask << 16), pdn + CLDMA_AP_L2TIMCR0);
	writel(mask | (mask << 16), ao + CLDMA_AP_L2RIMCR0);

	c->started = true;
	/* The runtime query is sent once, when the modem asks for it:
	 * sending it earlier makes the AP sequence counter advance on a
	 * packet the modem never receives (=> AP_MD_SEQ_ERROR at HS2). */
	return 0;
}

static void md1_cldma_stop_locked(struct md1_cldma *c)
{
	void __iomem *pdn = c->win[W_PDN_AP];

	writel(0xffffffff, pdn + CLDMA_AP_L2TIMSR0);
	writel(0xffffffff, c->win[W_AO_AP] + CLDMA_AP_L2RIMSR0);
	writel(0x7f, pdn + CLDMA_AP_UL_STOP_CMD);
	writel(0x7f, pdn + CLDMA_AP_SO_STOP_CMD);
	c->started = false;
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
	if (!c || !c->started) {
		mutex_unlock(&md1_cldma_api_lock);
		dev_kfree_skb(skb);
		return -ENODEV;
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

	/* md1_pll_on_1(): MD PLL into software mode, clock gate off. */
	v = readl(clk + 0x20); writel(v | (1 << 26), clk + 0x20);
	v = readl(top + 0x10); writel(v | (1 << 16), top + 0x10);
	v = readl(top + 0x14); writel(v | (1 << 16), top + 0x14);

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

	/* md1_pll_on_2(): hand PLL control back to hardware. */
	v = readl(top + 0x10); writel(v & ~(1 << 16), top + 0x10);
	v = readl(top + 0x14); writel(v & ~(1 << 16), top + 0x14);
	v = readl(clk + 0x20); writel(v & ~(1 << 26), clk + 0x20);

out:
	if (clk) iounmap(clk);
	if (top) iounmap(top);
	if (peri) iounmap(peri);
	if (sysclk) iounmap(sysclk);
	if (l1) iounmap(l1);
	if (dcm) iounmap(dcm);
}

static int md1_boot_modem(struct md1_cldma *c)
{
	void __iomem *bpi, *rgu, *l1rgu, *bootvec;

	/* LK already loaded the MD1 image and programmed the bank remap
	 * (ccci_md0 at 0x8c000000, ccci_share_mem at 0x96000000).  Touching
	 * either from here would fight the bootloader, so only the power-on
	 * tail is repeated: PMIC, PLL, WDT keys and the boot vector. */

	/* Stock md_cd_power_on() BPI setting. */
	bpi = ioremap(0x1021f600, 0x20);
	if (bpi) {
		writel(0xffff, bpi + 0x10);
		writel(0x4, bpi + 0x08);
		iounmap(bpi);
	}

	md1_pll_on(c);
	md1_set_md_pll();

	rgu = ioremap(MD_RGU_BASE, 0x40);
	l1rgu = ioremap(L1_RGU_BASE, 0x40);
	if (rgu) { writel(WDT_MD_MODE_KEY, rgu); iounmap(rgu); }
	if (l1rgu) { writel(L1_WDT_MD_MODE_KEY, l1rgu); iounmap(l1rgu); }

	/* md_cd_let_md_go(): make boot vector take effect. */
	bootvec = ioremap(MD_BOOT_VECTOR_EN, 4);
	if (!bootvec)
		return -ENOMEM;
	writel(1, bootvec);
	iounmap(bootvec);
	pr_info("md1_cldma: MD1 boot vector released\n");
	return 0;
}

static ssize_t info_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct md1_cldma *c = dev_get_drvdata(dev);

	return sysfs_emit(buf,
		"compatible=mediatek,mdcldma md_id=%u capability=%u smem_size=0x%x\n"
		"irq=%u,%u,%u started=%c\n",
		c->md_id, c->capability, c->smem_size,
		c->irq[0], c->irq[1], c->irq[2],
		c->started ? 'y' : 'n');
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

static struct attribute *md1_cldma_attrs[] = {
	&info_attr.attr,
	&regs_attr.attr,
	&ring_attr.attr,
	&gpd_attr.attr,
	&start_attr.attr,
	&stop_attr.attr,
	&tx_test_attr.attr,
	&boot_attr.attr,
	&query_attr.attr,
	&resend_attr.attr,
	&poll_attr.attr,
	NULL,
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

	platform_set_drvdata(pdev, c);
	md1_cldma_ctrl = c;
	ret = device_add_groups(&pdev->dev, md1_cldma_groups);
	if (ret)
		goto err_wq;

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
	if (c->wq)
		destroy_workqueue(c->wq);
	if (c->pool)
		dma_pool_destroy(c->pool);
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
