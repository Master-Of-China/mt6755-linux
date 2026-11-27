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
#define CLDMA_RING_SIZE		16
#define CLDMA_PKT_SIZE		2048

#define CLDMA_GPD_FLAG_HWO	0x01
#define CLDMA_GPD_FLAG_BDP	0x02
#define CLDMA_GPD_FLAG_IOC	0x80

#define CLDMA_INT_DONE		0x000000ff
#define CLDMA_INT_ERROR		0x00ff0000

#define TQSAR(q)	(CLDMA_AP_UL_START_ADDR_0 + (4 * (q)))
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
#define KERN_EMI_BASE		0x40000000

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
#define MD1_BANK0_MAP0		0x300
#define MD1_BANK0_MAP1		0x304
#define MD1_BANK4_MAP0		0x310
#define MD1_BANK4_MAP1		0x314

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

	/* Stock cldma_reset(): enable AP OUT DMA, split mode, no checksum. */
	writel(readl(ao + CLDMA_AP_SO_CFG) | 0x5, ao + CLDMA_AP_SO_CFG);
	writel(readl(ao + CLDMA_AP_BUS_CFG) | 0x2, ao + CLDMA_AP_BUS_CFG);
	writel(0, pdn + CLDMA_AP_UL_CHECKSUM_EN);
	writel(0, ao + CLDMA_AP_SO_CHECKSUM_EN);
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
	[12] = 1, /* MISC_INFO_C2K */
	[13] = 3, /* MD_IMAGE_START_MEMORY: OPTIONAL_SUPPORT */
};

static void md1_send_runtime_data(const u8 *md_features)
{
	struct md1_ccci_header *h;
	struct md1_ap_query *q;
	struct sk_buff *skb;
	u8 *rt = md1_image_virt();
	size_t len = sizeof(*h) + sizeof(*q);
	int i;

	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return;
	h = skb_put(skb, sizeof(*h));
	memset(h, 0, sizeof(*h));
	h->data[0] = 0;
	h->data[1] = len;
	h->channel = 1; /* CCCI_CONTROL_TX */
	h->reserved = 0x5555ffff; /* MD_INIT_CHK_ID */

	q = skb_put(skb, sizeof(*q));
	memset(q, 0, sizeof(*q));
	q->head_pattern = 0x43434349; /* AP_FEATURE_QUERY_PATTERN */
	q->tail_pattern = 0x43434349;
	q->share_memory_support = 1;
	/* Stock: smem_region(0x200000) = exception 0x10000 + runtime 0x1000
	 * at MD view 0x04000000. */
	q->ap_runtime_data_addr = 0x04010000;
	q->ap_runtime_data_size = 0x800;
	q->md_runtime_data_addr = 0x04010800;
	q->md_runtime_data_size = 0x800;
	q->set_md_mpu_start_addr = 0x04000000;
	q->set_md_mpu_total_size = 0x200000;

	if (!md_features)
		return;
	if (rt) {
		rt += 0x04010000; /* AP runtime data at MD view 0x04010000 */
		memset(rt, 0, 0x800);
	}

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
			if (md_ver >= 0)
				resp = 2;
		}
		q->feature_set[i].support_mask = resp;
		q->feature_set[i].version = 0;
		f.support_info.support_mask = resp;

		if (resp != 2)
			continue;

		switch (i) {
		case 0: /* BOOT_INFO */
			f.data_len = 16; /* sizeof(struct ccci_runtime_boot_info) */
			data[0] = 0; /* CCCI_CONTROL_RX */
			data[1] = 0; /* NORMAL_BOOT_ID */
			break;
		case 1: /* EXCEPTION_SHARE_MEMORY */
		case 4: /* MD1MD3_SHARE_MEMORY */
		case 13: /* MD_IMAGE_START_MEMORY */
		{
			struct md1_runtime_shm *s = (void *)data;

			f.data_len = sizeof(*s);
			s->addr = (i == 13) ? 0 : (i == 1 ? 0x04000000 : 0x04200000);
			s->size = (i == 13) ? 0xff5904 : (i == 1 ? 0x10000 : 0x200000);
			break;
		}
		case 5: /* HIF_DMA_REMAP */
		case 6: /* RTC_32K_LESS */
		case 8: /* GPS_COCLOCK */
			f.data_len = 16;
			break;
		case 7: /* RANDOM_SEED */
			f.data_len = 16;
			get_random_bytes(&data[0], 4);
			break;
		case 9: /* SBP_ID */
			f.data_len = 16;
			break;
		case 10: /* CCCI: FEATURE_SEQ_CHECK_EN | FEATURE_POLL_MD_EN */
			f.data_len = 16;
			data[0] = 0x3;
			break;
		default:
			f.data_len = 0;
			break;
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

	pr_info("md1_cldma: sending runtime data v2 (%zu bytes)\n", len);
	md1_cldma_send_skb(0, skb, HZ);
}

static void md1_ctrl_debug_cb(struct sk_buff *skb, void *priv)
{
	u32 *w = (void *)skb->data;
	int n = min_t(int, skb->len, 32);
	int i;

	pr_info("md1_cldma: CTRL rx %d bytes:", skb->len);
	for (i = 0; i < n / 4; i++)
		pr_cont(" %08x", w[i]);
	pr_cont("\n");

	if (skb->len >= 88 && w[0] == 0xffffffff && w[1] == 0 &&
	    w[3] == 0x5555ffff)
		md1_send_runtime_data((u8 *)skb->data + 20);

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

/* Subset of stock md1_pll_on(): enable MDPLL1 from the APMIXED side. */
static void md1_pll_on(struct md1_cldma *c)
{
	void __iomem *ap = c->win[W_AP_CCIF]; /* APMIXED at 0x10209000 */
	u32 v;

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
	mask = (1u << CLDMA_QUEUE_NUM) - 1;

	for (i = 0; i < CLDMA_QUEUE_NUM; i++) {
		writel(c->tx[i].req[0].gpd_addr, pdn + TQSAR(i));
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
	if (c) {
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

static void md1_set_mem_remap(phys_addr_t base, size_t size)
{
	void __iomem *infra = ioremap(INFRA_AO_BASE, 0x1000);
	u32 des, invalid, bank0[2], bank4[2];
	u64 smem_offset = 0x04000000; /* shared memory is 64 MiB into the MD image region */
	u64 remainder;

	if (!infra)
		return;
	/* is_4g_memory_size_support() == 0 on MT6755 */
	des = (u32)(base - KERN_EMI_BASE);
	invalid = (u32)ALIGN(base + size + smem_offset, 0x2000000);

	bank0[0] = ((des >> 24) | 0x1) & 0xff;
	bank0[0] += (((des + 0x2000000 * 1) >> 16) | (1 << 8)) & 0xff00;
	bank0[0] += (((des + 0x2000000 * 2) >> 8) | (1 << 16)) & 0xff0000;
	bank0[0] += (((des + 0x2000000 * 3) >> 0) | (1 << 24)) & 0xff000000;
	bank0[1] = (((des + 0x2000000 * 4) >> 24) | 0x1) & 0xff;
	bank0[1] += (((des + 0x2000000 * 5) >> 16) | (1 << 8)) & 0xff00;
	bank0[1] += (((des + 0x2000000 * 6) >> 8) | (1 << 16)) & 0xff0000;
	bank0[1] += (((des + 0x2000000 * 7) >> 0) | (1 << 24)) & 0xff000000;

	remainder = smem_offset % 0x2000000;
	{
		u32 sdes = (u32)((base + (smem_offset - remainder)) - KERN_EMI_BASE);

		bank4[0] = ((sdes >> 24) | 0x1) & 0xff;
		bank4[0] += (((sdes + 0x2000000 * 1) >> 16) | (1 << 8)) & 0xff00;
		bank4[0] += (((sdes + 0x2000000 * 2) >> 8) | (1 << 16)) & 0xff0000;
		bank4[0] += (((sdes + 0x2000000 * 3) >> 0) | (1 << 24)) & 0xff000000;
		bank4[1] = (((sdes + 0x2000000 * 4) >> 24) | 0x1) & 0xff;
		bank4[1] += (((invalid + 0x2000000 * 5) >> 16) | (1 << 8)) & 0xff00;
		bank4[1] += (((invalid + 0x2000000 * 6) >> 8) | (1 << 16)) & 0xff0000;
		bank4[1] += (((invalid + 0x2000000 * 7) >> 0) | (1 << 24)) & 0xff000000;
	}

	writel(bank0[0], infra + MD1_BANK0_MAP0);
	writel(bank0[1], infra + MD1_BANK0_MAP1);
	writel(bank4[0], infra + MD1_BANK4_MAP0);
	writel(bank4[1], infra + MD1_BANK4_MAP1);
	iounmap(infra);
}

static int md1_boot_modem(struct md1_cldma *c)
{
	void __iomem *bpi, *rgu, *l1rgu, *bootvec;
	int ret;

	ret = md1_image_load();
	if (ret)
		return ret;

	/* Stock md_cd_power_on() BPI setting. */
	bpi = ioremap(0x1021f600, 0x20);
	if (bpi) {
		writel(0xffff, bpi + 0x10);
		writel(0x4, bpi + 0x08);
		iounmap(bpi);
	}

	md1_pll_on(c);
	md1_set_md_pll();
	md1_set_mem_remap(md1_image_base(), md1_image_size());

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

	c->wq = alloc_workqueue("md1_cldma", WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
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
	if (ret) {
		dev_err(&pdev->dev, "cannot request CLDMA irq %u (%d)\n",
			c->irq[0], ret);
		goto err_wq;
	}

	c->rx_hook[0].cb = md1_ctrl_debug_cb;
	c->rx_hook[0].priv = c;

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
