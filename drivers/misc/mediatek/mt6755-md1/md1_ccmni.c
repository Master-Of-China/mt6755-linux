// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal CCMNI network interfaces for the MT6755 MD1 CLDMA port.
 *
 * Mirrors the stock 3.10 layout:
 *   ccmni0: tx q3 ch 22, rx q3 ch 20
 *   ccmni1: tx q3 ch 26, rx q4 ch 24
 *   ccmni2: tx q5 ch 30, rx q5 ch 28
 *   ccmni4: tx q5 ch 76, rx q5 ch 74   (IMS PDN interface id 4)
 * MTU 1500.  The modem exchanges raw IP packets preceded by the 16-byte
 * CCCI header; the stack sees Ethernet devices, so RX rebuilds a fake
 * Ethernet header exactly like port_net.c does.
 */
#include <linux/etherdevice.h>
#include <linux/if_ether.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>

extern int md1_cldma_send_skb(unsigned int queue, struct sk_buff *skb,
			      unsigned long timeout);
extern int md1_cldma_register_rx(unsigned int queue,
				 void (*cb)(struct sk_buff *skb, void *priv),
				 void *priv);
extern void md1_cldma_unregister_rx(unsigned int queue);
extern u32 md1_cldma_seq_word(unsigned int ch);

#define MD1_CCMNI_MTU		1500
#define MD1_CCCI_HDR_LEN	16
#define MD1_CCMNI_NUM		4
#define MD1_CCMNI_TXQ_MAX	1024
#define MD1_CCMNI_RXQ_NUM	7

struct md1_ccmni_desc {
	const char *name;
	u8 txq;
	u8 rxq;
	u16 tx_ch;
	u16 rx_ch;
};

static const struct md1_ccmni_desc md1_ccmni_desc[MD1_CCMNI_NUM] = {
	{ "ccmni0", 3, 3, 22, 20 },
	{ "ccmni1", 3, 4, 26, 24 },
	{ "ccmni2", 5, 5, 30, 28 },
	{ "ccmni4", 5, 5, 76, 74 },
};

struct md1_ccmni {
	struct net_device *dev;
	const struct md1_ccmni_desc *desc;
	struct sk_buff_head txq;
	struct work_struct tx_work;
};

/* ndo_start_xmit may run in softirq/RCU context (e.g. a TCP ACK generated
 * while netif_rx() drains the RX backlog).  md1_cldma_send_skb() takes the
 * sleeping CLDMA api mutex, so encapsulate and transmit from process
 * context through this per-device workqueue. */
static void md1_ccmni_tx_work(struct work_struct *work)
{
	struct md1_ccmni *cn = container_of(work, struct md1_ccmni, tx_work);
	struct net_device *dev = cn->dev;
	unsigned int queue = cn->desc->txq;
	unsigned int ch = cn->desc->tx_ch;
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&cn->txq)) != NULL) {
		unsigned int len = skb->len;
		u32 *h;

		if (len > MD1_CCMNI_MTU)
			goto drop;
		if (skb_cow_head(skb, MD1_CCCI_HDR_LEN))
			goto drop;

		/* Keep TCP ACKs on the normal data queue.  The stock DL ACK
		 * channel 64/q4 did not make it through on this modem. */
		h = (u32 *)skb_push(skb, MD1_CCCI_HDR_LEN);
		h[0] = 0;
		h[1] = skb->len;
		h[2] = md1_cldma_seq_word(ch);
		h[3] = 0;

		if (md1_cldma_send_skb(queue, skb, 0)) {
			dev->stats.tx_dropped++;
			continue;
		}
		dev->stats.tx_packets++;
		dev->stats.tx_bytes += len;
		continue;
drop:
		dev_kfree_skb(skb);
		dev->stats.tx_dropped++;
	}
}

static netdev_tx_t md1_ccmni_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct md1_ccmni *cn = netdev_priv(dev);
	unsigned long flags;

	if (skb->len > MD1_CCMNI_MTU) {
		dev_kfree_skb(skb);
		dev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	spin_lock_irqsave(&cn->txq.lock, flags);
	if (cn->txq.qlen >= MD1_CCMNI_TXQ_MAX) {
		spin_unlock_irqrestore(&cn->txq.lock, flags);
		dev_kfree_skb_any(skb);
		dev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}
	__skb_queue_tail(&cn->txq, skb);
	spin_unlock_irqrestore(&cn->txq.lock, flags);
	schedule_work(&cn->tx_work);
	return NETDEV_TX_OK;
}

static struct net_device *md1_ccmni_devs[MD1_CCMNI_NUM];

/* Several CCMNI netdevs can share one CLDMA RX queue (e.g. ccmni2 and
 * ccmni4 both use queue 5); demultiplex by the CCCI header channel. */
static void md1_ccmni_rx(struct sk_buff *skb, void *priv)
{
	unsigned int queue = (unsigned int)(uintptr_t)priv;
	u32 *w = (u32 *)skb->data;
	u16 ch;
	struct md1_ccmni *cn = NULL;
	struct net_device *dev = NULL;
	struct ethhdr *eth;
	u8 ver;
	u8 *ehdr;
	int i;

	if (skb->len < MD1_CCCI_HDR_LEN + 20) {
		pr_info_ratelimited("md1_ccmni: q%u rx short len=%u\n",
				    queue, skb->len);
		goto drop;
	}
	ch = w[2] & 0xffff;
	for (i = 0; i < MD1_CCMNI_NUM; i++) {
		if (!md1_ccmni_devs[i])
			continue;
		cn = netdev_priv(md1_ccmni_devs[i]);
		if (cn->desc->rxq == queue && cn->desc->rx_ch == ch) {
			dev = md1_ccmni_devs[i];
			break;
		}
		cn = NULL;
	}
	if (!cn) {
		pr_info_ratelimited("md1_ccmni: q%u rx no if for ch=%u len=%u\n",
				    queue, ch, skb->len);
		goto drop;
	}

	skb_pull(skb, MD1_CCCI_HDR_LEN);
	ver = skb->data[0] >> 4;
	if (ver != 4 && ver != 6) {
		dev->stats.rx_dropped++;
		pr_info_ratelimited("md1_ccmni: %s rx bad ip ver=%u len=%u\n",
				    dev->name, ver, skb->len);
		goto drop;
	}

	if (skb_headroom(skb) < ETH_HLEN &&
	    pskb_expand_head(skb, ETH_HLEN, 0, GFP_ATOMIC)) {
		dev->stats.rx_dropped++;
		goto drop;
	}

	/* Like port_net.c/ccmni.c: keep skb->data on the IP header and
	 * only build the fake Ethernet header in the headroom. */
	ehdr = skb->data - ETH_HLEN;
	eth = (struct ethhdr *)ehdr;
	memset(eth, 0, ETH_HLEN);
	memcpy(eth->h_dest, dev->dev_addr, ETH_ALEN);
	eth->h_proto = htons(ver == 6 ? ETH_P_IPV6 : ETH_P_IP);

	skb_set_mac_header(skb, -ETH_HLEN);
	skb->dev = dev;
	skb->protocol = eth->h_proto;
	skb->ip_summed = CHECKSUM_NONE;
	netif_rx(skb);

	dev->stats.rx_packets++;
	dev->stats.rx_bytes += skb->len;
	return;
drop:
	dev_kfree_skb(skb);
}

static const struct net_device_ops md1_ccmni_ops = {
	.ndo_start_xmit = md1_ccmni_xmit,
};

static void md1_ccmni_free(int n)
{
	bool unreg[MD1_CCMNI_RXQ_NUM] = {};
	int i;

	for (i = 0; i < n; i++) {
		struct net_device *dev = md1_ccmni_devs[i];

		if (!dev)
			continue;
		unregister_netdev(dev);
		{
			struct md1_ccmni *cn = netdev_priv(dev);

			cancel_work_sync(&cn->tx_work);
			skb_queue_purge(&cn->txq);
			if (!unreg[cn->desc->rxq]) {
				unreg[cn->desc->rxq] = true;
				md1_cldma_unregister_rx(cn->desc->rxq);
			}
		}
		free_netdev(dev);
		md1_ccmni_devs[i] = NULL;
	}
}

static int __init md1_ccmni_init(void)
{
	bool rx_reg[MD1_CCMNI_RXQ_NUM] = {};
	int i;

	for (i = 0; i < MD1_CCMNI_NUM; i++) {
		const struct md1_ccmni_desc *d = &md1_ccmni_desc[i];
		struct net_device *dev;
		struct md1_ccmni *cn;
		int ret;

		dev = alloc_etherdev(sizeof(*cn));
		if (!dev) {
			md1_ccmni_free(i);
			return -ENOMEM;
		}
		cn = netdev_priv(dev);
		cn->dev = dev;
		cn->desc = d;
		skb_queue_head_init(&cn->txq);
		INIT_WORK(&cn->tx_work, md1_ccmni_tx_work);

		strscpy(dev->name, d->name, IFNAMSIZ);
		dev->header_ops = NULL;
		dev->mtu = MD1_CCMNI_MTU;
		dev->tx_queue_len = 1000;
		dev->watchdog_timeo = 5 * HZ;
		dev->flags = IFF_NOARP & ~(IFF_BROADCAST | IFF_MULTICAST);
		dev->hard_header_len += MD1_CCCI_HDR_LEN;
		dev->netdev_ops = &md1_ccmni_ops;
		eth_hw_addr_random(dev);

		if (!rx_reg[d->rxq]) {
			ret = md1_cldma_register_rx(d->rxq, md1_ccmni_rx,
						    (void *)(uintptr_t)d->rxq);
			if (ret) {
				free_netdev(dev);
				md1_ccmni_free(i);
				return ret;
			}
			rx_reg[d->rxq] = true;
		}
		md1_ccmni_devs[i] = dev;
		ret = register_netdev(dev);
		if (ret) {
			md1_ccmni_devs[i] = NULL;
			free_netdev(dev);
			md1_ccmni_free(i);
			return ret;
		}
		pr_info("md1_ccmni: %s ready (tx q%d ch %d / rx q%d ch %d)\n",
			d->name, d->txq, d->tx_ch, d->rxq, d->rx_ch);
	}
	return 0;
}

static void __exit md1_ccmni_exit(void)
{
	md1_ccmni_free(MD1_CCMNI_NUM);
}

module_init(md1_ccmni_init);
module_exit(md1_ccmni_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MT6755 MD1 CCMNI network interfaces");
