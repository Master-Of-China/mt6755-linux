// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal CCMNI network interfaces for the MT6755 MD1 CLDMA port.
 *
 * Mirrors the stock 3.10 layout:
 *   ccmni0: tx q3 ch 22, rx q3 ch 20
 *   ccmni1: tx q3 ch 26, rx q4 ch 24
 *   ccmni2: tx q5 ch 30, rx q5 ch 28
 * MTU 1500.  The modem exchanges raw IP packets preceded by the 16-byte
 * CCCI header; the stack sees Ethernet devices, so RX rebuilds a fake
 * Ethernet header exactly like port_net.c does.
 */
#include <linux/etherdevice.h>
#include <linux/if_ether.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>

extern int md1_cldma_send_skb(unsigned int queue, struct sk_buff *skb,
			      unsigned long timeout);
extern int md1_cldma_register_rx(unsigned int queue,
				 void (*cb)(struct sk_buff *skb, void *priv),
				 void *priv);
extern void md1_cldma_unregister_rx(unsigned int queue);
extern u32 md1_cldma_seq_word(unsigned int ch);

#define MD1_CCMNI_MTU		1500
#define MD1_CCCI_HDR_LEN	16
#define MD1_CCMNI_NUM		3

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
};

struct md1_ccmni {
	struct net_device *dev;
	const struct md1_ccmni_desc *desc;
};

static netdev_tx_t md1_ccmni_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct md1_ccmni *cn = netdev_priv(dev);
	u32 *h;
	unsigned int queue = cn->desc->txq;
	unsigned int ch = cn->desc->tx_ch;

	if (skb->len > MD1_CCMNI_MTU)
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

	if (md1_cldma_send_skb(queue, skb, 0))
		goto drop_count;

	dev->stats.tx_packets++;
	dev->stats.tx_bytes += skb->len - MD1_CCCI_HDR_LEN;
	return NETDEV_TX_OK;

drop_count:
	dev->stats.tx_dropped++;
	return NETDEV_TX_OK;
drop:
	dev_kfree_skb(skb);
	dev->stats.tx_dropped++;
	return NETDEV_TX_OK;
}

static void md1_ccmni_rx(struct sk_buff *skb, void *priv)
{
	struct md1_ccmni *cn = priv;
	struct net_device *dev = cn->dev;
	u32 *w = (u32 *)skb->data;
	struct ethhdr *eth;
	u8 ver;
	u8 *ehdr;

	if (skb->len < MD1_CCCI_HDR_LEN + 20)
		goto drop_short;
	if ((w[2] & 0xffff) != cn->desc->rx_ch)
		goto drop_ch;

	skb_pull(skb, MD1_CCCI_HDR_LEN);
	ver = skb->data[0] >> 4;
	if (ver != 4 && ver != 6)
		goto drop_ver;

	if (skb_headroom(skb) < ETH_HLEN &&
	    pskb_expand_head(skb, ETH_HLEN, 0, GFP_ATOMIC))
		goto drop;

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
drop_short:
	dev->stats.rx_dropped++;
	pr_info_ratelimited("md1_ccmni: %s rx short len=%u\n",
			    dev->name, skb->len);
	goto drop;
drop_ch:
	dev->stats.rx_dropped++;
	pr_info_ratelimited("md1_ccmni: %s rx bad ch=0x%x want=%u len=%u\n",
			    dev->name, w[2] & 0xffff, cn->desc->rx_ch,
			    skb->len);
	goto drop;
drop_ver:
	dev->stats.rx_dropped++;
	pr_info_ratelimited("md1_ccmni: %s rx bad ip ver=%u len=%u\n",
			    dev->name, ver, skb->len);
drop:
	dev_kfree_skb(skb);
}

static const struct net_device_ops md1_ccmni_ops = {
	.ndo_start_xmit = md1_ccmni_xmit,
};

static struct net_device *md1_ccmni_devs[MD1_CCMNI_NUM];

static void md1_ccmni_free(int n)
{
	int i;

	for (i = 0; i < n; i++) {
		struct net_device *dev = md1_ccmni_devs[i];

		if (!dev)
			continue;
		unregister_netdev(dev);
		md1_cldma_unregister_rx(
			((struct md1_ccmni *)netdev_priv(dev))->desc->rxq);
		free_netdev(dev);
		md1_ccmni_devs[i] = NULL;
	}
}

static int __init md1_ccmni_init(void)
{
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

		strscpy(dev->name, d->name, IFNAMSIZ);
		dev->header_ops = NULL;
		dev->mtu = MD1_CCMNI_MTU;
		dev->tx_queue_len = 1000;
		dev->watchdog_timeo = 5 * HZ;
		dev->flags = IFF_NOARP & ~(IFF_BROADCAST | IFF_MULTICAST);
		dev->hard_header_len += MD1_CCCI_HDR_LEN;
		dev->netdev_ops = &md1_ccmni_ops;
		eth_hw_addr_random(dev);

		ret = md1_cldma_register_rx(d->rxq, md1_ccmni_rx, cn);
		if (ret) {
			free_netdev(dev);
			md1_ccmni_free(i);
			return ret;
		}
		ret = register_netdev(dev);
		if (ret) {
			md1_cldma_unregister_rx(d->rxq);
			free_netdev(dev);
			md1_ccmni_free(i);
			return ret;
		}
		md1_ccmni_devs[i] = dev;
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
