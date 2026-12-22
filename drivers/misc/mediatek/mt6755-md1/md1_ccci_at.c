// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal CCCI AT character device for MT6755 MD1.
 *
 * Uses CCCI_UART2_TX/RX (channels 12/10, hardware queue 1) as in the stock
 * port_cfg.c ("ttyC0").  The CCCI header is 16 bytes and is stripped on read.
 */

#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define CCCI_UART2_RX		10
#define CCCI_UART2_TX		12
#define CCCI_AT_QUEUE		1
#define CCCI_HEADER_SIZE	16
#define CCCI_MTU		4000

struct md1_ccci_header {
	u32 data[2];
	u16 channel;
	u16 seq_num : 15;
	u16 assert_bit : 1;
	u32 reserved;
} __packed;

static struct sk_buff_head md1_at_rx_list;
static DEFINE_SPINLOCK(md1_at_rx_lock);
static DECLARE_WAIT_QUEUE_HEAD(md1_at_wait);

static void md1_at_rx_cb(struct sk_buff *skb, void *priv)
{
	struct md1_ccci_header *h = (void *)skb->data;

	/* Queue 1 carries several CCCI channels (UART1, UART2, FS, IPC,
	 * RPC), so only CCCI_UART2_RX belongs to this device. */
	if (skb->len < CCCI_HEADER_SIZE || h->channel != CCCI_UART2_RX) {
		if (skb->len >= CCCI_HEADER_SIZE)
			pr_info("md1_at: drop ch=%u len=%u\n", h->channel,
				skb->len);
		dev_kfree_skb(skb);
		return;
	}

	skb_pull(skb, CCCI_HEADER_SIZE);

	spin_lock(&md1_at_rx_lock);
	skb_queue_tail(&md1_at_rx_list, skb);
	spin_unlock(&md1_at_rx_lock);
	wake_up_interruptible(&md1_at_wait);
}

extern int md1_cldma_register_rx(unsigned int queue,
				 void (*cb)(struct sk_buff *skb, void *priv),
				 void *priv);
extern void md1_cldma_unregister_rx(unsigned int queue);
extern int md1_cldma_send_skb(unsigned int queue, struct sk_buff *skb,
			      unsigned long timeout);

static ssize_t md1_at_read(struct file *file, char __user *buf, size_t count,
			   loff_t *ppos)
{
	struct sk_buff *skb;
	size_t len;
	int ret;

	if (count == 0)
		return 0;

	spin_lock(&md1_at_rx_lock);
	skb = skb_dequeue(&md1_at_rx_list);
	spin_unlock(&md1_at_rx_lock);
	if (!skb) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(md1_at_wait,
			!skb_queue_empty_lockless(&md1_at_rx_list));
		if (ret)
			return ret;
		spin_lock(&md1_at_rx_lock);
		skb = skb_dequeue(&md1_at_rx_list);
		spin_unlock(&md1_at_rx_lock);
		if (!skb)
			return -EAGAIN;
	}

	len = min(count, (size_t)skb->len);
	if (copy_to_user(buf, skb->data, len)) {
		spin_lock(&md1_at_rx_lock);
		skb_queue_head(&md1_at_rx_list, skb);
		spin_unlock(&md1_at_rx_lock);
		return -EFAULT;
	}
	if (len < skb->len) {
		skb_pull(skb, len);
		spin_lock(&md1_at_rx_lock);
		skb_queue_head(&md1_at_rx_list, skb);
		spin_unlock(&md1_at_rx_lock);
	} else {
		dev_kfree_skb(skb);
	}
	return len;
}

static ssize_t md1_at_write(struct file *file, const char __user *buf,
			    size_t count, loff_t *ppos)
{
	struct md1_ccci_header *h;
	struct sk_buff *skb;
	int ret;

	if (count == 0 || count > CCCI_MTU)
		return -EINVAL;

	skb = alloc_skb(CCCI_HEADER_SIZE + count, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	h = skb_put(skb, CCCI_HEADER_SIZE);
	memset(h, 0, CCCI_HEADER_SIZE);
	h->data[0] = 0;
	h->data[1] = count + CCCI_HEADER_SIZE;
	h->channel = CCCI_UART2_TX;
	h->seq_num = 0;
	h->assert_bit = 0;
	h->reserved = 0;

	if (copy_from_user(skb_put(skb, count), buf, count)) {
		dev_kfree_skb(skb);
		return -EFAULT;
	}

	ret = md1_cldma_send_skb(CCCI_AT_QUEUE, skb, HZ);
	if (ret)
		pr_info_ratelimited("md1_at: write of %zu bytes failed: %d\n",
				    count, ret);
	return ret ? ret : count;
}

static __poll_t md1_at_poll(struct file *file, struct poll_table_struct *wait)
{
	__poll_t mask = 0;

	poll_wait(file, &md1_at_wait, wait);
	if (!skb_queue_empty_lockless(&md1_at_rx_list))
		mask |= EPOLLIN | EPOLLRDNORM;
	mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static const struct file_operations md1_at_fops = {
	.owner = THIS_MODULE,
	.read = md1_at_read,
	.write = md1_at_write,
	.poll = md1_at_poll,
};

static struct miscdevice md1_at_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "md1_at",
	.fops = &md1_at_fops,
	.mode = 0660,
};

static int __init md1_at_init(void)
{
	int ret;

	skb_queue_head_init(&md1_at_rx_list);

	ret = misc_register(&md1_at_misc);
	if (ret)
		return ret;

	ret = md1_cldma_register_rx(CCCI_AT_QUEUE, md1_at_rx_cb, NULL);
	if (ret) {
		misc_deregister(&md1_at_misc);
		return ret;
	}
	pr_info("md1_at: /dev/md1_at ready (CCCI_UART2 q%d)\n", CCCI_AT_QUEUE);
	return 0;
}

static void __exit md1_at_exit(void)
{
	md1_cldma_unregister_rx(CCCI_AT_QUEUE);
	misc_deregister(&md1_at_misc);
	while (!skb_queue_empty_lockless(&md1_at_rx_list))
		dev_kfree_skb(skb_dequeue(&md1_at_rx_list));
}

module_init(md1_at_init);
module_exit(md1_at_exit);

MODULE_AUTHOR("MEIZU mainline port");
MODULE_DESCRIPTION("Minimal CCCI AT channel for MT6755 MD1");
MODULE_LICENSE("GPL");
