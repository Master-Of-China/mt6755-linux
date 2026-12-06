// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPUFreq driver for MediaTek MT6755: two clusters of four Cortex-A53.
 *
 * cpu0-3: little (LL), stock max 1001 MHz
 * cpu4-7: big   (L),  stock max 1807 MHz
 *
 * Voltage is left as configured by the bootloader. When the framebuffer is
 * blanked we clamp both policies to their lowest frequency, which is the
 * main idle power saving on this device.
 */

#include <linux/cpufreq.h>
#include <linux/fb.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/soc/mediatek/mt6755-dvfs.h>

static struct cpufreq_frequency_table freq_table[2][9];
static cpumask_t cluster_mask[2];
static unsigned int blanked;

static unsigned int cluster_of_cpu(unsigned int cpu)
{
	return cpu < 4 ? MT6755_DVFS_CLUSTER_LL : MT6755_DVFS_CLUSTER_L;
}

static int mt6755_cpufreq_init(struct cpufreq_policy *policy)
{
	unsigned int cluster = cluster_of_cpu(policy->cpu);
	unsigned int min = mt6755_dvfs_min_freq(cluster);
	unsigned int max = mt6755_dvfs_max_freq(cluster);

	cpumask_copy(policy->cpus, &cluster_mask[cluster]);

	policy->cpuinfo.min_freq = min;
	policy->cpuinfo.max_freq = max;
	policy->cur = mt6755_dvfs_get_freq(cluster);

	/* Do not use cpufreq_generic_init(): it sets policy->cpus to all CPUs. */
	policy->freq_table = freq_table[cluster];
	policy->cpuinfo.transition_latency = 20000;

	pr_info("mt6755-cpufreq: policy for CPU%d: %u-%u kHz\n",
		policy->cpu, min, max);
	return 0;
}

static int mt6755_cpufreq_target_index(struct cpufreq_policy *policy,
				       unsigned int index)
{
	unsigned int cluster = cluster_of_cpu(policy->cpu);
	unsigned int khz = freq_table[cluster][index].frequency;

	return mt6755_dvfs_set_freq(cluster, khz);
}

static unsigned int mt6755_cpufreq_get(unsigned int cpu)
{
	return mt6755_dvfs_get_freq(cluster_of_cpu(cpu));
}

static int mt6755_cpufreq_verify(struct cpufreq_policy_data *policy)
{
	return cpufreq_frequency_table_verify(policy, freq_table[cluster_of_cpu(policy->cpu)]);
}

static struct cpufreq_driver mt6755_cpufreq_driver = {
	.name		= "mt6755",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.init		= mt6755_cpufreq_init,
	.verify		= mt6755_cpufreq_verify,
	.target_index	= mt6755_cpufreq_target_index,
	.get		= mt6755_cpufreq_get,
	.attr		= cpufreq_generic_attr,
};

static void clamp_policies(unsigned int blank)
{
	unsigned int cpu;

	for_each_online_cpu(cpu) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);
		unsigned int cluster = cluster_of_cpu(cpu);

		if (!policy)
			continue;
		if (policy->max_freq_req) {
			unsigned int limit = blank ?
				mt6755_dvfs_min_freq(cluster) :
				mt6755_dvfs_max_freq(cluster);
			freq_qos_update_request(policy->max_freq_req, limit);
		}
		cpufreq_cpu_put(policy);
	}
}

static int mt6755_fb_notifier(struct notifier_block *nb,
			      unsigned long event, void *data)
{
	struct fb_event *ev = data;
	int blank;

	if (event != FB_EVENT_BLANK || !ev || !ev->data)
		return NOTIFY_DONE;

	blank = *(int *)ev->data;
	pr_info("mt6755-cpufreq: fb blank event %d\n", blank);

	if (blank != FB_BLANK_UNBLANK) {
		if (!blanked) {
			blanked = 1;
			clamp_policies(1);
		}
	} else if (blanked) {
		blanked = 0;
		clamp_policies(0);
	}
	return NOTIFY_OK;
}

static struct notifier_block mt6755_fb_nb = {
	.notifier_call = mt6755_fb_notifier,
};

static int __init mt6755_cpufreq_modinit(void)
{
	unsigned int cluster, i, cpu;
	int ret;

	if (!of_machine_is_compatible("mediatek,mt6755"))
		return -ENODEV;
	if (num_possible_cpus() != 8)
		return -ENODEV;

	ret = mt6755_dvfs_init();
	if (ret)
		return ret;

	for (cluster = 0; cluster < 2; cluster++) {
		for (i = 0; i < 8; i++) {
			unsigned int f = mt6755_dvfs_freq(cluster, i);

			if (!f)
				break;
			freq_table[cluster][i].frequency = f;
			freq_table[cluster][i].driver_data = i;
		}
		freq_table[cluster][i].frequency = CPUFREQ_TABLE_END;

		cpumask_clear(&cluster_mask[cluster]);
		for (cpu = cluster * 4; cpu < cluster * 4 + 4; cpu++)
			cpumask_set_cpu(cpu, &cluster_mask[cluster]);
	}

	ret = cpufreq_register_driver(&mt6755_cpufreq_driver);
	if (ret)
		return ret;

	ret = fb_register_client(&mt6755_fb_nb);
	if (ret) {
		cpufreq_unregister_driver(&mt6755_cpufreq_driver);
		return ret;
	}

	return 0;
}

static void __exit mt6755_cpufreq_modexit(void)
{
	fb_unregister_client(&mt6755_fb_nb);
	cpufreq_unregister_driver(&mt6755_cpufreq_driver);
}

module_init(mt6755_cpufreq_modinit);
module_exit(mt6755_cpufreq_modexit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6755 CPUFreq driver");
