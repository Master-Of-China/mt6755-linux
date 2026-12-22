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

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/fb.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_qos.h>
#include <linux/soc/mediatek/mt6755-display.h>
#include <linux/soc/mediatek/mt6755-dvfs.h>
#include <linux/workqueue.h>

#define BIG_CPU_FIRST		4
#define BIG_CPU_LAST		7
#define BIG_HOTPLUG_RETRY_MS	500
#define BIG_HOTPLUG_MAX_RETRIES	40

static struct cpufreq_frequency_table freq_table[2][9];
static cpumask_t cluster_mask[2];
static unsigned int blanked;
static bool cpufreq_ready;
static struct delayed_work big_hotplug_work;
static struct work_struct display_clamp_work;
static unsigned int big_hotplug_retries;

static void clamp_policies(unsigned int blank);

/*
 * Stock Android keeps the big cluster offline when the display is off
 * (HPS leaves only two little cores online).  Offlining CPU4-7 here is
 * done from a workqueue because fb notifiers may run in atomic context
 * and CPU hotplug takes sleeping locks.
 */
static bool hotplug_big_on_blank = true;
module_param(hotplug_big_on_blank, bool, 0644);
MODULE_PARM_DESC(hotplug_big_on_blank,
		 "Offline CPU4-7 while the framebuffer is blanked (default on)");

static void mt6755_big_hotplug_work(struct work_struct *work)
{
	unsigned int cpu;
	int ret, first_err = 0;
	bool offline = READ_ONCE(blanked) && READ_ONCE(hotplug_big_on_blank);

	if (offline) {
		for (cpu = BIG_CPU_LAST; cpu >= BIG_CPU_FIRST; cpu--) {
			if (!cpu_online(cpu))
				continue;
			ret = remove_cpu(cpu);
			if (ret) {
				if (ret != -EBUSY)
					pr_warn("mt6755-cpufreq: cannot offline cpu%u: %d\n",
						cpu, ret);
				if (!first_err)
					first_err = ret;
			}
		}
	} else {
		for (cpu = BIG_CPU_FIRST; cpu <= BIG_CPU_LAST; cpu++) {
			if (!cpu_present(cpu) || cpu_online(cpu))
				continue;
			ret = add_cpu(cpu);
			if (ret) {
				if (ret != -EBUSY)
					pr_warn("mt6755-cpufreq: cannot online cpu%u: %d\n",
						cpu, ret);
				if (!first_err)
					first_err = ret;
			}
		}
	}

	if ((first_err == -EBUSY || first_err == -EPERM) &&
	    big_hotplug_retries++ < BIG_HOTPLUG_MAX_RETRIES) {
		mod_delayed_work(system_wq, &big_hotplug_work,
				 msecs_to_jiffies(BIG_HOTPLUG_RETRY_MS));
	} else {
		big_hotplug_retries = 0;
	}

	/* A re-onlined big policy comes back with its old clamped max. */
	schedule_work(&display_clamp_work);
}

static void mt6755_request_big_hotplug(unsigned int delay_ms)
{
	if (!READ_ONCE(hotplug_big_on_blank))
		return;
	big_hotplug_retries = 0;
	mod_delayed_work(system_wq, &big_hotplug_work,
			 msecs_to_jiffies(delay_ms));
}

static void mt6755_display_clamp_work(struct work_struct *work)
{
	clamp_policies(READ_ONCE(blanked));
}

/*
 * Called from the DRM CRTC enable/disable paths (and the fb blank
 * notifier) so that both compositor-driven DPMS off and fb_blank share
 * the same display-off power state.
 */
void mt6755_cpufreq_display_active(bool active)
{
	bool blank = !active;

	if (!READ_ONCE(cpufreq_ready))
		return;
	if (READ_ONCE(blanked) == blank)
		return;
	WRITE_ONCE(blanked, blank);
	schedule_work(&display_clamp_work);
	mt6755_request_big_hotplug(0);
}
EXPORT_SYMBOL_GPL(mt6755_cpufreq_display_active);

static int mt6755_cpufreq_pm_notifier(struct notifier_block *nb,
				      unsigned long action, void *data)
{
	/*
	 * s2idle resumes all secondary CPUs through the SPM deferred work
	 * about a second after PM_POST_SUSPEND.  If the display is still
	 * blanked, re-offline the big cluster after that.
	 */
	if (action == PM_POST_SUSPEND && READ_ONCE(blanked))
		mt6755_request_big_hotplug(2000);
	return NOTIFY_DONE;
}

static struct notifier_block mt6755_cpufreq_pm_nb = {
	.notifier_call = mt6755_cpufreq_pm_notifier,
};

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
	.flags		= CPUFREQ_IS_COOLING_DEV,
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
	pr_debug("mt6755-cpufreq: fb blank event %d\n", blank);

	mt6755_cpufreq_display_active(blank == FB_BLANK_UNBLANK);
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

	INIT_DELAYED_WORK(&big_hotplug_work, mt6755_big_hotplug_work);
	INIT_WORK(&display_clamp_work, mt6755_display_clamp_work);

	ret = fb_register_client(&mt6755_fb_nb);
	if (ret) {
		cpufreq_unregister_driver(&mt6755_cpufreq_driver);
		return ret;
	}

	ret = register_pm_notifier(&mt6755_cpufreq_pm_nb);
	if (ret) {
		fb_unregister_client(&mt6755_fb_nb);
		cpufreq_unregister_driver(&mt6755_cpufreq_driver);
		return ret;
	}

	WRITE_ONCE(cpufreq_ready, true);
	return 0;
}

static void __exit mt6755_cpufreq_modexit(void)
{
	WRITE_ONCE(cpufreq_ready, false);
	unregister_pm_notifier(&mt6755_cpufreq_pm_nb);
	cancel_delayed_work_sync(&big_hotplug_work);
	cancel_work_sync(&display_clamp_work);
	fb_unregister_client(&mt6755_fb_nb);
	cpufreq_unregister_driver(&mt6755_cpufreq_driver);
}

module_init(mt6755_cpufreq_modinit);
module_exit(mt6755_cpufreq_modexit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6755 CPUFreq driver");
