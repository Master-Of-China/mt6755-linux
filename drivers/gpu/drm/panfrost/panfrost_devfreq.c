// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Collabora ltd. */

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/device.h>
#include <linux/kstrtox.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/sysfs.h>
#include <linux/units.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"

static void panfrost_devfreq_update_utilization(struct panfrost_devfreq *pfdevfreq)
{
	ktime_t now, last;

	now = ktime_get();
	last = pfdevfreq->time_last_update;

	if (pfdevfreq->busy_count > 0)
		pfdevfreq->busy_time += ktime_sub(now, last);
	else
		pfdevfreq->idle_time += ktime_sub(now, last);

	pfdevfreq->time_last_update = now;
}

static int panfrost_devfreq_target(struct device *dev, unsigned long *freq,
				   u32 flags)
{
	struct dev_pm_opp *opp;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	return dev_pm_opp_set_rate(dev, *freq);
}

static void panfrost_devfreq_reset(struct panfrost_devfreq *pfdevfreq)
{
	pfdevfreq->busy_time = 0;
	pfdevfreq->idle_time = 0;
	pfdevfreq->time_last_update = ktime_get();
}

static int panfrost_devfreq_get_dev_status(struct device *dev,
					   struct devfreq_dev_status *status)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	unsigned long irqflags;

	status->current_frequency = clk_get_rate(pfdev->clock);

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	status->total_time = ktime_to_ns(ktime_add(pfdevfreq->busy_time,
						   pfdevfreq->idle_time));

	status->busy_time = ktime_to_ns(pfdevfreq->busy_time);

	panfrost_devfreq_reset(pfdevfreq);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);

	dev_dbg(pfdev->dev, "busy %lu total %lu %lu %% freq %lu MHz\n",
		status->busy_time, status->total_time,
		status->busy_time / (status->total_time / 100),
		status->current_frequency / 1000 / 1000);

	return 0;
}

static struct devfreq_dev_profile panfrost_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DELAYED,
	.polling_ms = 50, /* ~3 frames */
	.target = panfrost_devfreq_target,
	.get_dev_status = panfrost_devfreq_get_dev_status,
};

/*
 * Turbo OPPs stay in the OPP/devfreq/thermal frequency tables so that the
 * cooling-device state indices never change.  Instead, keep a max-frequency
 * PM QoS request at the highest non-turbo OPP while turbo is disabled and
 * release it when the user enables turbo through sysfs.
 */
static int panfrost_devfreq_init_turbo(struct panfrost_devfreq *pfdevfreq,
				       struct device *dev)
{
	struct dev_pm_opp *opp;
	unsigned long freq = 0, max_normal = 0;
	bool has_turbo = false;
	s32 max_khz;
	int ret;

	for (;;) {
		opp = dev_pm_opp_find_freq_ceil(dev, &freq);
		if (IS_ERR(opp)) {
			if (PTR_ERR(opp) == -ERANGE)
				break;
			return PTR_ERR(opp);
		}

		if (dev_pm_opp_is_turbo(opp))
			has_turbo = true;
		else if (freq > max_normal)
			max_normal = freq;

		freq++;
		dev_pm_opp_put(opp);
	}

	if (!has_turbo || !max_normal)
		return 0;

	max_khz = DIV_ROUND_UP(max_normal, HZ_PER_KHZ);
	ret = dev_pm_qos_add_request(dev, &pfdevfreq->turbo_req,
				     DEV_PM_QOS_MAX_FREQUENCY, max_khz);
	if (ret < 0) {
		dev_err(dev, "failed to add turbo PM QoS request: %d\n", ret);
		return ret;
	}

	pfdevfreq->turbo_max_freq = max_normal;
	pfdevfreq->turbo_supported = true;
	pfdevfreq->turbo_enabled = false;
	return 0;
}

static ssize_t turbo_show(struct device *dev,
			  struct device_attribute *attr, char *buf)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev->parent);
	struct panfrost_devfreq *pfdevfreq;
	bool enabled;

	if (!pfdev)
		return -ENODEV;

	pfdevfreq = &pfdev->pfdevfreq;
	mutex_lock(&pfdevfreq->turbo_lock);
	enabled = pfdevfreq->turbo_enabled;
	mutex_unlock(&pfdevfreq->turbo_lock);

	return sysfs_emit(buf, "%d\n", enabled);
}

static ssize_t turbo_store(struct device *dev,
			   struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev->parent);
	struct panfrost_devfreq *pfdevfreq;
	bool enable;
	int ret;

	if (!pfdev)
		return -ENODEV;

	pfdevfreq = &pfdev->pfdevfreq;
	if (!pfdevfreq->turbo_supported)
		return -EOPNOTSUPP;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	mutex_lock(&pfdevfreq->turbo_lock);
	if (enable != pfdevfreq->turbo_enabled) {
		s32 max_khz;

		if (enable)
			max_khz = PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE;
		else
			max_khz = DIV_ROUND_UP(pfdevfreq->turbo_max_freq,
					       HZ_PER_KHZ);

		ret = dev_pm_qos_update_request(&pfdevfreq->turbo_req,
						max_khz);
		if (ret < 0) {
			mutex_unlock(&pfdevfreq->turbo_lock);
			return ret;
		}

		pfdevfreq->turbo_enabled = enable;
		dev_info(dev->parent, "GPU turbo %s\n",
			 enable ? "enabled" : "disabled");
	}
	mutex_unlock(&pfdevfreq->turbo_lock);

	return count;
}
static DEVICE_ATTR_RW(turbo);

static int panfrost_read_speedbin(struct device *dev)
{
	u32 val;
	int ret;

	ret = nvmem_cell_read_variable_le_u32(dev, "speed-bin", &val);
	if (ret) {
		/*
		 * -ENOENT means that this platform doesn't support speedbins
		 * as it didn't declare any speed-bin nvmem: in this case, we
		 * keep going without it; any other error means that we are
		 * supposed to read the bin value, but we failed doing so.
		 */
		if (ret != -ENOENT) {
			DRM_DEV_ERROR(dev, "Cannot read speed-bin (%d).", ret);
			return ret;
		}

		return 0;
	}
	DRM_DEV_DEBUG(dev, "Using speed-bin = 0x%x\n", val);

	return devm_pm_opp_set_supported_hw(dev, &val, 1);
}

int panfrost_devfreq_init(struct panfrost_device *pfdev)
{
	int ret;
	struct dev_pm_opp *opp;
	unsigned long cur_freq;
	struct device *dev = &pfdev->pdev->dev;
	struct devfreq *devfreq;
	struct thermal_cooling_device *cooling;
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	mutex_init(&pfdevfreq->turbo_lock);

	if (pfdev->comp->num_supplies > 1) {
		/*
		 * GPUs with more than 1 supply require platform-specific handling:
		 * continue without devfreq
		 */
		DRM_DEV_INFO(dev, "More than 1 supply is not supported yet\n");
		return 0;
	}

	ret = panfrost_read_speedbin(dev);
	if (ret)
		return ret;

	ret = devm_pm_opp_set_regulators(dev, pfdev->comp->supply_names);
	if (ret) {
		/* Continue if the optional regulator is missing */
		if (ret != -ENODEV) {
			if (ret != -EPROBE_DEFER)
				DRM_DEV_ERROR(dev, "Couldn't set OPP regulators\n");
			return ret;
		}
	}

	ret = devm_pm_opp_of_add_table(dev);
	if (ret) {
		/* Optional, continue without devfreq */
		if (ret == -ENODEV)
			ret = 0;
		return ret;
	}
	pfdevfreq->opp_of_table_added = true;

	ret = panfrost_devfreq_init_turbo(pfdevfreq, dev);
	if (ret)
		return ret;

	spin_lock_init(&pfdevfreq->lock);

	panfrost_devfreq_reset(pfdevfreq);

	cur_freq = clk_get_rate(pfdev->clock);
	if (pfdevfreq->turbo_supported && cur_freq > pfdevfreq->turbo_max_freq)
		cur_freq = pfdevfreq->turbo_max_freq;

	opp = devfreq_recommended_opp(dev, &cur_freq, 0);
	if (IS_ERR(opp)) {
		ret = PTR_ERR(opp);
		goto err_turbo;
	}

	panfrost_devfreq_profile.initial_freq = cur_freq;

	/*
	 * Set the recommend OPP this will enable and configure the regulator
	 * if any and will avoid a switch off by regulator_late_cleanup()
	 */
	ret = dev_pm_opp_set_opp(dev, opp);
	if (ret) {
		DRM_DEV_ERROR(dev, "Couldn't set recommended OPP\n");
		dev_pm_opp_put(opp);
		goto err_turbo;
	}

	dev_pm_opp_put(opp);

	/*
	 * Setup default thresholds for the simple_ondemand governor.
	 * The values are chosen based on experiments.
	 */
	pfdevfreq->gov_data.upthreshold = 45;
	pfdevfreq->gov_data.downdifferential = 5;

	devfreq = devm_devfreq_add_device(dev, &panfrost_devfreq_profile,
					  DEVFREQ_GOV_SIMPLE_ONDEMAND,
					  &pfdevfreq->gov_data);
	if (IS_ERR(devfreq)) {
		DRM_DEV_ERROR(dev, "Couldn't initialize GPU devfreq\n");
		ret = PTR_ERR(devfreq);
		goto err_turbo;
	}
	pfdevfreq->devfreq = devfreq;

	if (pfdevfreq->turbo_supported) {
		ret = device_create_file(&devfreq->dev, &dev_attr_turbo);
		if (ret)
			dev_warn(dev, "failed to create turbo sysfs (%d)\n", ret);
		else
			pfdevfreq->turbo_attr_created = true;
	}

	cooling = devfreq_cooling_em_register(devfreq, NULL);
	if (IS_ERR(cooling))
		DRM_DEV_INFO(dev, "Failed to register cooling device\n");
	else
		pfdevfreq->cooling = cooling;

	return 0;

err_turbo:
	if (dev_pm_qos_request_active(&pfdevfreq->turbo_req))
		dev_pm_qos_remove_request(&pfdevfreq->turbo_req);
	pfdevfreq->turbo_supported = false;
	return ret;
}

void panfrost_devfreq_fini(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct device *dev = &pfdev->pdev->dev;

	if (pfdevfreq->turbo_attr_created) {
		device_remove_file(&pfdevfreq->devfreq->dev, &dev_attr_turbo);
		pfdevfreq->turbo_attr_created = false;
	}

	/* Leave turbo before tearing down the cooling device and devfreq. */
	if (pfdevfreq->turbo_supported && pfdevfreq->turbo_enabled) {
		s32 max_khz = DIV_ROUND_UP(pfdevfreq->turbo_max_freq,
					   HZ_PER_KHZ);

		if (dev_pm_qos_update_request(&pfdevfreq->turbo_req,
					      max_khz) >= 0)
			pfdevfreq->turbo_enabled = false;
	}

	if (pfdevfreq->cooling) {
		devfreq_cooling_unregister(pfdevfreq->cooling);
		pfdevfreq->cooling = NULL;
	}

	/*
	 * Remove devfreq explicitly while turbo_req is still active, so that
	 * dropping the last PM QoS cap below cannot re-trigger a turbo OPP.
	 */
	if (pfdevfreq->devfreq) {
		devm_devfreq_remove_device(dev, pfdevfreq->devfreq);
		pfdevfreq->devfreq = NULL;
	}

	if (dev_pm_qos_request_active(&pfdevfreq->turbo_req))
		dev_pm_qos_remove_request(&pfdevfreq->turbo_req);

	pfdevfreq->turbo_supported = false;
	pfdevfreq->turbo_enabled = false;
}

void panfrost_devfreq_resume(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	panfrost_devfreq_reset(pfdevfreq);

	devfreq_resume_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_suspend(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	devfreq_suspend_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_record_busy(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	pfdevfreq->busy_count++;

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}

void panfrost_devfreq_record_idle(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	WARN_ON(--pfdevfreq->busy_count < 0);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}
