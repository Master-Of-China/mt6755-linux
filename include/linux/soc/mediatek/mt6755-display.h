/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6755_DISPLAY_H
#define __LINUX_SOC_MEDIATEK_MT6755_DISPLAY_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_MT6755_CPUFREQ)
void mt6755_cpufreq_display_active(bool active);
#else
static inline void mt6755_cpufreq_display_active(bool active) { }
#endif

#endif /* __LINUX_SOC_MEDIATEK_MT6755_DISPLAY_H */
