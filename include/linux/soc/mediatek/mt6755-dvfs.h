/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6755_DVFS_H
#define __LINUX_SOC_MEDIATEK_MT6755_DVFS_H

#define MT6755_DVFS_CLUSTER_LL	0	/* cpu0-3, stock max 1001 MHz */
#define MT6755_DVFS_CLUSTER_L	1	/* cpu4-7, stock max 1807 MHz */

int mt6755_dvfs_init(void);
int mt6755_dvfs_set_freq(unsigned int cluster, unsigned int khz);
unsigned int mt6755_dvfs_get_freq(unsigned int cluster);
unsigned int mt6755_dvfs_read_freq(unsigned int cluster);
unsigned int mt6755_dvfs_min_freq(unsigned int cluster);
unsigned int mt6755_dvfs_max_freq(unsigned int cluster);
unsigned int mt6755_dvfs_freq(unsigned int cluster, unsigned int index);
unsigned int mt6755_dvfs_round_freq(unsigned int cluster, unsigned int khz);

#endif /* __LINUX_SOC_MEDIATEK_MT6755_DVFS_H */
