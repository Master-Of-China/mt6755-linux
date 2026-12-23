/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6755_FHCTL_H
#define __LINUX_SOC_MEDIATEK_MT6755_FHCTL_H

#include <linux/kconfig.h>
#include <linux/spinlock.h>

/*
 * Serialises read-modify-write access to FHCTL registers shared between
 * CPU DVFS (PLL0/PLL1) and the GPU MMPLL driver (PLL4): HP_EN, CLK_CON and
 * RST_CON hold per-PLL bits in common registers.  The hardware secure-DVFS
 * semaphore (CSPM_AP_SEMA) is intentionally not used because it times out
 * on this platform (see the mt6755-dvfs use_sema module parameter).
 */
#if IS_ENABLED(CONFIG_COMMON_CLK_MT6755)
extern spinlock_t mt6755_fhctl_lock;

static inline unsigned long mt6755_fhctl_lock_irqsave(void)
{
	unsigned long flags;

	spin_lock_irqsave(&mt6755_fhctl_lock, flags);
	return flags;
}

static inline void mt6755_fhctl_unlock_irqrestore(unsigned long flags)
{
	spin_unlock_irqrestore(&mt6755_fhctl_lock, flags);
}
#else
static inline unsigned long mt6755_fhctl_lock_irqsave(void)
{
	return 0;
}

static inline void mt6755_fhctl_unlock_irqrestore(unsigned long flags)
{
}
#endif

#endif /* __LINUX_SOC_MEDIATEK_MT6755_FHCTL_H */
