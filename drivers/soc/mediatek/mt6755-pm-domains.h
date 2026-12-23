/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __SOC_MEDIATEK_MT6755_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6755_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mt6755-power.h>

/*
 * MT6755 puts the power status at SPM+0x180/0x184, not at the generic
 * SPM+0x60c/0x610 used by newer SoCs.  Use dedicated names instead of
 * overriding the generic SPM_PWR_STATUS macros: the include-order trick
 * works by accident and would silently read the wrong register if
 * mtk-pm-domains.h ever changes.
 */
#define MT6755_SPM_PWR_STATUS		0x180
#define MT6755_SPM_PWR_STATUS_2ND	0x184

/* Values from the stock 3.18 kernel: spm_mtcmos_ctrl_mfg_async/mfg2/dis */
static const struct scpsys_domain_data scpsys_domain_data_mt6755[] = {
    [MT6755_POWER_DOMAIN_MFG_ASYNC] = {
        .name = "mfg_async",
        .sta_mask = BIT(23),
        .ctl_offs = 0x334,
        .pwr_sta_offs = MT6755_SPM_PWR_STATUS,
        .pwr_sta2nd_offs = MT6755_SPM_PWR_STATUS_2ND,
    },
    [MT6755_POWER_DOMAIN_MFG] = {
        .name = "mfg",
        .sta_mask = BIT(4),
        .ctl_offs = 0x338,
        .pwr_sta_offs = MT6755_SPM_PWR_STATUS,
        .pwr_sta2nd_offs = MT6755_SPM_PWR_STATUS_2ND,
        /* Vendor ctrl uses SRAM_PDN bit 8 and SRAM_PDN_ACK bit 16. */
        .sram_pdn_bits = BIT(8),
        .sram_pdn_ack_bits = BIT(16),
        .bp_infracfg = {
            BUS_PROT_UPDATE_TOPAXI(BIT(21)),
        },
    },
    [MT6755_POWER_DOMAIN_DIS] = {
        .name = "dis",
        .sta_mask = BIT(3),
        .ctl_offs = 0x30c,
        .pwr_sta_offs = MT6755_SPM_PWR_STATUS,
        .pwr_sta2nd_offs = MT6755_SPM_PWR_STATUS_2ND,
        /* vendor DIS_SRAM_PDN is only bit8, ack bit12; bits 9..11 are not
         * part of this handshake (the live DIS_PWR_CON has 10/11 set while
         * bit8/ack are clear). */
        .sram_pdn_bits = BIT(8),
        .sram_pdn_ack_bits = BIT(12),
        .bp_infracfg = {
            BUS_PROT_UPDATE_TOPAXI(BIT(1)),
        },
    },
};

static const struct scpsys_soc_data mt6755_scpsys_data = {
    .domains_data = scpsys_domain_data_mt6755,
    .num_domains = ARRAY_SIZE(scpsys_domain_data_mt6755),
    .spm_poweron_cfg = 0x0b160001,
};

#endif
