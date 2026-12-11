/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal MT6755 pinmux definitions used by the Meizu M5 Note DTS.
 * Only the microSD (MSDC1) pins are described so far.
 */

#ifndef __DTS_MT6755_PINFUNC_H
#define __DTS_MT6755_PINFUNC_H

#include <dt-bindings/pinctrl/mt65xx.h>

#define PINMUX_GPIO30__FUNC_MSDC1_CLK  (MTK_PIN_NO(30) | 1)
#define PINMUX_GPIO31__FUNC_MSDC1_DAT3 (MTK_PIN_NO(31) | 1)
#define PINMUX_GPIO32__FUNC_MSDC1_CMD  (MTK_PIN_NO(32) | 1)
#define PINMUX_GPIO33__FUNC_MSDC1_DAT0 (MTK_PIN_NO(33) | 1)
#define PINMUX_GPIO34__FUNC_MSDC1_DAT2 (MTK_PIN_NO(34) | 1)
#define PINMUX_GPIO35__FUNC_MSDC1_DAT1 (MTK_PIN_NO(35) | 1)

#endif /* __DTS_MT6755_PINFUNC_H */
