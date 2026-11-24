// SPDX-License-Identifier: GPL-2.0
//
// mt6755-afe-clk.c  --  Mediatek 6755 afe clock ctrl
//
// LK (stock bootloader) already enables the audio subsystem clocks on this
// board (see the stock DTS "aud_afe_clk" / "top_mux_audio_int" etc.), and this
// mainline tree has no clock controller exposing them.  Keep the AFE clock
// hooks as no-ops instead of failing probe on devm_clk_get().

#include "mt6755-afe-common.h"
#include "mt6755-afe-clk.h"

int mt6755_init_clock(struct mtk_base_afe *afe)
{
	return 0;
}

int mt6755_afe_enable_clock(struct mtk_base_afe *afe)
{
	return 0;
}

int mt6755_afe_disable_clock(struct mtk_base_afe *afe)
{
	return 0;
}
