// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - SSV6051P revision data
 *
 * P uses its own RF patch table (including the extra 0xC0001D00 entry) and
 * the channel-dependent IPD rows in ch_cfg_p (no LDO register row, that is Z
 * only).
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "ops.h"

static const ssv_cabrio_reg p_rf_patch[] = {
	{ 0xCE010008, 0x008B7C1C },
	{ 0xCE010014, 0x3D7E84FE },
	{ 0xCE010018, 0x01457D79 },
	{ 0xCE01001C, 0x000103EB },
	{ 0xCE010020, 0x000103EA },
	{ 0xCE01002C, 0x00032CA8 },
	{ 0xCE010048, 0xFCCCCC27 },
	{ 0xCE010050, 0x0047C000 },
	{ 0xC0001D00, 0x5E000040 },
};

static struct ssv6xxx_ch_cfg ch_cfg_p[] = {
	{ ADR_ABB_REGISTER_1, 0, 0x151559fc },
	{ ADR_RX_ADC_REGISTER, 0, 0x20d000d2 },
};

struct ssv6xxx_ng_ops ssv6xxx_ng_ops_p = {
	.name = "SSV6051P",
	.chip_identity = SSV6051P,
	.rf_patch = p_rf_patch,
	.rf_patch_len = ARRAY_SIZE(p_rf_patch),
	.phy_info = NULL,
	.phy_info_len = 0,
	.ch_cfg = ch_cfg_p,
	.ch_cfg_size = ARRAY_SIZE(ch_cfg_p),
	.def_tx_gain = 0x6C726C72,
};
