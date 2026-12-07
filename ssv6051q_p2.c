// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - SSV6051Q step 2 revision data
 *
 * Same RF patch table and PHY info table as the Q family in the vendor
 * driver; this file exists so the revision can diverge without touching the
 * shared init code.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "ops.h"

static const ssv_cabrio_reg q_p2_rf_patch[] = {
	{ 0xCE010008, 0x008DF61B },
	{ 0xCE010014, 0x3D3E84FE },
	{ 0xCE010018, 0x01457D79 },
	{ 0xCE01001C, 0x000103A7 },
	{ 0xCE010020, 0x000103A6 },
	{ 0xCE01002C, 0x00032CA8 },
	{ 0xCE010048, 0xFCCCCF27 },
	{ 0xCE010050, 0x0047C000 },
};

struct ssv6xxx_ng_ops ssv6xxx_ng_ops_q_p2 = {
	.name = "SSV6051Q_P2",
	.chip_identity = SSV6051Q_P2,
	.rf_patch = q_p2_rf_patch,
	.rf_patch_len = ARRAY_SIZE(q_p2_rf_patch),
	.phy_info = NULL,
	.phy_info_len = 0,
	.ch_cfg = NULL,
	.ch_cfg_size = 0,
	.def_tx_gain = 0x5B606C72,
};
