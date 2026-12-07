// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - SSV6051Q (SP1 and SP2) revision data
 *
 * RF patch values from reference/ssv6xxx/smac/init.c (SSV6051Q_P1/Q_P2/Q
 * share one table set there); the PHY info table is the vendor default.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "ops.h"

static const ssv_cabrio_reg q_rf_patch[] = {
	{ 0xCE010008, 0x008DF61B },
	{ 0xCE010014, 0x3D3E84FE },
	{ 0xCE010018, 0x01457D79 },
	{ 0xCE01001C, 0x000103A7 },
	{ 0xCE010020, 0x000103A6 },
	{ 0xCE01002C, 0x00032CA8 },
	{ 0xCE010048, 0xFCCCCF27 },
	{ 0xCE010050, 0x0047C000 },
};

struct ssv6xxx_ng_ops ssv6xxx_ng_ops_q_p1 = {
	.name = "SSV6051Q_P1",
	.chip_identity = SSV6051Q_P1,
	.rf_patch = q_rf_patch,
	.rf_patch_len = ARRAY_SIZE(q_rf_patch),
	.phy_info = NULL,		/* NULL: vendor default table */
	.phy_info_len = 0,
	.ch_cfg = NULL,
	.ch_cfg_size = 0,
	.def_tx_gain = 0x5B606C72,
};

/*
 * Q (0x73000000) shares the Q step-1 table set in the vendor driver; kept as
 * a separate ops structure so an erratum can be applied to one of them.
 */
struct ssv6xxx_ng_ops ssv6xxx_ng_ops_q = {
	.name = "SSV6051Q",
	.chip_identity = SSV6051Q,
	.rf_patch = q_rf_patch,
	.rf_patch_len = ARRAY_SIZE(q_rf_patch),
	.phy_info = NULL,
	.phy_info_len = 0,
	.ch_cfg = NULL,
	.ch_cfg_size = 0,
	.def_tx_gain = 0x5B606C72,
};
