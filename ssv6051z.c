// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - SSV6051Z revision data
 *
 * Z uses its own RF patch values, replaces the first PHY_INFO_TBL1_SIZE
 * entries of the PHY info table (reference smac/init.c does a memcpy of
 * phy_info_6051z over phy_info_tbl) and needs the channel-dependent IPD rows
 * in ch_cfg_z (reference smac/init.c:struct ssv6xxx_ch_cfg ch_cfg_z[]).
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "ops.h"
#include "phy_tables.h"

static const ssv_cabrio_reg z_rf_patch[] = {
	{ 0xCE010008, 0x004D561C },
	{ 0xCE010014, 0x3D9E84FE },
	{ 0xCE010018, 0x00457D79 },
	{ 0xCE01001C, 0x000103EB },
	{ 0xCE010020, 0x000103EA },
	{ 0xCE01002C, 0x00062CA8 },
	{ 0xCE010048, 0xFCCCCF27 },
	{ 0xCE010050, 0x0047C000 },
};

static struct ssv6xxx_ch_cfg ch_cfg_z[] = {
	{ ADR_ABB_REGISTER_1, 0, 0x151559fc },
	{ ADR_LDO_REGISTER, 0, 0x00eb7c1c },
	{ ADR_RX_ADC_REGISTER, 0, 0x20d000d2 },
};

struct ssv6xxx_ng_ops ssv6xxx_ng_ops_z = {
	.name = "SSV6051Z",
	.chip_identity = SSV6051Z,
	.rf_patch = z_rf_patch,
	.rf_patch_len = ARRAY_SIZE(z_rf_patch),
	.phy_info = phy_info_6051z,
	.phy_info_len = 39,
	.ch_cfg = ch_cfg_z,
	.ch_cfg_size = ARRAY_SIZE(ch_cfg_z),
	.def_tx_gain = 0x60606060,
};
