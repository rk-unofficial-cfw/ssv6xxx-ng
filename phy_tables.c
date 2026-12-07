// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - SSV6051 PHY info / decision tables
 *
 * The register tables themselves (phy_setting, asic_rf_setting, wifi_tx_gain)
 * come from regs/ssv6200_configuration.h, copied verbatim, and are
 * instantiated here once.
 *
 * They are pristine templates, not the tables init_hw() works on: that function
 * patches the RF table per revision, the crystal type, the TX gain setting and
 * the regulator choice in place, so every device gets its own copy in probe
 * (ssv6xxx_ng_tables_alloc(), init.c) and nothing here is ever written. They
 * stay non-const only because the cfg80211-mutated tables must live in writable
 * .data (check_writable.sh). The vendor keeps one shared writable copy in
 * smac/dev_tbl.c, so a second adapter of another revision inherits the first
 * one's patches; this is a deliberate deviation (spec.md §7).
 *
 * The tables below are the ones the vendor keeps in smac/dev_tbl.h.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "util.h"

/*
 * Drop the vendor's "static" so the templates are reachable through
 * phy_tables.h and ssv6xxx_ng_tables_alloc() can copy them per device.
 */
#define SSV6XXX_NG_TABLE
#include "regs/ssv6200_configuration.h"
#undef SSV6XXX_NG_TABLE

#include "ssv6xxx_ng.h"
#include "phy_tables.h"

unsigned int ssv6xxx_ng_phy_setting_len = ARRAY_SIZE(phy_setting);
unsigned int ssv6xxx_ng_asic_rf_setting_len = ARRAY_SIZE(asic_rf_setting);
unsigned int ssv6xxx_ng_wifi_tx_gain_len = ARRAY_SIZE(wifi_tx_gain);

/* Default PHY info table (Q, Q_P2, P). */
u32 phy_info_tbl[] = {
	0x0C000000,			0x0C000100,
	0x0C000200,			0x0C000300,
	0x0C000140,			0x0C000240,
	0x0C000340,			0x00000001,
	0x00000101,			0x00000201,
	0x00000301,			0x0C000401,
	0x0C000501,			0x0C000601,
	0x0C000701,			0x00030002,
	0x00030102,			0x00030202,
	0x0C030302,			0x0C030402,
	0x0C030502,			0x0C030602,
	0x10030702,			0x00030082,
	0x00030182,			0x00030282,
	0x0C030382,			0x0C030482,
	0x0C030582,			0x0C030682,
	0x10030782,			0x00030042,
	0x00030142,			0x00030242,
	0x0C030342,			0x0C030442,
	0x0C030542,			0x0C030642,
	0x10030742,			SET_PHY_INFO(314, 0, 0, 0, 0),
	SET_PHY_INFO(258, 0, 1, 0, 0),  SET_PHY_INFO(223, 0, 1, 0, 0),
	SET_PHY_INFO(213, 0, 1, 0, 0),  SET_PHY_INFO(162, 0, 4, 0, 0),
	SET_PHY_INFO(127, 0, 4, 0, 0),  SET_PHY_INFO(117, 0, 4, 0, 0),
	SET_PHY_INFO(60, 7, 7, 0, 0),   SET_PHY_INFO(52, 7, 7, 0, 0),
	SET_PHY_INFO(48, 9, 9, 0, 0),   SET_PHY_INFO(44, 9, 9, 0, 0),
	SET_PHY_INFO(44, 11, 11, 0, 0), SET_PHY_INFO(40, 11, 11, 0, 0),
	SET_PHY_INFO(40, 11, 11, 0, 0), SET_PHY_INFO(40, 11, 11, 0, 0),
	SET_PHY_INFO(76, 7, 7, 0, 1),   SET_PHY_INFO(64, 9, 9, 1, 1),
	SET_PHY_INFO(60, 9, 9, 2, 1),   SET_PHY_INFO(60, 11, 11, 3, 1),
	SET_PHY_INFO(56, 11, 11, 4, 1), SET_PHY_INFO(56, 11, 11, 5, 1),
	SET_PHY_INFO(56, 11, 11, 5, 1), SET_PHY_INFO(56, 11, 11, 5, 1),
	SET_PHY_INFO(76, 7, 7, 6, 1),   SET_PHY_INFO(64, 9, 9, 1, 1),
	SET_PHY_INFO(60, 9, 9, 2, 1),   SET_PHY_INFO(60, 11, 11, 3, 1),
	SET_PHY_INFO(56, 11, 11, 4, 1), SET_PHY_INFO(56, 11, 11, 5, 1),
	SET_PHY_INFO(56, 11, 11, 5, 1), SET_PHY_INFO(56, 11, 11, 5, 1),
	SET_PHY_INFO(64, 7, 7, 0, 0),   SET_PHY_INFO(52, 9, 9, 0, 0),
	SET_PHY_INFO(48, 9, 9, 0, 0),   SET_PHY_INFO(48, 11, 11, 0, 0),
	SET_PHY_INFO(44, 11, 11, 0, 0), SET_PHY_INFO(44, 11, 11, 0, 0),
	SET_PHY_INFO(44, 11, 11, 0, 0), SET_PHY_INFO(44, 11, 11, 0, 0),
	SET_PHY_L_LENGTH(50, 38, 35),   SET_PHY_L_LENGTH(35, 29, 26),
	SET_PHY_L_LENGTH(29, 26, 23),   SET_PHY_L_LENGTH(26, 23, 23),
	SET_PHY_L_LENGTH(23, 23, 20),   SET_PHY_L_LENGTH(23, 20, 20),
	SET_PHY_L_LENGTH(47, 38, 35),   SET_PHY_L_LENGTH(0, 0, 0),
};

unsigned int phy_info_tbl_len = ARRAY_SIZE(phy_info_tbl);

/* SSV6051Z: replaces the first PHY_INFO_TBL1_SIZE entries of the table. */
const u32 phy_info_6051z[] = {
	0x18000000, 0x18000100, 0x18000200, 0x18000300, 0x18000140, 0x18000240,
	0x18000340, 0x0C000001, 0x0C000101, 0x0C000201, 0x0C000301, 0x18000401,
	0x18000501, 0x18000601, 0x18000701, 0x0C030002, 0x0C030102, 0x0C030202,
	0x18030302, 0x18030402, 0x18030502, 0x18030602, 0x1C030702, 0x0C030082,
	0x0C030182, 0x0C030282, 0x18030382, 0x18030482, 0x18030582, 0x18030682,
	0x1C030782, 0x0C030042, 0x0C030142, 0x0C030242, 0x18030342, 0x18030442,
	0x18030542, 0x18030642, 0x1C030742
};

unsigned int phy_info_6051z_len = ARRAY_SIZE(phy_info_6051z);

/* Channel rx filter decision table of the USE_GENERIC_DECI_TBL build. */
const u16 generic_deci_tbl[] = {
	SSV6XXX_NG_SET_DEC_TBL(0x1e, 0x3e, SSV6XXX_NG_ACTION_RESET_NAV, SSV6XXX_NG_FRAME_DROP),
	SSV6XXX_NG_SET_DEC_TBL(0x18, 0x3e, SSV6XXX_NG_ACTION_SIGNAL_ACK, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x1a, 0x3f, SSV6XXX_NG_ACTION_DO_NOTHING, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x10, 0x38, SSV6XXX_NG_ACTION_DO_NOTHING, SSV6XXX_NG_FRAME_DROP),
	0,
	0,
	0,
	SSV6XXX_NG_SET_DEC_TBL(0x05, 0x3f, SSV6XXX_NG_ACTION_SIGNAL_ACK, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x0b, 0x3f, SSV6XXX_NG_ACTION_SIGNAL_ACK, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x01, 0x3d, SSV6XXX_NG_ACTION_SIGNAL_ACK, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x00, 0x00, SSV6XXX_NG_ACTION_DO_NOTHING, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x00, 0x00, SSV6XXX_NG_ACTION_SIGNAL_ACK, SSV6XXX_NG_FRAME_ACCEPT),
	SSV6XXX_NG_SET_DEC_TBL(0x00, 0x00, SSV6XXX_NG_ACTION_DO_NOTHING, SSV6XXX_NG_FRAME_DROP),
	SSV6XXX_NG_SET_DEC_TBL(0x00, 0x00, SSV6XXX_NG_ACTION_UPDATE_NAV, SSV6XXX_NG_FRAME_DROP),
	SSV6XXX_NG_SET_DEC_TBL(0x00, 0x00, SSV6XXX_NG_ACTION_RESET_NAV, SSV6XXX_NG_FRAME_DROP),
	SSV6XXX_NG_SET_DEC_TBL(0x00, 0x00, SSV6XXX_NG_ACTION_SIGNAL_ACK, SSV6XXX_NG_FRAME_DROP),
	0x2008,
	0x1001,
	0x0400,
	0x0400,
	0x2000,
	0x800E,
	0x0800,
	0x0B88,
	0x0800,
};

unsigned int generic_deci_tbl_len = ARRAY_SIZE(generic_deci_tbl);

/* init_iqk_cfg: crystal and TX gain fields are filled in by init_hw(). */
struct ssv6xxx_iqk_cfg init_iqk_cfg = {
	.cfg_xtal = SSV6XXX_IQK_CFG_XTAL_26M,
	.cfg_pa = SSV6XXX_IQK_CFG_PA_DEF,
	.cfg_tssi_trgt = 26,
	.cfg_tssi_div = 3,
	.cfg_def_tx_scale_11b = 0x75,
	.cfg_def_tx_scale_11b_p0d5 = 0x75,
	.cfg_def_tx_scale_11g = 0x80,
	.cfg_def_tx_scale_11g_p0d5 = 0x80,
	.cmd_sel = SSV6XXX_IQK_CMD_INIT_CALI,
	.argv = SSV6XXX_IQK_TEMPERATURE + SSV6XXX_IQK_RXDC +
		SSV6XXX_IQK_RXRC + SSV6XXX_IQK_TXDC + SSV6XXX_IQK_TXIQ +
		SSV6XXX_IQK_RXIQ,
};
