/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - SSV6051 PHY info / decision tables
 *
 * The generated register tables (phy_setting, asic_rf_setting, wifi_tx_gain)
 * come verbatim from regs/ssv6200_configuration.h and are defined once, in
 * phy_tables.c, so init_hw() can patch the writable copies.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_PHY_TABLES_H_
#define _SSV6XXX_NG_PHY_TABLES_H_

#include "ssv6xxx_ng.h"

/* PHY info entry: duration / BA rate / ACK rate / L-length index. */
#define SET_PHY_INFO(_ctsdur, _ba_rate_idx, _ack_rate_idx, _llength_idx, \
		     _llength_enable) \
	((u32)((_ctsdur) << 16 | (_ba_rate_idx) << 10 | (_ack_rate_idx) << 4 | \
	       (_llength_idx) << 1 | (_llength_enable)))

#define SET_PHY_L_LENGTH(_l_ba, _l_rts, _l_cts_ack) \
	((u32)((_l_ba) << 12 | (_l_rts) << 6 | (_l_cts_ack)))

/* The vendor generated tables, defined (writable) in phy_tables.c. */
extern ssv_cabrio_reg phy_setting[];
extern ssv_cabrio_reg asic_rf_setting[];
extern const u32 wifi_tx_gain[];

extern unsigned int ssv6xxx_ng_phy_setting_len;
extern unsigned int ssv6xxx_ng_asic_rf_setting_len;
extern unsigned int ssv6xxx_ng_wifi_tx_gain_len;

extern u32 phy_info_tbl[];
extern unsigned int phy_info_tbl_len;

extern const u32 phy_info_6051z[];
extern unsigned int phy_info_6051z_len;

extern const u16 generic_deci_tbl[];
extern unsigned int generic_deci_tbl_len;

extern struct ssv6xxx_iqk_cfg init_iqk_cfg;

#endif /* _SSV6XXX_NG_PHY_TABLES_H_ */
