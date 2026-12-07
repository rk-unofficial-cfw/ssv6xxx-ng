// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - TX data path
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_TX_H_
#define _SSV6XXX_NG_TX_H_

#include "ssv6xxx_ng.h"

/* kbps for a mac80211 (MCS or legacy index) rate selection. */
u32 ssv6xxx_ng_rate_kbps(bool is_ht, u8 idx, bool short_gi);

#endif /* _SSV6XXX_NG_TX_H_ */
