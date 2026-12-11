// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - hardware decryption (RX crypto offload)
 *
 * The security engine sits in the RX data path between MACRX and HWHCI
 * (ADR_RX_FLOW_DATA) and decrypts data frames against the key blocks the host
 * writes into the per-WSID SRAM key tables, selected by the pairwise/group
 * cipher fields of ADR_SCRT_SET and by the firmware's WSID watch list.
 * Decrypted frames reach the host with the IV, the MIC and the protected bit
 * gone; the driver marks them RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED and
 * mac80211 skips its own decryption.
 *
 * Scope (spec.md §5.8): RX only, CCMP and TKIP. The keys are programmed into
 * the hardware but .set_key() always returns -EOPNOTSUPP, so mac80211 keeps its
 * software key for TX (and as the RX key record); the hardware state only
 * decides the RX marking.
 *
 * Copyright (c) 2026 ilmich
 */

#ifndef _SSV6XXX_NG_SEC_H_
#define _SSV6XXX_NG_SEC_H_

#include "ssv6xxx_ng.h"

/*
 * The `hw_decrypt` module parameter gates the whole offload; main.c turns it
 * into the SSV6200_HW_CAP_SECURITY capability bit at probe time, so this
 * reads the capability, not the parameter.
 */
bool ssv6xxx_ng_hw_decrypt_enabled(struct ssv6xxx_ng_dev *d);

/* mac80211 .set_key(). */
int ssv6xxx_ng_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		       struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		       struct ieee80211_key_conf *key);

/*
 * Firmware WSID watch list bookkeeping, called from .sta_add()/.sta_remove().
 * Both are no-ops when the offload is disabled.
 */
void ssv6xxx_ng_sta_sec_add(struct ssv6xxx_ng_dev *d,
			    struct ssv6xxx_ng_sta *priv);
void ssv6xxx_ng_sta_sec_remove(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_sta *priv);

#endif /* _SSV6XXX_NG_SEC_H_ */
