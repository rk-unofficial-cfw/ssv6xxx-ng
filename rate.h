/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - rate and frame timing arithmetic
 *
 * Firmware rate index spaces, the mapping to and from mac80211 rates, the
 * 802.11 header length and the frame duration arithmetic - all plain
 * arithmetic over explicit-width integers, so it can be built and unit tested
 * from userspace (see Makefile.test) as well as linked into the module.
 *
 * Everything here is consumed by more than one translation unit (tx.c, rx.c,
 * ampdu.c, main.c), which is why it does not live in any of them.
 *
 * Source: reference/ssv6xxx/{smac/ssv_rc.c,smac/ssv_ht_rc.c,smac/dev.c}.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_RATE_H_
#define _SSV6XXX_NG_RATE_H_

/* Vendor rate index spaces, flag mirrors and the base types (u8/u32/bool). */
#include "util.h"

/* ------------------------------------------------------------------------ */
/* Rate mapping                                                             */
/* ------------------------------------------------------------------------ */

/* Firmware rate index spaces (ssv_rc_common.h/RATE_TABLE_SIZE == 39). */
#define SSV6XXX_NG_RATE_CCK_FIRST	0
#define SSV6XXX_NG_RATE_CCK_LAST	3
#define SSV6XXX_NG_RATE_SHORTPRE_FIRST	4
#define SSV6XXX_NG_RATE_SHORTPRE_LAST	6
#define SSV6XXX_NG_RATE_OFDM_FIRST	7
#define SSV6XXX_NG_RATE_OFDM_LAST	14
#define SSV6XXX_NG_RATE_LGI_FIRST	15
#define SSV6XXX_NG_RATE_LGI_LAST	22
#define SSV6XXX_NG_RATE_SGI_FIRST	23
#define SSV6XXX_NG_RATE_SGI_LAST	30
#define SSV6XXX_NG_RATE_GF_FIRST	31
#define SSV6XXX_NG_RATE_GF_LAST		38
#define SSV6XXX_NG_RATE_TABLE_SIZE	39

#define SSV6XXX_NG_NUM_LEGACY_RATES	12

/* mac80211 rx_status flags this driver can report (mirrors RX_FLAG_*). */
#define SSV6XXX_NG_RX_HT		BIT(0)
#define SSV6XXX_NG_RX_SHORT_GI		BIT(1)
#define SSV6XXX_NG_RX_SHORT_PRE		BIT(2)
#define SSV6XXX_NG_RX_GREENFIELD	BIT(3)

/*
 * mac80211 tx_status rate flags this driver can report (mirrors
 * IEEE80211_TX_RC_*; the values are stable ABI). These are NOT the SSV6XXX_NG_RX_*
 * values above: those mirror the RX encoding and are consumed only inside
 * rx.c - writing the RX_* bits into info->status.rates[].flags maps HT onto
 * USE_RTS_CTS and loses MCS. A compile-time check against the real mac80211
 * values lives in ssv6xxx_ng_init() (main.c).
 */
#define SSV6XXX_NG_TX_RC_USE_SHORT_PREAMBLE	BIT(2)
#define SSV6XXX_NG_TX_RC_MCS			BIT(3)
#define SSV6XXX_NG_TX_RC_GREEN_FIELD		BIT(4)
#define SSV6XXX_NG_TX_RC_SHORT_GI		BIT(7)

/*
 * mac80211 band rate index + short-preamble flag -> firmware rate index.
 * Legacy indices 0..3 are CCK, 4..11 OFDM; a short preamble selects the
 * duplicate CCK entries 4..6 that the chip also accepts.
 */
u8 ssv6xxx_ng_rate_legacy_to_hw(unsigned int dot11_idx, bool short_pre);

/* HT MCS 0..7 -> firmware index (LGI 15..22, SGI 23..30). */
u8 ssv6xxx_ng_rate_ht_to_hw(unsigned int mcs, bool short_gi);

/*
 * Firmware rate index -> mac80211 (rate_idx, flags). Returns false and a safe
 * CCK 1 Mbps mapping for indices outside the table, so a corrupt RX
 * descriptor cannot index past the band's rate array.
 */
bool ssv6xxx_ng_rate_hw_to_mac(unsigned int fw_idx, u8 *rate_idx, u32 *flags);

/*
 * Firmware hw rate index -> (mac80211 rate_idx, IEEE80211_TX_RC_* flags) for a
 * tx status rate chain (SSV6XXX_NG_TX_RC_* mirrors). false for indices outside
 * the table; unlike rate_hw_to_mac() there is no fallback rate - the caller
 * keeps the rate the frame was queued with.
 */
bool ssv6xxx_ng_rate_hw_to_tx(u8 fw_idx, u8 *rate_idx, u16 *tx_flags);

/* Speed of a legacy (dot11 index) or HT (MCS) rate, in kbps. */
u32 ssv6xxx_ng_rate_kbps(bool is_ht, u8 idx, bool short_gi);

/*
 * Control (ACK/RTS/CTS) rate pinned to a data rate, the vendor's
 * ctrl_rate_idx column of ssv_11bgn_rate_table[] (smac/ssv_rc.c). Input and
 * output are firmware hw rate indices.
 */
u8 ssv6xxx_ng_ctrl_rate_of_hw(u8 hw_idx);

/* ------------------------------------------------------------------------ */
/* 802.11 header length and frame timing                                     */
/* ------------------------------------------------------------------------ */

#define SSV6XXX_NG_FCTL_FTYPE		0x000c
#define SSV6XXX_NG_FTYPE_MGMT		0x0000
#define SSV6XXX_NG_FTYPE_CTL		0x0004
#define SSV6XXX_NG_FTYPE_DATA		0x0008
#define SSV6XXX_NG_STYPE_MASK		0x00f0
#define SSV6XXX_NG_STYPE_QOS_DATA	0x0080
#define SSV6XXX_NG_STYPE_BACK_REQ	0x0080
#define SSV6XXX_NG_FCTL_ORDER		0x8000
#define SSV6XXX_NG_FCTL_TODS		0x0100
#define SSV6XXX_NG_FCTL_FROMDS		0x0200

#define SSV6XXX_NG_HT_SIGNAL_EXT	6
#define SSV6XXX_NG_HT_SIFS_TIME		10
#define SSV6XXX_NG_CCK_SIFS_TIME	10
#define SSV6XXX_NG_CCK_PREAMBLE_BITS	144
#define SSV6XXX_NG_CCK_PLCP_BITS	48
#define SSV6XXX_NG_OFDM_SIFS_TIME	16
#define SSV6XXX_NG_OFDM_PREAMBLE_TIME	20
#define SSV6XXX_NG_OFDM_PLCP_BITS	22
#define SSV6XXX_NG_OFDM_SYMBOL_TIME	4
#define SSV6XXX_NG_L_STF		8
#define SSV6XXX_NG_L_LTF		8
#define SSV6XXX_NG_L_SIG		4
#define SSV6XXX_NG_HT_SIG		8
#define SSV6XXX_NG_HT_STF		4
#define SSV6XXX_NG_ACK_LEN		14
#define SSV6XXX_NG_RTS_LEN		20
#define SSV6XXX_NG_CTS_LEN		14
#define SSV6XXX_NG_FCS_LEN		4

/* 802.11 header length in bytes, exactly as ssv6xxx_frame_hdrlen(). */
u8 ssv6xxx_ng_frame_hdrlen(u16 fc, bool is_ht);

/* CCK/OFDM duration in microseconds (ssv6xxx_non_ht_txtime()). */
u32 ssv6xxx_ng_non_ht_txtime(bool cck, u32 kbps, u32 frame_len,
			     bool short_preamble);

/* HT duration in microseconds (ssv6xxx_ht_txtime()). */
u32 ssv6xxx_ng_ht_txtime(u8 mcs, u32 frame_len, bool width40, bool short_gi,
			 bool greenfield);

/*
 * Frame duration arithmetic, split out of the vendor
 * ssv6xxx_set_frame_duration() so it can be unit tested: the same numbers go
 * into the TX descriptor and into every rc_params[] entry.
 *
 * One rate description: kbps plus what the PHY needs to know about it.
 * For rc_params[] the caller fills it from a firmware rate index
 * (ssv6xxx_ng_fw_rate_* below); for the single-MPDU path from the mac80211
 * rate the frame was queued with.
 */
struct ssv6xxx_ng_dur_rate {
	u32 kbps;
	u8 idx;			/* MCS when .is_ht, dot11 index otherwise */
	bool is_ht;
	bool cck;		/* legacy rate on the CCK PHY */
	bool sgi;
	bool ht40;
	bool greenfield;
	bool short_pre;
};

struct ssv6xxx_ng_dur_out {
	u32 ack_time;
	u32 rts_cts_nav;
	u32 frame_consume_time;
	u32 dl_length;
};

u32 ssv6xxx_ng_frame_duration(const struct ssv6xxx_ng_dur_rate *drate,
			      const struct ssv6xxx_ng_dur_rate *crate,
			      bool use_rts, bool use_cts, bool unicast, u16 len,
			      struct ssv6xxx_ng_dur_out *out);

/* Firmware rate index helpers (reference smac/ssv_rc.c ssv_11bgn_rate_table). */
bool ssv6xxx_ng_fw_rate_is_ht(u8 fw_rate);
u8 ssv6xxx_ng_fw_rate_mcs(u8 fw_rate);
bool ssv6xxx_ng_fw_rate_sgi(u8 fw_rate);
bool ssv6xxx_ng_fw_rate_cck(u8 fw_rate);
u32 ssv6xxx_ng_fw_rate_kbps(u8 fw_rate);

#endif /* _SSV6XXX_NG_RATE_H_ */
