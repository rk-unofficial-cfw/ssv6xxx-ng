/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - kernel-independent helpers
 *
 * Everything in here is plain arithmetic over explicit-width integers so it
 * can be built and unit tested from userspace (see Makefile.test) as well as
 * linked into the module.
 *
 * Source: reference/ssv6xxx/{hwif/sdio/sdio.c,smac/dev.c,smac/efuse.c}.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_UTIL_H_
#define _SSV6XXX_NG_UTIL_H_

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/bug.h>
#else
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
#endif

#ifndef BIT
#define BIT(n) (1ul << (n))
#endif

#if !defined(__KERNEL__)
#define BUILD_BUG_ON(cond) ((void)sizeof(char[1 - 2 * !!(cond)]))
#endif

/*
 * The vendor generated register/bitfield/descriptor headers are used as-is,
 * so the structures the register sequences are written with come from the
 * same definitions the reference driver uses.
 *
 * CONFIG_SSV_CABRIO_E selects the Cabrio-E shapes inside those headers; it is
 * the only variant any shipped vendor build compiled (it is set in both
 * config.mak and platform-config.mak), so it is pinned here rather than
 * exposed as a knob.
 */
#define CONFIG_SSV_CABRIO_E 1

#include "regs/ssv6200_reg.h"
#include "regs/ssv6200_aux.h"
#include "regs/ssv6200_common.h"

#ifndef __packed
#define __packed __attribute__((packed))
#endif

/*
 * Descriptor geometry, from the vendor headers pulled in above. The values
 * are asserted in the unit tests because the firmware depends on them.
 */
#define SSV6XXX_NG_TX_DESC_LEN	SSV6XXX_TX_DESC_LEN
#define SSV6XXX_NG_RX_DESC_LEN	SSV6XXX_RX_DESC_LEN

/* PHY info table split, as uploaded by init_mac(). */
#define SSV6XXX_NG_PHY_INFO_TBL1_SIZE	39
#define SSV6XXX_NG_PHY_INFO_TBL2_SIZE	39
#define SSV6XXX_NG_PHY_INFO_TBL3_SIZE	8

/* ------------------------------------------------------------------------ */
/* Firmware download arithmetic                                              */
/* ------------------------------------------------------------------------ */

#define SSV6XXX_NG_FW_BLOCK_SIZE		0x8000
#define SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE	1024
#define SSV6XXX_NG_FW_CHECKSUM_INIT		0x12345678u
#define SSV6XXX_NG_FW_TAIL_PAD			0xa5
#define SSV6XXX_NG_FW_ATTEMPTS			3
#define SSV6XXX_NG_FW_STATUS_MASK		0x00ff0000u
/*
 * Version the firmware publishes in ADR_TX_SEG once it runs.
 *
 * 16380 (0x3ffc) is what the shipped image reports: firmware/ssv6051-sw.bin
 * identifies itself as V7.6.0, built 2017-11-06, and the boot code writes this
 * literal into 0xc0000a10 (blob offset 0x1f40, literal at 0x2050). The vendor
 * reference expects 12978 instead (include/ssv_firmware_version.h, the
 * 6051.Q0.1009.15.000000 build of 2016-09-07), i.e. an older firmware than the
 * one that actually ships. 12978 does not appear anywhere in the shipped blob.
 */
#define SSV6XXX_NG_FW_VERSION			16380

/* ceil(size / 1024): the value published to ADR_TX_SEG as block_count<<16. */
u32 ssv6xxx_ng_fw_block_count(size_t size);

/*
 * SRAM write size of the tail: the 32 KiB remainder rounded up to whole 1 KiB
 * checksum blocks, i.e. ((res / 1024) + 1) * 1024. 0 when there is no
 * partial 32 KiB block.
 */
size_t ssv6xxx_ng_fw_tail_len(size_t size);

/*
 * Vendor checksum: FW_CHECKSUM_INIT + sum of the little-endian u32 words over
 * whole 1 KiB blocks, plus the tail block padded to 1 KiB with 0xA5, folded as
 * ((c >> 24) + (c >> 16) + (c >> 8) + c) & 0x0FF and shifted into the status
 * field (<< 16).
 */
u32 ssv6xxx_ng_fw_checksum(const u8 *data, size_t size);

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

/* ------------------------------------------------------------------------ */
/* SDIO interrupt mask encoding                                              */
/* ------------------------------------------------------------------------ */

/*
 * The Fn1 INT_MASK register masks a bit when it is 1, while the driver's
 * int_mask bookkeeping counts enabled bits: the register value is the
 * complement, truncated to the u8 the function register takes. Encoding the
 * complement here keeps the semantics in one testable place - hci_stop()
 * masks everything by passing 0 (register 0xff), not 0xffffffff (which
 * truncates to 0x00 and would enable all interrupts).
 */
static inline u8 ssv6xxx_ng_irq_mask_to_reg(u32 enabled)
{
	return (u8)~enabled;
}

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

/* ------------------------------------------------------------------------ */
/* A-MPDU                                                                   */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ampdu.h constants. AGGR_NUM_MAX is MAX_AGGR_NUM — the compile-time
 * upper bound: the wire arrays (ssn lists in the notify block) are sized
 * with it, while the aggregation fill and the per-TID agg_num_max use the
 * runtime knob ssv6xxx_ng_max_aggr_num() (vendor `volatile int
 * max_aggr_num`). BA_WINDOW is
 * SSV_AMPDU_BA_WINDOW_SIZE/SSV_AMPDU_WINDOW_SIZE, SN_MAX is the 12-bit
 * sequence number space.
 */
#define SSV6XXX_NG_AGGR_NUM_MAX		24
#define SSV6XXX_NG_BA_WINDOW		64
#define SSV6XXX_NG_SN_MAX		4096
#define SSV6XXX_NG_ILLEGAL_SN		0xffff
#define SSV6XXX_NG_AMPDU_DELIM_LEN	4
#define SSV6XXX_NG_AMPDU_FCS_LEN	4
#define SSV6XXX_NG_AMPDU_SIGNATURE	0x4e
#define SSV6XXX_NG_AMPDU_TX_NAV		48
#define SSV6XXX_NG_AMPDU_RETRY_MAX	3
#define SSV6XXX_NG_AMPDU_BA_FRAME_LEN	68

/*
 * Port of the vendor AMPDU_DELIMITER_st. The vendor relies on the compiler
 * laying out the two bitfields as one little-endian 16-bit word; the same
 * word is spelled out here so the wire format cannot change with the ABI:
 *   bits 0..3  reserved, 4..15 length (MPDU length + FCS)
 */
struct ssv6xxx_ng_ampdu_delimiter {
	u16 len_word;
	u8 crc;
	u8 signature;
} __attribute__((packed));

#define SSV6XXX_NG_DELIM_LEN_FIELD(d) \
	((u16)((d)->len_word >> 4) & 0x0fff)
#define SSV6XXX_NG_DELIM_WORD(reserved, length) \
	((u16)(((reserved) & 0xf) | (((length) & 0xfff) << 4)))

/*
 * Port of the vendor AMPDU_BLOCKACK_st (BlockAck response / BlockAckReq).
 * Vendor offsets: frame_control 0, duration 2, RA 4, TA 10, the BA control
 * word 16, the {tid_info:4, fragment:4, ssn:12} word 18, the bitmap 20.
 */
struct ssv6xxx_ng_ampdu_blockack {
	u16 frame_control;
	u16 duration;
	u8 ra[6];
	u8 ta[6];
	u16 ba_control;
	u16 tid_frag_ssn;
	u32 ba_sn_bit_map[2];
} __attribute__((packed));

#define SSV6XXX_NG_BA_TID(t) ((u8)((t) & 0x0f))
#define SSV6XXX_NG_BA_SSN(t) ((u16)(((t) >> 4) & 0x0fff))

/*
 * Port of the vendor _cal_ampdu_delm_half_crc()/_cal_ampdu_delm_crc(): the
 * delimiter CRC the firmware validates before it accepts an A-MPDU.
 */
u8 ssv6xxx_ng_ampdu_delm_half_crc(u8 value);
u8 ssv6xxx_ng_ampdu_delm_crc(const u8 *delimiter);

/*
 * Ports of the vendor _ssn_to_bit_idx()/_inc_bit_idx(): map a sequence number
 * to a bit in the BA bitmap {word, bit}.
 */
bool ssv6xxx_ng_ssn_to_bit_idx(u32 start_ssn, u32 mpdu_ssn, u32 *word_idx,
			       u32 *bit_idx);
bool ssv6xxx_ng_inc_bit_idx(u32 ssn_1st, u32 ssn_next, u32 *word_idx,
			    u32 *bit_idx);

/* SSV_a_minus_b_in_c(): distance between two 12-bit sequence numbers. */
u16 ssv6xxx_ng_sn_diff(u16 a, u16 b);

/*
 * The firmware retry ladder: 3/2/2 attempts at the HT data rate, with the
 * legacy control rate in every slot (the vendor ampdu_max_transmit_length[]
 * table is 0 for every legacy rate, so a legacy drate would disable
 * aggregation). The duration fields are filled in by the TX path.
 */
void ssv6xxx_ng_ampdu_build_ladder(u8 drate, u8 crate,
				   struct fw_rc_retry_params *out);

/* Vendor ampdu_max_transmit_length[] (smac/ssv_ht_rc.c), 39 entries. */
u16 ssv6xxx_ng_ampdu_max_tx_len(u8 fw_rate);

/* ------------------------------------------------------------------------ */
/* Efuse decoding                                                           */
/* ------------------------------------------------------------------------ */

#define SSV6XXX_NG_EFUSE_ID_LEN		6
#define SSV6XXX_NG_EFUSE_MAX_SECTION_MAP 7

struct ssv6xxx_ng_efuse {
	u8 r_calibration;
	u8 sar;
	u8 crystal_freq_offset;
	u8 tx_power_index_1;
	u8 tx_power_index_2;
	u8 mac[SSV6XXX_NG_EFUSE_ID_LEN];
	bool mac_valid;
};

/*
 * Decode the raw efuse map. Returns the vendor's "real content length" in
 * bits (0 = blank map). @out is always fully initialised.
 */
u16 ssv6xxx_ng_parse_efuse(const u8 *map, size_t len,
			   struct ssv6xxx_ng_efuse *out);

/* Copy a MAC and bump/drop the last octet so the pair stays unique. */
void ssv6xxx_ng_addr_increase_copy(u8 *dst, const u8 *src);

#endif /* _SSV6XXX_NG_UTIL_H_ */
