/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - kernel-independent helpers
 *
 * The vendor register/descriptor headers (included below, used as-is by the
 * whole driver) plus the firmware download arithmetic, the efuse map decoding
 * and the A-MPDU arithmetic.
 *
 * Everything in here is plain arithmetic over explicit-width integers so it
 * can be built and unit tested from userspace (see Makefile.test) as well as
 * linked into the module. Rate and frame timing arithmetic is not here: it
 * has its own translation unit, rate.c/rate.h.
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

/*
 * Human-readable identification the image carries: the version ("V7.6.0"), the
 * build date ("Nov  6 2017") and the build time ("09:17:27"). They are the
 * arguments of the firmware's own soc_printf literals ("OS version: %s\n" and
 * "%s FW built at %s %s\n"), so they are found by scanning the image, never by
 * fixed offset.
 *
 * Nothing else exposes them: ADR_TX_SEG carries the numeric version only, the
 * firmware has no host command that returns its build string, and its rodata
 * cannot be read back out of SRAM (there is no SRAM read path, in this driver
 * or in the vendor's).
 */
struct ssv6xxx_ng_fw_ident {
	char version[12];
	char date[12];
	char time[12];
};

/*
 * Best effort: @out is always initialised to empty strings and false is
 * returned when either literal is missing (stripped image) or carries no
 * printable argument. Never fails the download.
 */
bool ssv6xxx_ng_fw_ident(const u8 *img, size_t len,
			 struct ssv6xxx_ng_fw_ident *out);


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
/* Hardware decryption: what the payload looks like (RX diagnostics)        */
/* ------------------------------------------------------------------------ */

/*
 * Classification of the bytes right after the 802.11 header of a data frame
 * this driver reports as RX_FLAG_DECRYPTED. mac80211 skips its own decryption
 * on that flag, so a frame the security engine passed through is delivered as
 * ciphertext with no counter anywhere (spec.md §5.8): this is the only
 * per-frame evidence that the IV and the MIC really were stripped.
 *
 * A decrypted data frame starts with the LLC/SNAP header, an A-MSDU with the
 * first subframe's DA (no SNAP to look for), an untouched CCMP/TKIP frame with
 * its IV/CCMP header - which begins with the PN, i.e. a counter, so it cannot
 * be mistaken for `aa aa 03`.
 */
enum ssv6xxx_ng_sec_payload {
	SSV6XXX_NG_SEC_PAYLOAD_SHORT,	/* fewer than 3 bytes: cannot tell */
	SSV6XXX_NG_SEC_PAYLOAD_SNAP,	/* aa aa 03: decrypted */
	SSV6XXX_NG_SEC_PAYLOAD_AMSDU,	/* A-MSDU present: nothing to check */
	SSV6XXX_NG_SEC_PAYLOAD_OPAQUE,	/* neither: still looks encrypted */
};

/*
 * @payload/@avail: bytes after the 802.11 header (NULL/0 when the frame is too
 * short to hold a header). @amsdu: the QoS control's A-MSDU-present bit.
 */
enum ssv6xxx_ng_sec_payload
ssv6xxx_ng_sec_payload_kind(const u8 *payload, u32 avail, bool amsdu);

/*
 * The descriptor's own account of whether the security engine ran, measured
 * 2026-12 on an RK322x (spec.md §5.8): a frame it decrypted arrives with the
 * station's WSID and RxResult 0x2a, a frame it left untouched with wsid 15 (the
 * MAC bound it to no WSID) and RxResult 0x3a - bit 4 set on the same 0x2a
 * baseline. Both conditions are required: either alone is a guess about what
 * the firmware means, the pair is the observed signature.
 */
#define SSV6XXX_NG_RX_WSID_NONE		0x0f
#define SSV6XXX_NG_RX_RESULT_NO_CRYPTO	0x10

bool ssv6xxx_ng_rx_desc_decrypted(const struct ssv6200_rx_desc *desc);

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

/* ------------------------------------------------------------------------ */
/* TX power level arithmetic                                                */
/* ------------------------------------------------------------------------ */

#define SSV6XXX_NG_TX_LEVEL_MAX	14

/*
 * Index into wifi_tx_gain[] for a target EIRP: level 0 is the anchor power,
 * every step is -0.5 dB (vendor script/sta.cfg.template). A target at or above
 * the anchor stays at level 0, anything below is rounded to the nearest step
 * and clamped to @max_level.
 */
unsigned int ssv6xxx_ng_tx_level_for_dbm(int anchor_dbm, int target_dbm,
					 unsigned int max_level);

#endif /* _SSV6XXX_NG_UTIL_H_ */
