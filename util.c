// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - kernel-independent helpers
 *
 * Ported verbatim from the vendor driver; see util.h for the mapping between
 * each function and its reference. Do not "improve" the arithmetic: the
 * firmware validates the results.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "util.h"

#ifdef __KERNEL__
#include <linux/string.h>
#else
#include <string.h>
#endif

/* ------------------------------------------------------------------------ */
/* Firmware download arithmetic                                              */
/* ------------------------------------------------------------------------ */

u32 ssv6xxx_ng_fw_block_count(size_t size)
{
	size_t blocks = size / SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE;

	if (size % SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE)
		blocks++;

	return (u32)blocks;
}

size_t ssv6xxx_ng_fw_tail_len(size_t size)
{
	size_t res = size % SSV6XXX_NG_FW_BLOCK_SIZE;

	if (!res)
		return 0;

	return ((res / SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE) + 1) *
	       SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE;
}

static u32 fw_sum_words(u32 acc, const u8 *data, size_t len)
{
	size_t words = len / sizeof(u32);
	size_t i;

	for (i = 0; i < words; i++) {
		u32 w;

		memcpy(&w, data + i * sizeof(w), sizeof(w));
		acc += w;
	}

	return acc;
}

u32 ssv6xxx_ng_fw_checksum(const u8 *data, size_t size)
{
	size_t covered = (size / SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE) *
			 SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE;
	size_t res = size - covered;
	u32 c = SSV6XXX_NG_FW_CHECKSUM_INIT;
	u8 tail[SSV6XXX_NG_FW_CHECKSUM_BLOCK_SIZE];

	if (!data)
		return 0;

	c = fw_sum_words(c, data, covered);

	if (res) {
		memset(tail, SSV6XXX_NG_FW_TAIL_PAD, sizeof(tail));
		memcpy(tail, data + covered, res);
		c = fw_sum_words(c, tail, sizeof(tail));
	}

	c = ((c >> 24) + (c >> 16) + (c >> 8) + c) & 0x0ff;

	return c << 16;
}

/* ------------------------------------------------------------------------ */
/* Rate mapping                                                             */
/* ------------------------------------------------------------------------ */

/* CCK duplicate entries 4..6 carry the short-preamble rates 2/5.5/11 Mbps. */
u8 ssv6xxx_ng_rate_legacy_to_hw(unsigned int dot11_idx, bool short_pre)
{
	if (dot11_idx <= 3) {
		if (short_pre && dot11_idx >= 1)
			return (u8)(dot11_idx + 3);	/* 1..3 -> 4..6 */
		return (u8)dot11_idx;
	}

	if (dot11_idx >= 4 && dot11_idx <= 11)
		return (u8)(dot11_idx + 3);		/* 4..11 -> 7..14 */

	return SSV6XXX_NG_RATE_CCK_FIRST;
}

u8 ssv6xxx_ng_rate_ht_to_hw(unsigned int mcs, bool short_gi)
{
	if (mcs > 7)
		mcs = 7;

	return (u8)((short_gi ? SSV6XXX_NG_RATE_SGI_FIRST :
				SSV6XXX_NG_RATE_LGI_FIRST) +
		    mcs);
}

/*
 * The vendor's ctrl_rate_idx column of ssv_11bgn_rate_table[]
 * (smac/ssv_rc.c): the control rate pinned to each data rate. CCK long
 * preamble 1 Mbit acknowledges at 1 Mbit, 2/5.5/11 Mbit at 2 Mbit, the
 * short-preamble CCK entries at short-preamble 2 Mbit; OFDM 6/9 Mbit at
 * 6 Mbit, 12/18 Mbit at 12 Mbit, 24 Mbit and above at 24 Mbit; MCS0 at
 * 6 Mbit, MCS1-2 at 12 Mbit, MCS3 and above at 24 Mbit, LGI/SGI/GF alike.
 */
u8 ssv6xxx_ng_ctrl_rate_of_hw(u8 hw_idx)
{
	if (hw_idx <= SSV6XXX_NG_RATE_CCK_LAST)
		return hw_idx ? 1 : 0;
	if (hw_idx <= SSV6XXX_NG_RATE_SHORTPRE_LAST)
		return SSV6XXX_NG_RATE_SHORTPRE_FIRST;
	if (hw_idx <= SSV6XXX_NG_RATE_OFDM_FIRST + 1)
		return SSV6XXX_NG_RATE_OFDM_FIRST;
	if (hw_idx <= SSV6XXX_NG_RATE_OFDM_FIRST + 3)
		return SSV6XXX_NG_RATE_OFDM_FIRST + 2;
	if (hw_idx <= SSV6XXX_NG_RATE_OFDM_LAST)
		return SSV6XXX_NG_RATE_OFDM_FIRST + 4;
	if (hw_idx < SSV6XXX_NG_RATE_TABLE_SIZE) {
		u8 mcs = ssv6xxx_ng_fw_rate_mcs(hw_idx);

		if (mcs == 0)
			return SSV6XXX_NG_RATE_OFDM_FIRST;
		if (mcs <= 2)
			return SSV6XXX_NG_RATE_OFDM_FIRST + 2;
		return SSV6XXX_NG_RATE_OFDM_FIRST + 4;
	}

	/* Beyond the table: acknowledge at the lowest legacy rate. */
	return SSV6XXX_NG_RATE_CCK_FIRST;
}

bool ssv6xxx_ng_rate_hw_to_mac(unsigned int fw_idx, u8 *rate_idx, u32 *flags)
{
	u32 f = 0;
	u8 idx;

	if (!rate_idx || !flags)
		return false;

	/*
	 * Entries 0..3 are the long-preamble CCK rates and carry no
	 * short-preamble flag: the vendor table sets RC_FLAG_SHORT_PREAMBLE
	 * on the duplicate entries 4..6 only (`ssv_11bgn_rate_table[]`,
	 * smac/ssv_rc.c), and ssv6xxx_rc_mac8011_rate_idx() reports exactly
	 * that.
	 */
	if (fw_idx <= SSV6XXX_NG_RATE_CCK_LAST) {
		idx = (u8)fw_idx;
	} else if (fw_idx >= SSV6XXX_NG_RATE_SHORTPRE_FIRST &&
		   fw_idx <= SSV6XXX_NG_RATE_SHORTPRE_LAST) {
		idx = (u8)(fw_idx - 3);			/* 4..6 -> 1..3 */
		f |= SSV6XXX_NG_RX_SHORT_PRE;
	} else if (fw_idx >= SSV6XXX_NG_RATE_OFDM_FIRST &&
		   fw_idx <= SSV6XXX_NG_RATE_OFDM_LAST) {
		idx = (u8)(fw_idx - SSV6XXX_NG_RATE_OFDM_FIRST + 4);
	} else if (fw_idx >= SSV6XXX_NG_RATE_LGI_FIRST &&
		   fw_idx <= SSV6XXX_NG_RATE_GF_LAST) {
		idx = (u8)((fw_idx - SSV6XXX_NG_RATE_LGI_FIRST) % 8);
		f |= SSV6XXX_NG_RX_HT;
		if (fw_idx >= SSV6XXX_NG_RATE_SGI_FIRST &&
		    fw_idx <= SSV6XXX_NG_RATE_SGI_LAST)
			f |= SSV6XXX_NG_RX_SHORT_GI;
		else if (fw_idx >= SSV6XXX_NG_RATE_GF_FIRST)
			f |= SSV6XXX_NG_RX_GREENFIELD;
	} else {
		*rate_idx = 0;
		*flags = 0;
		return false;
	}

	*rate_idx = idx;
	*flags = f;
	return true;
}

bool ssv6xxx_ng_rate_hw_to_tx(u8 fw_idx, u8 *rate_idx, u16 *tx_flags)
{
	u32 f;
	u8 idx;

	if (!rate_idx || !tx_flags)
		return false;

	if (!ssv6xxx_ng_rate_hw_to_mac(fw_idx, &idx, &f))
		return false;

	*rate_idx = idx;
	*tx_flags = 0;
	if (f & SSV6XXX_NG_RX_HT)
		*tx_flags |= SSV6XXX_NG_TX_RC_MCS;
	if (f & SSV6XXX_NG_RX_SHORT_GI)
		*tx_flags |= SSV6XXX_NG_TX_RC_SHORT_GI;
	if (f & SSV6XXX_NG_RX_SHORT_PRE)
		*tx_flags |= SSV6XXX_NG_TX_RC_USE_SHORT_PREAMBLE;
	if (f & SSV6XXX_NG_RX_GREENFIELD)
		*tx_flags |= SSV6XXX_NG_TX_RC_GREEN_FIELD;

	return true;
}

/* ------------------------------------------------------------------------ */
/* Rate table (vendor smac/ssv_rc.c:ssv_11bgn_rate_table)                   */
/* ------------------------------------------------------------------------ */

static const u32 legacy_kbps[SSV6XXX_NG_NUM_LEGACY_RATES] = {
	1000, 2000, 5500, 11000, 6000, 9000, 12000, 18000,
	24000, 36000, 48000, 54000,
};

static const u32 ht_mcs_kbps[8] = {
	6500, 13000, 19500, 26000, 39000, 52000, 58500, 65000,
};

static const u32 ht_mcs_kbps_sgi[8] = {
	7200, 14400, 21700, 28900, 43300, 57800, 65000, 72200,
};

u32 ssv6xxx_ng_rate_kbps(bool is_ht, u8 idx, bool short_gi)
{
	if (is_ht)
		return (idx <= 7) ? (short_gi ? ht_mcs_kbps_sgi[idx] :
					 ht_mcs_kbps[idx]) : 6500;

	return (idx < SSV6XXX_NG_NUM_LEGACY_RATES) ? legacy_kbps[idx] : 1000;
}

/* ------------------------------------------------------------------------ */
/* 802.11 header length                                                     */
/* ------------------------------------------------------------------------ */

/*
 * ssv6xxx_frame_hdrlen() indexes CTRL_FLEN[] with
 * ((frame_control - IEEE80211_STYPE_BACK_REQ) >> 4). The subtraction is done
 * on the full 16-bit control word, so only the subtypes 0x0080..0x00e0 land
 * inside the table; anything else falls back to the default 24.
 */
u8 ssv6xxx_ng_frame_hdrlen(u16 fc, bool is_ht)
{
	static const u8 ctrl_len[] = { 16, 16, 16, 16, 10, 10, 16, 16 };
	u16 ftype = fc & SSV6XXX_NG_FCTL_FTYPE;
	u8 hdr_len = 24;

	if (ftype == SSV6XXX_NG_FTYPE_CTL) {
		u16 idx = (u16)((fc - SSV6XXX_NG_STYPE_BACK_REQ) >> 4);

		if (idx < sizeof(ctrl_len) / sizeof(ctrl_len[0]))
			hdr_len = ctrl_len[idx];
	} else if (ftype == SSV6XXX_NG_FTYPE_MGMT) {
		if ((fc & SSV6XXX_NG_FCTL_ORDER) && is_ht)
			hdr_len += 4;
	} else {
		bool qos = (fc & SSV6XXX_NG_STYPE_MASK) ==
			   SSV6XXX_NG_STYPE_QOS_DATA;

		if ((fc & SSV6XXX_NG_FCTL_TODS) && (fc & SSV6XXX_NG_FCTL_FROMDS))
			hdr_len += 6;
		if (qos) {
			hdr_len += 2;
			if ((fc & SSV6XXX_NG_FCTL_ORDER) && is_ht)
				hdr_len += 4;
		}
	}

	return hdr_len;
}

u32 ssv6xxx_ng_non_ht_txtime(bool cck, u32 kbps, u32 frame_len,
			     bool short_preamble)
{
	u32 phy_time, num_bits, tx_time;

	if (!kbps)
		return 0;

	if (cck) {
		phy_time = SSV6XXX_NG_CCK_PREAMBLE_BITS +
			   SSV6XXX_NG_CCK_PLCP_BITS;
		if (short_preamble)
			phy_time >>= 1;
		num_bits = frame_len << 3;
		tx_time = SSV6XXX_NG_CCK_SIFS_TIME + phy_time +
			  ((num_bits * 1000) / kbps);
	} else {
		u32 bits_per_symbol =
			(kbps * SSV6XXX_NG_OFDM_SYMBOL_TIME) / 1000;
		u32 num_symbols;

		num_bits = SSV6XXX_NG_OFDM_PLCP_BITS + (frame_len << 3);
		num_symbols = (num_bits + bits_per_symbol - 1) / bits_per_symbol;
		tx_time = SSV6XXX_NG_OFDM_SIFS_TIME +
			  SSV6XXX_NG_OFDM_PREAMBLE_TIME +
			  (num_symbols * SSV6XXX_NG_OFDM_SYMBOL_TIME);
	}

	return tx_time;
}

u32 ssv6xxx_ng_ht_txtime(u8 mcs, u32 frame_len, bool width40, bool short_gi,
			 bool greenfield)
{
	static const u16 bits_per_symbol[8][2] = {
		{ 26, 54 },   { 52, 108 }, { 78, 162 }, { 104, 216 },
		{ 156, 324 }, { 208, 432 }, { 234, 486 }, { 260, 540 },
	};
	u32 nbits, nsymbits, duration, nsymbols;

	nbits = (frame_len << 3) + SSV6XXX_NG_OFDM_PLCP_BITS;
	nsymbits = bits_per_symbol[mcs % 8][width40 ? 1 : 0];
	nsymbols = (nbits + nsymbits - 1) / nsymbits;

	if (!short_gi) {
		duration = nsymbols << 2;
	} else {
		u32 half = ((nsymbols * 18) + 4) / 5;

		if (!greenfield)
			duration = ((half + 3) / 4) << 2;
		else
			duration = half;
	}

	duration += SSV6XXX_NG_L_STF + SSV6XXX_NG_L_LTF + SSV6XXX_NG_L_SIG +
		    SSV6XXX_NG_HT_SIG + SSV6XXX_NG_HT_STF +
		    (4 * 1 /* HT_LTF(1 stream) */) + SSV6XXX_NG_HT_SIGNAL_EXT;
	if (greenfield)
		duration -= 12;
	duration += SSV6XXX_NG_HT_SIFS_TIME;

	return duration;
}

/* ------------------------------------------------------------------------ */
/* Frame duration arithmetic                                                */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ssv6xxx_set_frame_duration() without the descriptor side effects.
 * ACK time uses the control rate, RTS/CTS NAV adds the frame time, and the HT
 * dl_length quantisation is the vendor's ((l - (SIGNAL_EXT + 20)) + 3) >> 2
 * doubled minus three.
 */
u32 ssv6xxx_ng_frame_duration(const struct ssv6xxx_ng_dur_rate *drate,
			      const struct ssv6xxx_ng_dur_rate *crate,
			      bool use_rts, bool use_cts, bool unicast, u16 len,
			      struct ssv6xxx_ng_dur_out *out)
{
	u32 frame_time, ack_time = 0;
	u32 rts_cts_nav = 0, frame_consume_time = 0, l_length = 0;

	if (!out)
		return 0;

	out->rts_cts_nav = 0;
	out->frame_consume_time = 0;
	out->dl_length = 0;

	if (!drate || !crate) {
		out->ack_time = 0;
		return 0;
	}

	if (drate->is_ht)
		frame_time = ssv6xxx_ng_ht_txtime(drate->idx, len, drate->ht40,
						  drate->sgi, drate->greenfield);
	else
		frame_time = ssv6xxx_ng_non_ht_txtime(drate->cck, drate->kbps,
						      len, drate->short_pre);

	if (unicast)
		ack_time = ssv6xxx_ng_non_ht_txtime(crate->cck, crate->kbps,
						    SSV6XXX_NG_ACK_LEN,
						    drate->short_pre);

	if (use_rts) {
		rts_cts_nav = frame_time + ack_time;
		rts_cts_nav += ssv6xxx_ng_non_ht_txtime(crate->cck, crate->kbps,
							SSV6XXX_NG_CTS_LEN,
							drate->short_pre);
		frame_consume_time = rts_cts_nav;
		frame_consume_time += ssv6xxx_ng_non_ht_txtime(
			crate->cck, crate->kbps, SSV6XXX_NG_RTS_LEN,
			drate->short_pre);
	} else if (use_cts) {
		rts_cts_nav = frame_time + ack_time;
		frame_consume_time = rts_cts_nav;
		frame_consume_time += ssv6xxx_ng_non_ht_txtime(
			crate->cck, crate->kbps, SSV6XXX_NG_CTS_LEN,
			drate->short_pre);
	}

	if (drate->is_ht) {
		l_length = frame_time - SSV6XXX_NG_HT_SIFS_TIME;
		l_length = (l_length - (SSV6XXX_NG_HT_SIGNAL_EXT + 20) + 3) >> 2;
		l_length += (l_length << 1) - 3;
	}

	out->ack_time = ack_time;
	out->rts_cts_nav = rts_cts_nav;
	out->frame_consume_time = (frame_consume_time >> 5) + 1;
	out->dl_length = l_length;

	return ack_time;
}

/* ------------------------------------------------------------------------ */
/* Firmware rate index properties                                           */
/* ------------------------------------------------------------------------ */

bool ssv6xxx_ng_fw_rate_is_ht(u8 fw_rate)
{
	return fw_rate >= SSV6XXX_NG_RATE_LGI_FIRST;
}

u8 ssv6xxx_ng_fw_rate_mcs(u8 fw_rate)
{
	if (fw_rate < SSV6XXX_NG_RATE_LGI_FIRST)
		return 0;

	return (u8)((fw_rate - SSV6XXX_NG_RATE_LGI_FIRST) % 8);
}

bool ssv6xxx_ng_fw_rate_sgi(u8 fw_rate)
{
	return fw_rate >= SSV6XXX_NG_RATE_SGI_FIRST &&
	       fw_rate <= SSV6XXX_NG_RATE_SGI_LAST;
}

bool ssv6xxx_ng_fw_rate_cck(u8 fw_rate)
{
	return fw_rate <= SSV6XXX_NG_RATE_SHORTPRE_LAST;
}

/*
 * rate_kbps column of the vendor ssv_11bgn_rate_table[], indexed by firmware
 * rate index.
 */
u32 ssv6xxx_ng_fw_rate_kbps(u8 fw_rate)
{
	static const u32 kbps[SSV6XXX_NG_RATE_TABLE_SIZE] = {
		1000,  2000,  5500,  11000, 2000,  5500,  11000, 6000,
		9000,  12000, 18000, 24000, 36000, 48000, 54000, 6500,
		13000, 19500, 26000, 39000, 52000, 58500, 65000, 7200,
		14400, 21700, 28900, 43300, 57800, 65000, 72200, 6500,
		13000, 19500, 26000, 39000, 52000, 58500, 65000,
	};

	if (fw_rate >= SSV6XXX_NG_RATE_TABLE_SIZE)
		return 1000;

	return kbps[fw_rate];
}

/* ------------------------------------------------------------------------ */
/* Efuse decoding                                                           */
/* ------------------------------------------------------------------------ */

/*
 * SSV_EFUSE_ITEM_TABLE[] of the vendor, as { offset, byte_cnts }: the walk
 * advances by (offset + byte_cnts) bits per decoded entry, i.e. 12 bits per
 * scalar entry and 52 bits over the MAC address.
 */
static const struct {
	u8 offset;
	u8 byte_cnts;
} efuse_items[] = {
	{ 4, 0 },	/* 0: unused */
	{ 4, 8 },	/* 1: R calibration result */
	{ 4, 8 },	/* 2: SAR result */
	{ 4, 48 },	/* 3: MAC address */
	{ 4, 8 },	/* 4: crystal frequency offset */
	{ 4, 8 },	/* 5: TX power index 1 */
	{ 4, 8 },	/* 6: TX power index 2 */
};

#define EFUSE_ITEM_LAST ((unsigned int)(sizeof(efuse_items) / \
					sizeof(efuse_items[0])) - 1)

/* Unaligned 16-bit read; a short tail reads as 0 instead of past the map. */
static u16 rd16(const u8 *p, size_t avail)
{
	u16 v = 0;

	if (avail >= 2)
		memcpy(&v, p, 2);
	else if (avail == 1)
		v = p[0];

	return v;
}

u16 ssv6xxx_ng_parse_efuse(const u8 *map, size_t len,
			   struct ssv6xxx_ng_efuse *out)
{
	u16 content_len = 0;
	u8 shift = 0;
	size_t pos = 0;
	unsigned int guard = 0;
	u8 idx;

	if (!out)
		return 0;

	memset(out, 0, sizeof(*out));

	if (!map || !len)
		return 0;

	/* A zero first byte means the efuse was never programmed. */
	if (map[0] == 0x00)
		return 0;

	do {
		if (pos >= len || guard++ > 4 * (EFUSE_ITEM_LAST + 1))
			break;

		idx = (map[pos] >> shift) & 0xf;

		switch (idx) {
		case 1:		/* R calibration */
		case 2:		/* SAR */
		case 4:		/* crystal frequency offset */
		case 5:		/* TX power index 1 */
		case 6: {	/* TX power index 2 */
			size_t vpos = (shift ? pos + 1 : pos);
			u8 value = (u8)((rd16(map + vpos, len - vpos) >>
					 (shift ? 0 : 4)) & 0xff);

			switch (idx) {
			case 1:
				out->r_calibration = value;
				break;
			case 2:
				out->sar = value;
				break;
			case 4:
				out->crystal_freq_offset = value;
				break;
			case 5:
				out->tx_power_index_1 = value;
				break;
			default:
				out->tx_power_index_2 = value;
				break;
			}
			content_len += efuse_items[idx].offset +
				       efuse_items[idx].byte_cnts;
			break;
		}

		case 3: {	/* MAC address */
			unsigned int i;

			if (shift) {
				size_t mpos = pos + 1;

				for (i = 0; i < SSV6XXX_NG_EFUSE_ID_LEN; i++)
					out->mac[i] = (mpos + i < len) ?
						      map[mpos + i] : 0;
			} else {
				for (i = 0; i < SSV6XXX_NG_EFUSE_ID_LEN; i++) {
					/*
					 * avail must not underflow: with
					 * pos + i past len the wrapping
					 * size_t would defeat rd16()'s own
					 * bounds guard and read two bytes
					 * beyond the map.
					 */
					size_t avail = (pos + i < len) ?
						       len - pos - i : 0;

					out->mac[i] = (u8)((rd16(map + pos + i,
								 avail) >> 4) &
							   0xff);
				}
			}
			out->mac_valid = true;
			content_len += efuse_items[idx].offset +
				       efuse_items[idx].byte_cnts;
			break;
		}

		default:
			idx = 0;
			break;
		}

		shift = content_len % 8;
		pos = content_len / 8;
	} while (idx != 0);

	return content_len;
}

void ssv6xxx_ng_addr_increase_copy(u8 *dst, const u8 *src)
{
	unsigned int i;

	for (i = 0; i < 5; i++)
		dst[i] = src[i];

	if (src[5] & 0x1)
		dst[5] = src[5] - 1;
	else
		dst[5] = src[5] + 1;
}

/* ------------------------------------------------------------------------ */
/* A-MPDU                                                                   */
/* ------------------------------------------------------------------------ */

/*
 * Port of _cal_ampdu_delm_half_crc() (reference/ssv6xxx/smac/ampdu.c). The
 * firmware rejects an A-MPDU whose delimiter CRC does not match, so this
 * arithmetic is reproduced exactly: (v >> 1) | (v << 7) is done in 32 bits and
 * then truncated, as the vendor does, and 0x30 masks the shifted nibble.
 */
u8 ssv6xxx_ng_ampdu_delm_half_crc(u8 value)
{
	u32 c32 = value, v32 = value;

	c32 ^= (v32 >> 1) | (v32 << 7);
	c32 ^= (v32 >> 2);
	if (v32 & 2)
		c32 ^= 0xc0;
	c32 ^= ((v32 << 4) & 0x30);

	return (u8)c32;
}

u8 ssv6xxx_ng_ampdu_delm_crc(const u8 *delimiter)
{
	u8 crc = 0xcf;

	if (!delimiter)
		return 0;

	crc ^= ssv6xxx_ng_ampdu_delm_half_crc(delimiter[0]);
	crc = ssv6xxx_ng_ampdu_delm_half_crc(crc) ^
	      ssv6xxx_ng_ampdu_delm_half_crc(delimiter[1]);

	return (u8)~crc;
}

/*
 * Port of _ssn_to_bit_idx(). A forward distance below the window size is the
 * bit index; a backward distance wraps modulo 4096, and anything smaller than
 * the wrap window is an out-of-window sequence number.
 */
bool ssv6xxx_ng_ssn_to_bit_idx(u32 start_ssn, u32 mpdu_ssn, u32 *word_idx,
			       u32 *bit_idx)
{
	u32 ret_bit_idx, ret_word_idx = 0;
	s32 diff = (s32)mpdu_ssn - (s32)start_ssn;

	if (!word_idx || !bit_idx)
		return false;

	if (diff >= 0) {
		if (diff >= SSV6XXX_NG_BA_WINDOW) {
			*word_idx = 0;
			*bit_idx = 0;
			return false;
		}
		ret_bit_idx = (u32)diff;
	} else {
		diff = -diff;
		if (diff <= (SSV6XXX_NG_SN_MAX - SSV6XXX_NG_BA_WINDOW)) {
			*word_idx = 0;
			*bit_idx = 0;
			return false;
		}
		ret_bit_idx = SSV6XXX_NG_SN_MAX - (u32)diff;
	}

	if (ret_bit_idx >= 32) {
		ret_bit_idx -= 32;
		ret_word_idx = 1;
	}

	*bit_idx = ret_bit_idx;
	*word_idx = ret_word_idx;

	return true;
}

/*
 * Port of _inc_bit_idx(): advance the bitmap position by the distance between
 * two sequence numbers, wrapping across the 4096 boundary. A forward jump of
 * less than 4096-64 is treated as a wrap (it can only be a reordered pair).
 */
bool ssv6xxx_ng_inc_bit_idx(u32 ssn_1st, u32 ssn_next, u32 *word_idx,
			    u32 *bit_idx)
{
	u32 ret_word_idx, ret_bit_idx;
	s32 diff;

	if (!word_idx || !bit_idx)
		return false;

	ret_word_idx = *word_idx;
	ret_bit_idx = *bit_idx;

	diff = (s32)ssn_1st - (s32)ssn_next;
	if (diff > 0) {
		if (diff < (SSV6XXX_NG_SN_MAX - SSV6XXX_NG_BA_WINDOW))
			return false;
		diff = SSV6XXX_NG_SN_MAX - diff;
	} else {
		diff = -diff;
	}

	ret_bit_idx += (u32)diff;
	if (ret_bit_idx >= 32) {
		ret_bit_idx -= 32;
		ret_word_idx++;
	}

	*word_idx = ret_word_idx;
	*bit_idx = ret_bit_idx;

	return true;
}

/* SSV_a_minus_b_in_c(a, b, SSV_AMPDU_seq_num_max). */
u16 ssv6xxx_ng_sn_diff(u16 a, u16 b)
{
	if (a >= b)
		return (u16)(a - b);

	return (u16)(SSV6XXX_NG_SN_MAX - b + a);
}

/* Vendor 3/2/2 firmware retry ladder (ssv_ht_rc.c FIXED_RATE path). */
void ssv6xxx_ng_ampdu_build_ladder(u8 drate, u8 crate,
				   struct fw_rc_retry_params *out)
{
	static const u8 counts[SSV62XX_TX_MAX_RATES] = { 3, 2, 2 };
	unsigned int i;

	if (!out)
		return;

	for (i = 0; i < SSV62XX_TX_MAX_RATES; i++) {
		out[i].count = counts[i];
		out[i].drate = drate;
		out[i].crate = crate;
		out[i].rts_cts_nav = 0;
		out[i].frame_consume_time = 0;
		out[i].dl_length = 0;
		out[i].RSVD = 0;
	}
}

/*
 * ampdu_max_transmit_length[] of smac/ssv_ht_rc.c, verbatim. Indices 0..14
 * are the legacy rates and are 0 on purpose: the vendor refuses to aggregate
 * a frame whose lowest rate is legacy.
 */
static const u16 ampdu_max_transmit_length[SSV6XXX_NG_RATE_TABLE_SIZE] = {
	0,     0,     0,     0,     0,     0,     0,     0,     0,     0,
	0,     0,     0,     0,     0,     4600,  9200,  13800, 18500, 27700,
	37000, 41600, 46200, 5100,  10200, 15400, 20500, 30800, 41100, 46200,
	51300, 4600,  9200,  13800, 18500, 27700, 37000, 41600, 46200
};

u16 ssv6xxx_ng_ampdu_max_tx_len(u8 fw_rate)
{
	if (fw_rate >= SSV6XXX_NG_RATE_TABLE_SIZE)
		return 0;

	return ampdu_max_transmit_length[fw_rate];
}
