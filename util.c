// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - kernel-independent helpers
 *
 * Firmware download arithmetic, efuse map decoding and A-MPDU arithmetic.
 *
 * Ported verbatim from the vendor driver; see util.h for the mapping between
 * each function and its reference. Do not "improve" the arithmetic: the
 * firmware validates the results.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include "util.h"
/* ampdu_max_transmit_length[] is indexed by firmware rate index. */
#include "rate.h"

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
/* Firmware identification strings                                          */
/* ------------------------------------------------------------------------ */

/* Both are printf literals of the image itself; see ssv6xxx_ng_fw_ident(). */
static const char fw_ident_version_marker[] = "OS version: ";
static const char fw_ident_build_marker[] = "FW built at ";

/* Versions and build stamps are plain ASCII; anything else is code or padding. */
static bool fw_ident_printable(u8 c)
{
	return c >= 0x20 && c < 0x7f;
}

/* Bounded memmem(): the image is a raw load, not a NUL-terminated buffer. */
static const u8 *fw_ident_find(const u8 *img, size_t len, const char *needle)
{
	size_t nlen = strlen(needle);
	size_t i;

	if (!nlen || len < nlen)
		return NULL;

	for (i = 0; i + nlen <= len; i++) {
		if (!memcmp(img + i, needle, nlen))
			return img + i;
	}

	return NULL;
}

/*
 * Read the next printable C-string at or after *pos, skipping the padding in
 * between, and leave *pos on the terminating NUL. A string longer than
 * @outsize is truncated instead of rejected: the caller only prints it.
 */
static bool fw_ident_string(const u8 *img, size_t len, size_t *pos,
			    char *out, size_t outsize)
{
	size_t i = *pos, n = 0;

	while (i < len && !fw_ident_printable(img[i]))
		i++;

	while (i < len && fw_ident_printable(img[i])) {
		if (n + 1 < outsize)
			out[n++] = (char)img[i];
		i++;
	}

	out[n < outsize ? n : outsize - 1] = '\0';
	*pos = i;

	return n > 0;
}

/*
 * Skip the remainder of the printf literal the marker was found in, so the next
 * printable run is the literal's first argument and not the literal itself.
 */
static void fw_ident_skip_literal(const u8 *img, size_t len, size_t *pos)
{
	while (*pos < len && img[*pos] != '\0')
		(*pos)++;
}

bool ssv6xxx_ng_fw_ident(const u8 *img, size_t len,
			 struct ssv6xxx_ng_fw_ident *out)
{
	const u8 *marker;
	char target[16];
	size_t pos;

	if (!out)
		return false;

	memset(out, 0, sizeof(*out));
	if (!img || !len)
		return false;

	marker = fw_ident_find(img, len, fw_ident_version_marker);
	if (!marker)
		return false;

	pos = (size_t)(marker - img);
	fw_ident_skip_literal(img, len, &pos);
	if (!fw_ident_string(img, len, &pos, out->version, sizeof(out->version)))
		return false;

	/*
	 * The build literal takes three arguments - the firmware target, the
	 * date and the time - so the first one is read and dropped. Missing
	 * build strings only cost the date, not the version.
	 */
	marker = fw_ident_find(img, len, fw_ident_build_marker);
	if (!marker)
		return true;

	pos = (size_t)(marker - img);
	fw_ident_skip_literal(img, len, &pos);
	if (!fw_ident_string(img, len, &pos, target, sizeof(target)))
		return true;
	if (!fw_ident_string(img, len, &pos, out->date, sizeof(out->date)))
		return true;
	fw_ident_string(img, len, &pos, out->time, sizeof(out->time));

	return true;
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

/* ------------------------------------------------------------------------ */
/* Hardware decryption: what the payload looks like (RX diagnostics)        */
/* ------------------------------------------------------------------------ */

enum ssv6xxx_ng_sec_payload
ssv6xxx_ng_sec_payload_kind(const u8 *payload, u32 avail, bool amsdu)
{
	if (!payload || avail < 3)
		return SSV6XXX_NG_SEC_PAYLOAD_SHORT;

	/*
	 * An A-MSDU carries its first subframe header here (DA, SA, length), so
	 * the SNAP signature below says nothing about the crypto state. The
	 * subframe lengths would, but that is a second check with its own
	 * false-positive surface: reported, not guessed at.
	 */
	if (amsdu)
		return SSV6XXX_NG_SEC_PAYLOAD_AMSDU;

	/* LLC/SNAP: aa aa 03 followed by the OUI and the ethertype. */
	if (payload[0] == 0xaa && payload[1] == 0xaa && payload[2] == 0x03)
		return SSV6XXX_NG_SEC_PAYLOAD_SNAP;

	return SSV6XXX_NG_SEC_PAYLOAD_OPAQUE;
}

/*
 * The descriptor's own account of whether the security engine decrypted this
 * frame - the per-frame signal the driver needs before it can report
 * RX_FLAG_DECRYPTED (spec.md §5.8). Measured signature: decrypted frames carry
 * the station's WSID and RxResult 0x2a, untouched ones wsid 15 and RxResult
 * 0x3a.
 */
bool ssv6xxx_ng_rx_desc_decrypted(const struct ssv6200_rx_desc *desc)
{
	if (!desc)
		return false;

	return desc->wsid != SSV6XXX_NG_RX_WSID_NONE &&
	       !(desc->RxResult & SSV6XXX_NG_RX_RESULT_NO_CRYPTO);
}

/* ------------------------------------------------------------------------ */
/* TX power level arithmetic                                                */
/* ------------------------------------------------------------------------ */

unsigned int ssv6xxx_ng_tx_level_for_dbm(int anchor_dbm, int target_dbm,
					 unsigned int max_level)
{
	int steps;

	/*
	 * MAC80211 may hand down IEEE80211_UNSET_POWER_LEVEL (-128) when
	 * nothing is configured; it lands below the anchor and clamps, which is
	 * the quiet end, never an accidental maximum: only a target at or above
	 * the anchor means level 0.
	 */
	if (target_dbm >= anchor_dbm)
		return 0;

	steps = (anchor_dbm - target_dbm) * 2;
	if (steps < 0)
		steps = 0;

	if ((unsigned int)steps > max_level)
		return max_level;

	return (unsigned int)steps;
}
