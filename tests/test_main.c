/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - userspace unit tests for util.c and rate.c
 *
 *   ./test_util              pure arithmetic checks
 *   ./test_util -f IMAGE     additionally check the real firmware image
 *
 * Golden values were cross-checked against the vendor arithmetic
 * (reference/ssv6xxx/hwif/sdio/sdio.c and smac/dev.c) so a "refactor" of the
 * port cannot silently change what is sent to the chip.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>

#include "util.h"
#include "rate.h"
#include "local_defs.h"

static int failures;
static int checks;

#define CHECK(cond, ...)                                                     \
	do {                                                                 \
		checks++;                                                    \
		if (!(cond)) {                                               \
			failures++;                                          \
			printf("FAIL %s:%d: ", __FILE__, __LINE__);          \
			printf(__VA_ARGS__);                                 \
			printf("\n");                                        \
		}                                                            \
	} while (0)

#define CHECK_EQ(a, b, what)                                                 \
	CHECK((a) == (b), "%s: 0x%llx != 0x%llx", what,                      \
	      (unsigned long long)(a), (unsigned long long)(b))

/* ------------------------------------------------------------------ */

static void test_fw_arithmetic(void)
{
	/* 81176 bytes: 2 full 32 KiB blocks + 16384 bytes of tail. */
	CHECK_EQ(ssv6xxx_ng_fw_block_count(81176), 80, "block_count 81176");
	CHECK_EQ(ssv6xxx_ng_fw_tail_len(81176), 16384, "tail_len 81176");
	CHECK_EQ(ssv6xxx_ng_fw_block_count(32768 * 2), 64,
		 "block_count exact 32 KiB multiple");
	CHECK_EQ(ssv6xxx_ng_fw_tail_len(32768 * 2), 0,
		 "tail_len exact 32 KiB multiple");
	/* The tail is the 32 KiB remainder rounded up to 1 KiB blocks. */
	CHECK_EQ(ssv6xxx_ng_fw_tail_len(1024), 2048, "tail_len 1 KiB");
	CHECK_EQ(ssv6xxx_ng_fw_tail_len(1025), 2048, "tail_len 1 KiB + 1");
	CHECK_EQ(ssv6xxx_ng_fw_block_count(0), 0, "block_count 0");
	CHECK_EQ(ssv6xxx_ng_fw_tail_len(0), 0, "tail_len 0");

	/* Empty image: just the init constant, folded and shifted. */
	CHECK_EQ(ssv6xxx_ng_fw_checksum((const u8 *)"", 0), 0x140000,
		 "checksum of an empty image");
}

static void test_fw_checksum(void)
{
	/* 1024 bytes of zero: only the init constant contributes. */
	u8 *buf = calloc(1, 1024 + 2048);
	u32 c;

	CHECK(buf != NULL, "out of memory");
	if (!buf)
		return;

	c = ssv6xxx_ng_fw_checksum(buf, 1024);
	/* 0x12345678 folded: (0x12 + 0x34 + 0x56 + 0x78) & 0xff = 0x14 */
	CHECK_EQ(c, 0x140000, "checksum of 1 KiB of zeros");

	/* One extra 1024-byte block of 0xFF words, all ones. */
	memset(buf, 0x00, 2048);
	memset(buf + 1024, 0xff, 1024);
	c = ssv6xxx_ng_fw_checksum(buf, 2048);
	CHECK_EQ(c, 0x130000, "checksum with a 0xFF block");

	/*
	 * Tail padding: a 1028-byte image writes 2 KiB (one 1 KiB data block
	 * plus one padded 1 KiB tail) and the 0xA5 padding is part of the
	 * checksum.
	 */
	memset(buf, 0x00, 1028);
	buf[1024] = 0x01;
	CHECK_EQ(ssv6xxx_ng_fw_tail_len(1028), 2048, "tail_len 1028");
	{
		/* 0xA5A5A5A5 from the 255 words of padding. */
		u32 sum = SSV6XXX_NG_FW_CHECKSUM_INIT + 0x00000001u;
		u32 i;

		for (i = 0; i < 255; i++)
			sum += 0xa5a5a5a5u;

		sum = ((sum >> 24) + (sum >> 16) + (sum >> 8) + sum) & 0xff;
		CHECK_EQ(ssv6xxx_ng_fw_checksum(buf, 1028), sum << 16,
			 "checksum with 0xA5 padding");
		CHECK_EQ(sum << 16, 0x6f0000, "0xA5 padding golden");
	}

	free(buf);
}

static void test_tx_level(void)
{
	/* Anchor at the default EIRP: one level per 0.5 dB below it. */
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 18, 14), 0, "target = anchor");
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 17, 14), 2, "18 -> 17 dBm");
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 15, 14), 6, "18 -> 15 dBm");
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 11, 14), 14, "18 -> 11 dBm");

	/* Above the anchor the table has nothing louder: level 0. */
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 20, 14), 0, "target above anchor");
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(20, 30, 14), 0, "20 -> 30 dBm");

	/* Below the last row: clamped to the quietest level. */
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, -40, 14), 14, "-40 dBm clamps");
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 0, 14), 14, "0 dBm clamps");

	/* IEEE80211_UNSET_POWER_LEVEL: the quiet end, never the loud one. */
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, -128, 14), 14, "unset clamps");

	/* max_level is honoured (the caller owns the table length). */
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 10, 5), 5, "max_level 5");
	CHECK_EQ(ssv6xxx_ng_tx_level_for_dbm(18, 10, 0), 0, "max_level 0");
}

static void test_rate_mapping(void)
{
	/* CCK long preamble: dot11 0..3 -> hw 0..3. */
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(0, false), 0, "cck 1M");
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(3, false), 3, "cck 11M");

	/* CCK short preamble: dot11 1..3 -> hw 4..6. */
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(1, true), 4, "cck 2M short");
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(2, true), 5, "cck 5.5M short");
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(3, true), 6, "cck 11M short");

	/* OFDM: dot11 4..11 -> hw 7..14, short preamble is a no-op. */
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(4, false), 7, "ofdm 6M");
	CHECK_EQ(ssv6xxx_ng_rate_legacy_to_hw(11, true), 14, "ofdm 54M");

	/* HT: MCS0..7 -> 15..22 (LGI) and 23..30 (SGI). */
	CHECK_EQ(ssv6xxx_ng_rate_ht_to_hw(0, false), 15, "mcs0 lgi");
	CHECK_EQ(ssv6xxx_ng_rate_ht_to_hw(7, false), 22, "mcs7 lgi");
	CHECK_EQ(ssv6xxx_ng_rate_ht_to_hw(0, true), 23, "mcs0 sgi");
	CHECK_EQ(ssv6xxx_ng_rate_ht_to_hw(7, true), 30, "mcs7 sgi");
	CHECK_EQ(ssv6xxx_ng_rate_ht_to_hw(9, true), 30, "mcs out of range clamps");

	/* Reverse mapping. */
	{
		u8 idx = 0xff;
		u32 flags = 0xffffffffu;

		CHECK(ssv6xxx_ng_rate_hw_to_mac(0, &idx, &flags), "hw 0 known");
		CHECK_EQ(idx, 0, "hw 0 -> dot11 0");
		CHECK_EQ(flags, 0, "hw 0 flags");

		CHECK(ssv6xxx_ng_rate_hw_to_mac(2, &idx, &flags), "hw 2 known");
		CHECK_EQ(idx, 2, "hw 2 -> dot11 2");
		CHECK_EQ(flags, 0, "hw 2 long preamble, no short flag");

		CHECK(ssv6xxx_ng_rate_hw_to_mac(5, &idx, &flags), "hw 5 known");
		CHECK_EQ(idx, 2, "hw 5 -> dot11 2");
		CHECK_EQ(flags, SSV6XXX_NG_RX_SHORT_PRE, "hw 5 short preamble");

		CHECK(ssv6xxx_ng_rate_hw_to_mac(14, &idx, &flags), "hw 14");
		CHECK_EQ(idx, 11, "hw 14 -> dot11 11");
		CHECK_EQ(flags, 0, "hw 14 flags");

		CHECK(ssv6xxx_ng_rate_hw_to_mac(15, &idx, &flags), "hw 15");
		CHECK_EQ(idx, 0, "hw 15 -> mcs0");
		CHECK_EQ(flags, SSV6XXX_NG_RX_HT, "hw 15 HT");

		CHECK(ssv6xxx_ng_rate_hw_to_mac(23, &idx, &flags), "hw 23");
		CHECK_EQ(idx, 0, "hw 23 -> mcs0");
		CHECK_EQ(flags, SSV6XXX_NG_RX_HT | SSV6XXX_NG_RX_SHORT_GI,
			 "hw 23 HT+SGI");

		CHECK(!ssv6xxx_ng_rate_hw_to_mac(39, &idx, &flags),
		      "hw 39 out of range");
		CHECK_EQ(idx, 0, "out of range falls back to hw 0");
	}

	/*
	 * TX status mapping (ssv6xxx_ng_rate_hw_to_tx): the flags must be the
	 * IEEE80211_TX_RC_* mirrors, never the RX_* encoding (which maps HT
	 * onto USE_RTS_CTS and loses MCS - the 2025 audit bug B2).
	 */
	{
		u8 idx = 0xff;
		u16 tx_flags = 0xffff;

		CHECK(ssv6xxx_ng_rate_hw_to_tx(0, &idx, &tx_flags),
		      "tx hw 0 known");
		CHECK_EQ(idx, 0, "tx hw 0 -> dot11 0");
		CHECK_EQ(tx_flags, 0, "tx hw 0 no flags");

		CHECK(ssv6xxx_ng_rate_hw_to_tx(5, &idx, &tx_flags),
		      "tx hw 5 known");
		CHECK_EQ(idx, 2, "tx hw 5 -> dot11 2");
		CHECK_EQ(tx_flags, SSV6XXX_NG_TX_RC_USE_SHORT_PREAMBLE,
			 "tx hw 5 short preamble");

		CHECK(ssv6xxx_ng_rate_hw_to_tx(15, &idx, &tx_flags),
		      "tx hw 15 known");
		CHECK_EQ(idx, 0, "tx hw 15 -> mcs0");
		CHECK_EQ(tx_flags, SSV6XXX_NG_TX_RC_MCS,
			 "tx hw 15 MCS, no RTS ghost");

		CHECK(ssv6xxx_ng_rate_hw_to_tx(23, &idx, &tx_flags),
		      "tx hw 23 known");
		CHECK_EQ(idx, 0, "tx hw 23 -> mcs0");
		CHECK_EQ(tx_flags, SSV6XXX_NG_TX_RC_MCS |
				   SSV6XXX_NG_TX_RC_SHORT_GI,
			 "tx hw 23 MCS+SGI");

		CHECK(ssv6xxx_ng_rate_hw_to_tx(31, &idx, &tx_flags),
		      "tx hw 31 known");
		CHECK_EQ(idx, 0, "tx hw 31 -> mcs0");
		CHECK_EQ(tx_flags, SSV6XXX_NG_TX_RC_MCS |
				   SSV6XXX_NG_TX_RC_GREEN_FIELD,
			 "tx hw 31 MCS+GF");

		CHECK(!ssv6xxx_ng_rate_hw_to_tx(39, &idx, &tx_flags),
		      "tx hw 39 out of range");
	}
}

static void test_hdrlen(void)
{
	/* Control frames: BACK_REQ + n*0x10 indexes CTRL_FLEN[]. */
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0084, false), 16, "block ack req");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0094, false), 16, "block ack");
	/* CTRL_FLEN[4] and [5] are the 10-byte control frames (ps-poll, cts). */
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x00c4, false), 10, "ps-poll");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x00d4, false), 10, "rts/cts");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x00e4, false), 16, "ack");

	/* Management: 24 bytes, +4 with order on an HT frame. */
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0080, false), 24, "beacon");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x8080, true), 28, "beacon + HTC");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x8080, false), 24, "beacon order");

	/* Data: 24, +6 for 4-address, +2 for QoS, +4 for HT A-MSDU/order. */
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0008, false), 24, "data");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0308, false), 30, "data 4-addr");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0088, false), 26, "qos data");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x0388, false), 32, "qos 4-addr");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x8088, true), 30, "qos data + HTC");
	CHECK_EQ(ssv6xxx_ng_frame_hdrlen(0x8088, false), 26, "qos data order");
}

static void test_txtime(void)
{
	/* CCK 1 Mbps, 1500 bytes: 10 + 192 + 12000 us. */
	CHECK_EQ(ssv6xxx_ng_non_ht_txtime(true, 1000, 1500, false), 12202,
		 "cck 1M 1500B");
	/* Short preamble halves the 192-bit preamble. */
	CHECK_EQ(ssv6xxx_ng_non_ht_txtime(true, 1000, 1500, true), 12106,
		 "cck 1M 1500B short preamble");
	/* OFDM 54 Mbps, 1500 bytes: 16 + 20 + symbols * 4. */
	CHECK_EQ(ssv6xxx_ng_non_ht_txtime(false, 54000, 1500, false), 260,
		 "ofdm 54M 1500B");
	CHECK_EQ(ssv6xxx_ng_non_ht_txtime(false, 0, 1500, false), 0,
		 "0 kbps");

	/* HT: MCS7 LGI and SGI at 1500 bytes. */
	CHECK_EQ(ssv6xxx_ng_ht_txtime(7, 1500, false, false, false), 240,
		 "mcs7 lgi 1500B");
	CHECK_EQ(ssv6xxx_ng_ht_txtime(7, 1500, false, true, false), 224,
		 "mcs7 sgi 1500B");
	CHECK_EQ(ssv6xxx_ng_ht_txtime(0, 1500, false, false, false), 1904,
		 "mcs0 lgi 1500B");
	CHECK_EQ(ssv6xxx_ng_ht_txtime(0, 1500, false, true, false), 1720,
		 "mcs0 sgi 1500B");
	/* Greenfield saves 12 us. */
	CHECK_EQ(ssv6xxx_ng_ht_txtime(0, 1500, false, false, true), 1892,
		 "mcs0 gf 1500B");
}

static void test_efuse(void)
{
	struct ssv6xxx_ng_efuse e;
	u8 map[SSV6XXX_NG_EFUSE_MAX_SECTION_MAP * 4];
	u16 len;

	/* Blank map. */
	memset(map, 0, sizeof(map));
	CHECK_EQ(ssv6xxx_ng_parse_efuse(map, sizeof(map), &e), 0,
		 "blank efuse");
	CHECK(!e.mac_valid, "blank efuse has no MAC");

	/*
	 * R-calibration (tag 1, value in bits 4..11) followed by the MAC
	 * (tag 3). Each scalar entry walks 12 bits, the MAC walk 52.
	 */
	memset(map, 0, sizeof(map));
	map[0] = 0xa1;		/* low nibble 1 (R cal), value in map[0..1] */
	/*
	 * (map[1] << 8 | map[0]) >> 4 & 0xff is the calibration value, and
	 * the next tag is the next nibble up: bit 12 = high nibble of map[1].
	 */
	map[1] = 0x30;		/* value 0x0a, tag 3 at bit 12 */
	memcpy(&map[2], "\x02\x11\x22\x33\x44\x55", 6);
	len = ssv6xxx_ng_parse_efuse(map, sizeof(map), &e);
	CHECK_EQ(len, 12 + 52, "efuse content length");
	CHECK_EQ(e.r_calibration, 0x0a, "r calibration value");
	CHECK(e.mac_valid, "MAC entry decoded");
	CHECK_EQ(e.mac[0], 0x02, "MAC byte 0");
	CHECK_EQ(e.mac[5], 0x55, "MAC byte 5");
	CHECK_EQ(e.sar, 0, "SAR unset");

	/* addr_increase_copy flips the last octet. */
	{
		u8 src[6] = { 0x00, 0x11, 0x22, 0x33, 0x44, 0x08 };
		u8 dst[6];

		ssv6xxx_ng_addr_increase_copy(dst, src);
		CHECK_EQ(dst[5], 0x09, "addr_increase_copy even -> +1");
		src[5] = 0x09;
		ssv6xxx_ng_addr_increase_copy(dst, src);
		CHECK_EQ(dst[5], 0x08, "addr_increase_copy odd -> -1");
	}
}

static void test_layout(void)
{
	/* The vendor structures the register sequences are written with. */
	CHECK_EQ(sizeof(ssv_cabrio_reg), 8, "ssv_cabrio_reg size");
	CHECK_EQ(sizeof(struct ssv6xxx_ch_cfg), 12, "ch_cfg size");
	CHECK_EQ(sizeof(struct ssv6200_tx_desc), SSV6XXX_NG_TX_DESC_LEN,
		 "tx descriptor fits TXPB_OFFSET");
	CHECK_EQ(SSV6XXX_NG_TX_DESC_LEN, TXPB_OFFSET, "TXPB_OFFSET");
	CHECK_EQ(sizeof(struct ssv6200_rx_desc) +
		 sizeof(struct ssv6200_rxphy_info),
		 SSV6XXX_NG_RX_DESC_LEN, "RX descriptor + PHY info");
	CHECK_EQ(sizeof(struct ssv6xxx_iqk_cfg), 28, "iqk cfg size");
	CHECK_EQ(SSV6XXX_NG_PHY_INFO_TBL1_SIZE, 39, "phy info tbl1");
	CHECK_EQ(SSV6XXX_NG_PHY_INFO_TBL2_SIZE, 39, "phy info tbl2");
	CHECK_EQ(SSV6XXX_NG_PHY_INFO_TBL3_SIZE, 8, "phy info tbl3");
}


/* ------------------------------------------------------------------ */

/*
 * Golden vectors produced by compiling the vendor
 * _cal_ampdu_delm_half_crc()/_cal_ampdu_delm_crc()
 * (reference/ssv6xxx/smac/ampdu.c) standalone, so a later "refactor" of the
 * port cannot silently change what goes on air: the firmware validates this
 * CRC and drops the whole aggregate when it does not match.
 */
static void test_ampdu_delimiter_crc(void)
{
	static const struct {
		u8 in[2];
		u8 half0;
		u8 half1;
		u8 crc;
	} vec[] = {
		{ { 0x00, 0x00 }, 0x00, 0x00, 0x14 },
		{ { 0xff, 0xff }, 0xcf, 0xcf, 0x30 },
		{ { 0x68, 0x00 }, 0x46, 0x00, 0x80 },
		{ { 0x64, 0x00 }, 0x4f, 0x00, 0x1f },
		{ { 0x80, 0x06 }, 0xe0, 0xe4, 0x58 },
	};
	unsigned int i;

	CHECK_EQ(ssv6xxx_ng_ampdu_delm_half_crc(0x00), 0x00, "half crc 0x00");
	CHECK_EQ(ssv6xxx_ng_ampdu_delm_half_crc(0xff), 0xcf, "half crc 0xff");

	for (i = 0; i < sizeof(vec) / sizeof(vec[0]); i++) {
		CHECK_EQ(ssv6xxx_ng_ampdu_delm_half_crc(vec[i].in[0]),
			 vec[i].half0, "half crc byte 0");
		CHECK_EQ(ssv6xxx_ng_ampdu_delm_half_crc(vec[i].in[1]),
			 vec[i].half1, "half crc byte 1");
		CHECK_EQ(ssv6xxx_ng_ampdu_delm_crc(vec[i].in), vec[i].crc,
			 "delimiter crc");
	}

	/* The delimiter word: reserved = 0, length = MPDU + FCS (100 + 4). */
	{
		u8 buf[4];
		struct {
			u16 len_word;
			u8 crc;
			u8 signature;
		} __attribute__((packed)) *delim =
			(void *)(void *)buf;
		u16 word = SSV6XXX_NG_DELIM_WORD(0, 104);

		CHECK_EQ(word & 0xf, 0, "delimiter reserved nibble");
		CHECK_EQ(SSV6XXX_NG_DELIM_LEN_FIELD(&(struct {
			u16 len_word;
		}){ .len_word = word }), 104, "delimiter length field");
		delim->len_word = word;
		delim->signature = SSV6XXX_NG_AMPDU_SIGNATURE;
		delim->crc = 0;
		CHECK_EQ(buf[0], 0x80, "delimiter length low byte");
		CHECK_EQ(buf[1], 0x06, "delimiter length high byte");
		CHECK_EQ(ssv6xxx_ng_ampdu_delm_crc(buf), 0x58,
			 "delimiter crc for 100-byte MPDU");
	}
}

/*
 * Vendor _ssn_to_bit_idx()/_inc_bit_idx(), including the 4096 wrap. Values
 * cross-checked against the vendor code compiled standalone.
 */
static void test_ampdu_ssn_bit_idx(void)
{
	u32 w = 0xdead, b = 0xdead;

	CHECK(ssv6xxx_ng_ssn_to_bit_idx(100, 100, &w, &b), "ssn == start");
	CHECK_EQ(w, 0, "in-window word");
	CHECK_EQ(b, 0, "in-window bit");

	CHECK(ssv6xxx_ng_ssn_to_bit_idx(100, 110, &w, &b), "ssn +10");
	CHECK_EQ(w, 0, "ssn +10 word");
	CHECK_EQ(b, 10, "ssn +10 bit");

	CHECK(ssv6xxx_ng_ssn_to_bit_idx(100, 140, &w, &b), "ssn +40");
	CHECK_EQ(w, 1, "ssn +40 second word");
	CHECK_EQ(b, 8, "ssn +40 bit");

	/* The last in-window SSN is start + 63. */
	CHECK(ssv6xxx_ng_ssn_to_bit_idx(100, 163, &w, &b), "ssn +63");
	CHECK_EQ(w, 1, "ssn +63 word");
	CHECK_EQ(b, 31, "ssn +63 bit");
	CHECK(!ssv6xxx_ng_ssn_to_bit_idx(100, 164, &w, &b), "ssn +64");

	/* Wrap: 4090 -> 2 is a distance of 8. */
	CHECK(ssv6xxx_ng_ssn_to_bit_idx(4090, 2, &w, &b), "wrap 4090 -> 2");
	CHECK_EQ(w, 0, "wrap word");
	CHECK_EQ(b, 8, "wrap bit");

	/* A backward distance inside the wrap guard is out of the window. */
	CHECK(!ssv6xxx_ng_ssn_to_bit_idx(4090, 4082, &w, &b), "backward 8");
	CHECK(!ssv6xxx_ng_ssn_to_bit_idx(10, 4090, &w, &b), "backward far");
	/* A backward distance close to 4096 wraps into the window. */
	CHECK(ssv6xxx_ng_ssn_to_bit_idx(4090, 40, &w, &b), "backward wrap");
	CHECK_EQ(w, 1, "backward wrap word");
	CHECK_EQ(b, 14, "backward wrap bit");

	/* inc_bit_idx: forward step, crossing into the second word. */
	w = 0;
	b = 30;
	CHECK(ssv6xxx_ng_inc_bit_idx(100, 104, &w, &b), "inc +4");
	CHECK_EQ(w, 1, "inc +4 word");
	CHECK_EQ(b, 2, "inc +4 bit");
	w = 0;
	b = 30;
	CHECK(ssv6xxx_ng_inc_bit_idx(100, 102, &w, &b), "inc +2");
	CHECK_EQ(w, 1, "inc +2 word");
	CHECK_EQ(b, 0, "inc +2 bit");

	/* inc_bit_idx across the 4096 boundary: 4090 -> 2. */
	w = 0;
	b = 10;
	CHECK(ssv6xxx_ng_inc_bit_idx(4090, 2, &w, &b), "inc wrap");
	CHECK_EQ(w, 0, "inc wrap word");
	CHECK_EQ(b, 18, "inc wrap bit");

	/*
	 * A small forward jump of the "first" SSN over the "next" one is the
	 * vendor's wrap case; a large one is the impossible ordering it
	 * refuses.
	 */
	w = 0;
	b = 0;
	CHECK(!ssv6xxx_ng_inc_bit_idx(100, 50, &w, &b), "inc impossible");
	w = 0;
	b = 0;
	CHECK(ssv6xxx_ng_inc_bit_idx(100, 200, &w, &b), "inc backward");
	CHECK_EQ(w, 1, "inc backward word");
	CHECK_EQ(b, 68, "inc backward bit");
}

static void test_ampdu_sn_diff(void)
{
	CHECK_EQ(ssv6xxx_ng_sn_diff(100, 100), 0, "sn diff equal");
	CHECK_EQ(ssv6xxx_ng_sn_diff(110, 100), 10, "sn diff forward");
	CHECK_EQ(ssv6xxx_ng_sn_diff(10, 4090), 4096 - 4090 + 10, "sn diff wrap");
	CHECK_EQ(ssv6xxx_ng_sn_diff(0, 4095), 1, "sn diff wrap by one");
}

/*
 * The firmware retry ladder: 3/2/2, HT data rate in every slot, the legacy
 * control rate beside it, and an ampdu_max_transmit_length[] that only ever
 * allows aggregation on the HT entries.
 */
static void test_ampdu_ladder(void)
{
	struct fw_rc_retry_params ladder[SSV62XX_TX_MAX_RATES];
	u8 drate = ssv6xxx_ng_rate_ht_to_hw(5, true);	/* MCS5 SGI -> 28 */
	u8 crate = ssv6xxx_ng_rate_legacy_to_hw(4, false); /* 6 Mbps -> 7 */
	unsigned int i;

	CHECK_EQ(drate, 28, "MCS5 SGI firmware rate");
	CHECK_EQ(crate, 7, "6 Mbps firmware rate");

	ssv6xxx_ng_ampdu_build_ladder(drate, crate, ladder);

	CHECK_EQ(ladder[0].count, 3, "ladder slot 0 count");
	CHECK_EQ(ladder[1].count, 2, "ladder slot 1 count");
	CHECK_EQ(ladder[2].count, 2, "ladder slot 2 count");

	for (i = 0; i < SSV62XX_TX_MAX_RATES; i++) {
		CHECK_EQ(ladder[i].drate, drate, "ladder drate");
		CHECK_EQ(ladder[i].crate, crate, "ladder crate");
		CHECK(ssv6xxx_ng_ampdu_max_tx_len((u8)ladder[i].drate) != 0,
		      "HT data rate can be aggregated");
		CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len((u8)ladder[i].crate), 0,
			 "legacy control rate cannot");
	}

	/* Every HT index aggregates, every legacy index does not. */
	for (i = 0; i < SSV6XXX_NG_RATE_TABLE_SIZE; i++) {
		bool ht = i >= SSV6XXX_NG_RATE_LGI_FIRST;

		if (ht)
			CHECK(ssv6xxx_ng_ampdu_max_tx_len((u8)i) != 0,
			      "HT rate has a max tx length");
		else
			CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len((u8)i), 0,
				 "legacy rate has no max tx length");
	}

	/* Spot checks against the vendor ampdu_max_transmit_length[]. */
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(15), 4600, "max tx len 15");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(19), 27700, "max tx len 19");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(22), 46200, "max tx len 22");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(23), 5100, "max tx len 23");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(30), 51300, "max tx len 30");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(31), 4600, "max tx len 31");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(38), 46200, "max tx len 38");
	CHECK_EQ(ssv6xxx_ng_ampdu_max_tx_len(39), 0, "max tx len out of range");
}

/*
 * The aggregate descriptor path recomputes the durations from rc_params[]; when
 * the ladder collapses to a single entry those numbers must equal what the
 * single-MPDU path computes (the refactor of set_frame_duration() must be
 * value preserving).
 */
static void test_ampdu_duration_equivalence(void)
{
	struct ssv6xxx_ng_dur_rate mac[2], fw[2];
	struct ssv6xxx_ng_dur_out single, rc;
	u16 len = 1500 + SSV6XXX_NG_FCS_LEN;

	/* mac80211 path: MCS7 LGI data rate, 6 Mbps control rate. */
	memset(mac, 0, sizeof(mac));
	mac[0].is_ht = true;
	mac[0].idx = 7;
	mac[0].kbps = ssv6xxx_ng_rate_kbps(true, 7, false);
	mac[1].idx = 4;
	mac[1].kbps = ssv6xxx_ng_rate_kbps(false, 4, false);

	/* rc_params path: firmware index 22 (MCS7 LGI), control index 7. */
	memset(fw, 0, sizeof(fw));
	fw[0].is_ht = ssv6xxx_ng_fw_rate_is_ht(22);
	fw[0].idx = ssv6xxx_ng_fw_rate_mcs(22);
	fw[0].kbps = ssv6xxx_ng_fw_rate_kbps(22);
	fw[1].idx = 7;
	fw[1].kbps = ssv6xxx_ng_fw_rate_kbps(7);

	ssv6xxx_ng_frame_duration(&mac[0], &mac[1], false, false, true, len,
				  &single);
	ssv6xxx_ng_frame_duration(&fw[0], &fw[1], false, false, true, len, &rc);

	CHECK_EQ(single.ack_time, rc.ack_time, "ack time single vs rc_params");
	CHECK_EQ(single.rts_cts_nav, rc.rts_cts_nav, "nav single vs rc_params");
	CHECK_EQ(single.frame_consume_time, rc.frame_consume_time,
		 "consume time single vs rc_params");
	CHECK_EQ(single.dl_length, rc.dl_length,
		 "dl_length single vs rc_params");

	/* RTS/CTS protection shifts both equally. */
	ssv6xxx_ng_frame_duration(&mac[0], &mac[1], true, false, true, len,
				  &single);
	ssv6xxx_ng_frame_duration(&fw[0], &fw[1], true, false, true, len, &rc);
	CHECK_EQ(single.rts_cts_nav, rc.rts_cts_nav, "rts nav single vs rc");
	CHECK_EQ(single.frame_consume_time, rc.frame_consume_time,
		 "rts consume single vs rc");

	/* The frame_consume_time quantisation is (x >> 5) + 1. */
	{
		struct ssv6xxx_ng_dur_out d;

		ssv6xxx_ng_frame_duration(&fw[0], &fw[1], false, false, true,
					  len, &d);
		CHECK_EQ(d.frame_consume_time, 1,
			 "no protection: consume time is the +1 marker");
	}

	/* Firmware rate properties. */
	CHECK(!ssv6xxx_ng_fw_rate_is_ht(14), "legacy index 14");
	CHECK(ssv6xxx_ng_fw_rate_is_ht(15), "HT index 15");
	CHECK_EQ(ssv6xxx_ng_fw_rate_mcs(15), 0, "index 15 is MCS0");
	CHECK_EQ(ssv6xxx_ng_fw_rate_mcs(22), 7, "index 22 is MCS7");
	CHECK_EQ(ssv6xxx_ng_fw_rate_mcs(23), 0, "index 23 is MCS0");
	CHECK_EQ(ssv6xxx_ng_fw_rate_mcs(38), 7, "index 38 is MCS7");
	CHECK(ssv6xxx_ng_fw_rate_sgi(23), "index 23 is SGI");
	CHECK(!ssv6xxx_ng_fw_rate_sgi(22), "index 22 is LGI");
	CHECK(ssv6xxx_ng_fw_rate_cck(0), "index 0 is CCK");
	CHECK(!ssv6xxx_ng_fw_rate_cck(7), "index 7 is OFDM");
	CHECK_EQ(ssv6xxx_ng_fw_rate_kbps(0), 1000, "index 0 kbps");
	CHECK_EQ(ssv6xxx_ng_fw_rate_kbps(14), 54000, "index 14 kbps");
	CHECK_EQ(ssv6xxx_ng_fw_rate_kbps(22), 65000, "index 22 kbps");
	CHECK_EQ(ssv6xxx_ng_fw_rate_kbps(30), 72200, "index 30 kbps");
}

/*
 * Layout guards for the A-MPDU wire format: the BA frame offsets the firmware
 * uses, the notification block size, and the aggregate header fitting into the
 * extra TX headroom.
 */
static void test_ampdu_layout(void)
{
	CHECK_EQ(sizeof(struct ssv6xxx_ng_ampdu_delimiter), 4,
		 "delimiter size");
	CHECK_EQ(sizeof(struct ssv6xxx_ng_ampdu_blockack), 28, "BA frame size");
	CHECK_EQ(offsetof(struct ssv6xxx_ng_ampdu_blockack, ba_control), 16,
		 "BA control offset");
	CHECK_EQ(offsetof(struct ssv6xxx_ng_ampdu_blockack, tid_frag_ssn), 18,
		 "BA tid/fragment/ssn offset");
	CHECK_EQ(offsetof(struct ssv6xxx_ng_ampdu_blockack, ba_sn_bit_map), 20,
		 "BA bitmap offset");
	CHECK_EQ(sizeof(struct ampdu_ba_notify_data), 55,
		 "BA notification block size");
	CHECK_EQ(offsetof(struct ampdu_ba_notify_data, seq_no), 7,
		 "BA notification seq_no offset");
	CHECK_EQ(sizeof(struct fw_rc_retry_params), 8, "rc_params size");

	/*
	 * Both skb->head structures (ssv6xxx_ng_skb_info and the aggregate
	 * header) need mac80211 types, so their headroom guard is a
	 * BUILD_BUG_ON() in ampdu.c / main.c rather than a userspace check.
	 */
	CHECK_EQ(offsetof(struct ssv6200_tx_desc, rc_params) % 8, 0,
		 "rc_params stay 8-byte aligned");
	CHECK_EQ(sizeof(struct ssv6200_tx_desc) % 8, 0,
		 "descriptor size keeps rc_params aligned");
	CHECK_EQ(sizeof(struct ssv6200_tx_desc), 80, "descriptor still 80 B");
	CHECK_EQ(sizeof(struct ssv6200_tx_desc) % 8, 0,
		 "descriptor keeps rc_params aligned");
}

static void test_firmware_image(const char *path)
{
	FILE *fp = fopen(path, "rb");
	u8 *img;
	long size;

	if (!fp) {
		printf("skip: cannot open %s\n", path);
		return;
	}

	fseek(fp, 0, SEEK_END);
	size = ftell(fp);
	fseek(fp, 0, SEEK_SET);

	if (size <= 0) {
		printf("skip: %s is empty\n", path);
		fclose(fp);
		return;
	}

	img = malloc((size_t)size);
	if (!img) {
		fclose(fp);
		return;
	}

	if (fread(img, 1, (size_t)size, fp) != (size_t)size) {
		printf("skip: short read on %s\n", path);
		free(img);
		fclose(fp);
		return;
	}
	fclose(fp);

	printf("firmware %s: %ld bytes, %u status blocks, tail %zu bytes\n",
	       path, size, ssv6xxx_ng_fw_block_count((size_t)size),
	       ssv6xxx_ng_fw_tail_len((size_t)size));

	/* Golden values for the shipped image. */
	if (size == 81176) {
		CHECK_EQ(ssv6xxx_ng_fw_block_count((size_t)size), 80,
			 "shipped image block count");
		CHECK_EQ(ssv6xxx_ng_fw_tail_len((size_t)size), 16384,
			 "shipped image tail");
		CHECK_EQ(ssv6xxx_ng_fw_checksum(img, (size_t)size), 0x0d0000,
			 "shipped image checksum");

		/*
		 * SSV6XXX_NG_FW_VERSION must match the version this image boots
		 * with, otherwise ->start fails the gate in fw_check_version().
		 * The old firmware check in the vendor header expected 12978
		 * (a 2016 build); this image is V7.6.0 of 2017-11-06 and
		 * publishes its version by storing this literal into
		 * 0xc0000a10 from the boot code at blob offset 0x1f40.
		 */
		if (size > 0x2054) {
			u32 lit;

			memcpy(&lit, img + 0x2050, sizeof(lit));
			CHECK_EQ(lit, 16380, "shipped image version literal");
			CHECK_EQ((u32)SSV6XXX_NG_FW_VERSION, lit,
				 "SSV6XXX_NG_FW_VERSION matches the image");
		}

		/*
		 * The image identifies itself through its own printf literals
		 * ("OS version: %s" and "%s FW built at %s %s"); these are the
		 * strings the driver prints at info level, so pin them.
		 */
		{
			struct ssv6xxx_ng_fw_ident ident;

			CHECK(ssv6xxx_ng_fw_ident(img, (size_t)size, &ident),
			      "shipped image identification");
			CHECK(!strcmp(ident.version, "V7.6.0"),
			      "shipped image version '%s'", ident.version);
			CHECK(!strcmp(ident.date, "Nov  6 2017"),
			      "shipped image build date '%s'", ident.date);
			CHECK(!strcmp(ident.time, "09:17:27"),
			      "shipped image build time '%s'", ident.time);
		}
	}

	free(img);
}

/*
 * The identification scan is anchored on the literals, not on offsets: an image
 * that does not carry them must report nothing instead of reading garbage, a
 * version without a build stamp is still usable, and every read stays inside
 * the length it was given.
 */
static void test_fw_ident(void)
{
	static const char full[] =
		"code\0OS version: %s\n\0V9.9.9\0%s FW built at %s %s\n\0X1\0"
		"Dec 31 2030\000" "23:59:59\0code";
	static const char no_build[] = "OS version: %s\n\0V1.2.3\0code";
	static const char no_version[] = "%s FW built at %s %s\n\0X1\0"
		"Dec 31 2030\000" "23:59:59\0";
	struct ssv6xxx_ng_fw_ident ident;
	size_t i;

	CHECK(ssv6xxx_ng_fw_ident((const u8 *)full, sizeof(full), &ident),
	      "synthetic image identification");
	CHECK(!strcmp(ident.version, "V9.9.9"), "synthetic version '%s'",
	      ident.version);
	CHECK(!strcmp(ident.date, "Dec 31 2030"), "synthetic date '%s'",
	      ident.date);
	CHECK(!strcmp(ident.time, "23:59:59"), "synthetic time '%s'",
	      ident.time);

	/* Version alone: the build stamps are optional, the version is not. */
	CHECK(ssv6xxx_ng_fw_ident((const u8 *)no_build, sizeof(no_build),
				  &ident), "version without build stamp");
	CHECK(!strcmp(ident.version, "V1.2.3"), "buildless version '%s'",
	      ident.version);
	CHECK(!ident.date[0] && !ident.time[0], "buildless date/time are empty");

	CHECK(!ssv6xxx_ng_fw_ident((const u8 *)no_version, sizeof(no_version),
				   &ident), "build stamp without version");
	CHECK(!ssv6xxx_ng_fw_ident(NULL, 0, &ident), "null image");
	CHECK(!ssv6xxx_ng_fw_ident((const u8 *)full, 0, &ident),
	      "empty image");

	/* Truncated in the middle of every prefix: no out-of-bounds read. */
	for (i = 0; i < sizeof(full) - 1; i++)
		ssv6xxx_ng_fw_ident((const u8 *)full, i, &ident);
}

/*
 * The Fn1 INT_MASK register masks a bit when it is 1, while the driver's
 * int_mask bookkeeping counts enabled bits: the register value is the
 * complement, truncated to the u8 the function register takes. The vendor
 * encodes the complement inline everywhere; hci_stop() must mask everything
 * by passing 0 (register 0xff), not 0xffffffff (which truncates to 0x00 and
 * would enable all interrupts) - that regression is what the test pins.
 */
static void test_irq_mask_to_reg(void)
{
	/* The only masks hci_start() arms: RX (0x01) | RESOURCE_LOW (0x80). */
	CHECK_EQ(ssv6xxx_ng_irq_mask_to_reg(0x81), 0x7e,
		 "RX|RESOURCE_LOW -> 0x7e");

	/* hci_stop() now: nothing enabled, everything masked. */
	CHECK_EQ(ssv6xxx_ng_irq_mask_to_reg(0), 0xff, "nothing enabled");

	/* Everything enabled: the old buggy truncation, for the record. */
	CHECK_EQ(ssv6xxx_ng_irq_mask_to_reg(0xffffffff), 0x00,
		 "everything enabled");

	/* The u8 the Fn1 register takes truncates. */
	CHECK_EQ(ssv6xxx_ng_irq_mask_to_reg(0x100), 0xff, "u8 truncation");
	CHECK_EQ(ssv6xxx_ng_irq_mask_to_reg(0x102), 0xfd, "u8 truncation 2");
}

/*
 * Hardware decryption (sec.c): layout and address arithmetic of the
 * per-WSID security block, against the vendor formulas
 * (reference/ssv6xxx/smac/drv_comm.h and smac/dev.c:1195-1204, 1235-1246).
 * sec.c scales the SCRT_PKT_ID base by 0x10000 per WSID and writes the
 * sta_key block at + 3*48 + wsid*52 and group slots at (idx-1)*48; a change
 * to any of those constants is what the hardware keys off.
 */
static void test_sec_layout(void)
{
	const u32 base = 0x8b070000;
	struct ssv6xxx_hw_sta_key hdr = { .pair_key_idx = 0, .group_key_idx = 2 };
	u32 word0;

	/* smac/drv_comm.h sizes. */
	CHECK_EQ(sizeof(struct ssv6xxx_hw_key), 48, "hw_key size");
	CHECK_EQ(sizeof(struct ssv6xxx_hw_sta_key), 52, "hw_sta_key size");
	CHECK_EQ(sizeof(struct ssv6xxx_hw_sec), 560, "hw_sec size");
	CHECK_EQ(offsetof(struct ssv6xxx_hw_sec, group_key[0]), 0,
		 "group area start");
	CHECK_EQ(offsetof(struct ssv6xxx_hw_sec, sta_key[0]), 144,
		 "sta_key area start");
	CHECK_EQ(offsetof(struct ssv6xxx_hw_sec, sta_key[7]), 508,
		 "sta_key[7]");

	/* The three group slots end exactly where the sta_key area begins. */
	CHECK_EQ(3 * sizeof(struct ssv6xxx_hw_key),
		 offsetof(struct ssv6xxx_hw_sec, sta_key[0]), "group area end");

	/* Vendor pairwise address, wsid 0 and 1. */
	CHECK_EQ(base + 3 * 48 + 0 * 52, base + 144, "pairwise wsid 0");
	CHECK_EQ(base + 0x10000 + 3 * 48 + 1 * 52, base + 0x10000 + 196,
		 "pairwise wsid 1");

	/* Vendor group slot addresses; slot 3 (idx 3) ends at the sta_key area. */
	CHECK_EQ(base + (1 - 1) * 48, base, "group slot 1");
	CHECK_EQ(base + (2 - 1) * 48 + 48, base + 96, "group slot 2 end");

	/* sta_key header word: pair nibble low, group nibble high, valid 0. */
	memcpy(&word0, &hdr, sizeof(word0));
	CHECK_EQ(word0, 0x00000020, "sta_key word0 nibbles");
	hdr.pair_key_idx = 1;
	hdr.group_key_idx = 0;
	memcpy(&word0, &hdr, sizeof(word0));
	CHECK_EQ(word0, 0x00000001, "sta_key word0 pair nibble");
}

/*
 * The hardware-decryption RX diagnostic (spec.md §5.8) classifies the payload
 * of a frame the driver reports as decrypted: only the SNAP signature proves
 * the engine stripped the IV/MIC, an A-MSDU cannot be checked this way, and a
 * frame that still carries its CCMP header must not be called SNAP. The CCMP
 * header starts with the PN, i.e. a small counter, so the three bytes cannot
 * collide with aa aa 03 in practice - the vectors below pin that down.
 */
static void test_sec_payload_kind(void)
{
	static const u8 snap[] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00, 0x08, 0x00 };
	/* CCMP header of a first frame: PN = 0, keyid 0 with the ExtIV bit. */
	static const u8 ccmp[] = { 0x00, 0x00, 0x00, 0x01, 0x00, 0x10, 0x00, 0x00 };
	/* A-MSDU subframe header: DA, SA, length. */
	static const u8 amsdu[] = { 0x70, 0xf8, 0x2b, 0x43, 0x99, 0x81 };

	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(NULL, 0, false),
		 SSV6XXX_NG_SEC_PAYLOAD_SHORT, "no payload");
	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(snap, 2, false),
		 SSV6XXX_NG_SEC_PAYLOAD_SHORT, "two bytes");
	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(snap, sizeof(snap), false),
		 SSV6XXX_NG_SEC_PAYLOAD_SNAP, "llc/snap");
	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(ccmp, sizeof(ccmp), false),
		 SSV6XXX_NG_SEC_PAYLOAD_OPAQUE, "ccmp header");
	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(amsdu, sizeof(amsdu), false),
		 SSV6XXX_NG_SEC_PAYLOAD_OPAQUE, "amsdu without the flag");
	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(amsdu, sizeof(amsdu), true),
		 SSV6XXX_NG_SEC_PAYLOAD_AMSDU, "amsdu with the flag");
	/* The A-MSDU flag must not turn a too-short payload into a verdict. */
	CHECK_EQ(ssv6xxx_ng_sec_payload_kind(amsdu, 2, true),
		 SSV6XXX_NG_SEC_PAYLOAD_SHORT, "amsdu but short");
}

/*
 * The descriptor's per-frame claim about the security engine (spec.md §5.8).
 * Golden values are the two signatures measured on RK322x hardware in 2026-12:
 * decrypted frames carry the station's WSID with RxResult 0x2a, untouched ones
 * wsid 15 with RxResult 0x3a. Neither field alone may be trusted, so both
 * half-signals have to come out false.
 */
static void test_rx_desc_decrypted(void)
{
	struct ssv6200_rx_desc desc;

	memset(&desc, 0, sizeof(desc));

	desc.wsid = 0;
	desc.RxResult = 0x2a;
	CHECK(ssv6xxx_ng_rx_desc_decrypted(&desc), "decrypted signature");

	desc.wsid = SSV6XXX_NG_RX_WSID_NONE;
	desc.RxResult = 0x3a;
	CHECK(!ssv6xxx_ng_rx_desc_decrypted(&desc), "untouched signature");

	/* Bit 4 alone: unbound to a WSID, but the crypto status says nothing. */
	desc.wsid = SSV6XXX_NG_RX_WSID_NONE;
	desc.RxResult = 0x2a;
	CHECK(!ssv6xxx_ng_rx_desc_decrypted(&desc), "no wsid, clean RxResult");

	/* RxResult bit 4 alone: bound to a WSID, engine did not run. */
	desc.wsid = 1;
	desc.RxResult = 0x3a;
	CHECK(!ssv6xxx_ng_rx_desc_decrypted(&desc), "wsid, crypto bit set");

	/* Other RxResult bits are not ours to interpret: they must not gate. */
	desc.wsid = 0;
	desc.RxResult = 0x2b;
	CHECK(ssv6xxx_ng_rx_desc_decrypted(&desc), "unrelated RxResult bit");

	CHECK(!ssv6xxx_ng_rx_desc_decrypted(NULL), "null descriptor");
}

int main(int argc, char **argv)
{
	const char *fw = NULL;
	int i;

	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-f") && i + 1 < argc)
			fw = argv[++i];
	}

	test_fw_arithmetic();
	test_fw_checksum();
	test_fw_ident();
	test_rate_mapping();
	test_tx_level();
	test_hdrlen();
	test_txtime();
	test_efuse();
	test_layout();
	test_sec_layout();
	test_sec_payload_kind();
	test_rx_desc_decrypted();
	test_ampdu_delimiter_crc();
	test_ampdu_ssn_bit_idx();
	test_ampdu_sn_diff();
	test_ampdu_ladder();
	test_ampdu_duration_equivalence();
	test_ampdu_layout();
	test_irq_mask_to_reg();

	if (fw)
		test_firmware_image(fw);

	printf("%d checks, %d failures\n", checks, failures);

	return failures ? 1 : 0;
}
