/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - driver-local counterparts of the vendor's ssv_cfg.h / drv_comm.h
 *
 * The reference driver generates ssv_cfg.h and drv_comm.h from its .cfg files
 * and build flags. This driver has neither, so the small number of definitions
 * the hardware sequences depend on are spelled out here.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_LOCAL_DEFS_H_
#define _SSV6XXX_NG_LOCAL_DEFS_H_

/* reference include/ssv_cfg.h: hardware capability bits. */
#define SSV6200_HW_CAP_HT		0x00000001
#define SSV6200_HW_CAP_GF		0x00000002
#define SSV6200_HW_CAP_2GHZ		0x00000004
#define SSV6200_HW_CAP_5GHZ		0x00000008
#define SSV6200_HW_CAP_SECURITY		0x00000010
#define SSV6200_HT_CAP_SGI_20		0x00000020
#define SSV6200_HT_CAP_SGI_40		0x00000040
#define SSV6200_HW_CAP_AP		0x00000080
#define SSV6200_HW_CAP_P2P		0x00000100
#define SSV6200_HW_CAP_AMPDU_RX		0x00000200
#define SSV6200_HW_CAP_AMPDU_TX		0x00000400
#define SSV6200_HW_CAP_TDLS		0x00000800

/* reference smac/dev.h: op modes. */
#define SSV6200_OPMODE_STA		0
#define SSV6200_OPMODE_AP		1
#define SSV6200_OPMODE_IBSS		2
#define SSV6200_OPMODE_WDS		3

/*
 * reference smac/drv_comm.h: the hardware security block the firmware expects
 * at the head of every WSID packet buffer, and the WSID PHY info area.
 */
#define SECURITY_KEY_LEN		32

struct ssv6xxx_hw_key {
	u8 key[SECURITY_KEY_LEN];
	u32 tx_pn_l;
	u32 tx_pn_h;
	u32 rx_pn_l;
	u32 rx_pn_h;
} __packed;

struct ssv6xxx_hw_sta_key {
	u8 pair_key_idx : 4;
	u8 group_key_idx : 4;
	u8 valid;
	u8 reserve[2];
	struct ssv6xxx_hw_key pair;
} __packed;

struct ssv6xxx_hw_sec {
	struct ssv6xxx_hw_key group_key[3];
	struct ssv6xxx_hw_sta_key sta_key[8];
} __packed;

/*
 * reference smac/drv_comm.h: the cipher selectors programmed into
 * ADR_SCRT_SET (PAIR_SCRT_/GRP_SCRT_ fields) and the driver-side cipher ids
 * the set_key path maps mac80211 algorithms onto. Only the ciphers the
 * hardware decrypts in this driver are listed; WEP and SMS4 stay in
 * mac80211's software crypto (spec.md, hardware crypto).
 */
enum ssv6xxx_ng_cipher {
	SSV_CIPHER_NONE,
	SSV_CIPHER_WEP40,
	SSV_CIPHER_WEP104,
	SSV_CIPHER_TKIP,
	SSV_CIPHER_CCMP,
	SSV_CIPHER_SMS4,
	SSV_CIPHER_INVALID = (-1)
};

#define ME_NONE		0
#define ME_WEP40	1
#define ME_WEP104	2
#define ME_TKIP		3
#define ME_CCMP		4
#define ME_SMS4		5

#endif /* _SSV6XXX_NG_LOCAL_DEFS_H_ */
