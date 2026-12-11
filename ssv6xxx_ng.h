/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - SSV6051 SDIO WLAN driver, mac80211 soft-MAC, STA only
 *
 * Core device/hardware structures and driver-wide constants.
 *
 * The layout of the hardware-facing parts follows the vendor driver
 * (reference/ssv6xxx/smac/dev.h) deliberately: the firmware reacts to the
 * register sequences it documents, not to a nicer arrangement.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_H_
#define _SSV6XXX_NG_H_

#include <linux/types.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/mmc/sdio_func.h>
#include <linux/atomic.h>
#include <net/mac80211.h>

/* Pulls in the verbatim vendor register/bitfield/descriptor headers. */
#include "util.h"

/* Rate index spaces, rate mapping and frame timing arithmetic. */
#include "rate.h"

/*
 * The vendor's generated PHY/RF tables are static arrays inside that header
 * in the reference driver. Here phy_tables.c holds the single writable copy,
 * so only its prototypes (phy_tables.h) are needed by the rest of the driver.
 */
#include "local_defs.h"

/* ------------------------------------------------------------------------ */
/* Driver identity and SDIO binding                                         */
/* ------------------------------------------------------------------------ */

#define SSV6XXX_NG_DRV_NAME		"ssv6xxx-ng"
#define SSV6XXX_NG_SDIO_VENDOR_ID	0x3030
#define SSV6XXX_NG_SDIO_DEVICE_ID	0x3030
#define SSV6XXX_NG_SDIO_FUNC_NUM	1

/* Function registers (BASE_SDIO, reference hwif/sdio/sdio_def.h). */
#define SSV6XXX_NG_BASE_SDIO		0
#define SSV6XXX_NG_REG_DATA_IO_PORT_0	(SSV6XXX_NG_BASE_SDIO + 0x00)
#define SSV6XXX_NG_REG_DATA_IO_PORT_1	(SSV6XXX_NG_BASE_SDIO + 0x01)
#define SSV6XXX_NG_REG_DATA_IO_PORT_2	(SSV6XXX_NG_BASE_SDIO + 0x02)
#define SSV6XXX_NG_REG_INT_MASK		(SSV6XXX_NG_BASE_SDIO + 0x04)
#define SSV6XXX_NG_REG_INT_STATUS	(SSV6XXX_NG_BASE_SDIO + 0x08)
#define SSV6XXX_NG_REG_INT_TRIGGER	(SSV6XXX_NG_BASE_SDIO + 0x09)
#define SSV6XXX_NG_REG_FN1_STATUS	(SSV6XXX_NG_BASE_SDIO + 0x0c)
/*
 * The RX drain inputs: ADR_SYSTEM_INFORMATION_REG (SD_REG_BASE + 0x1c) carries
 * the staged length in bits 0-15 (GET_RX_PACKET_LENGTH2) and the RX gate in bit
 * 16 (RX_INT1), so one register access - an address write plus a data read, i.e.
 * 2 requests - gives both. The same values are also single bytes at Fn1
 * 0x10/0x11 (CARD_PKT_LEN), which is what the vendor reads, one CMD52 each; the
 * register route was compared against those bytes on every snapshot of a
 * measured session with no disagreement (spec.md 5.1).
 */
#define SSV6XXX_NG_SYSINFO_RX_LEN_MASK		0x0000ffffu
#define SSV6XXX_NG_SYSINFO_RX_INT		BIT(16)
#define SSV6XXX_NG_REG_OUTPUT_TIMING	(SSV6XXX_NG_BASE_SDIO + 0x55)
#define SSV6XXX_NG_REG_PMU_WAKEUP	(SSV6XXX_NG_BASE_SDIO + 0x67)
#define SSV6XXX_NG_REG_REG_IO_PORT_0	(SSV6XXX_NG_BASE_SDIO + 0x70)
#define SSV6XXX_NG_REG_REG_IO_PORT_1	(SSV6XXX_NG_BASE_SDIO + 0x71)
#define SSV6XXX_NG_REG_REG_IO_PORT_2	(SSV6XXX_NG_BASE_SDIO + 0x72)

#define SSV6XXX_NG_DEF_BLOCK_SIZE	0x80
#define SSV6XXX_NG_DEF_OUTPUT_TIMING	3
#define SSV6XXX_NG_SRAM_WRITE_ADDR	0xc0000860

/* ------------------------------------------------------------------------ */
/* Hardware limits (reference include/ssv6200.h)                            */
/* ------------------------------------------------------------------------ */

/*
 * Hardware limits (reference include/ssv6200.h). Thresholds follow the
 * non-SSV6200_ECO branch of that header (user decision): ID 63/63, page
 * 126/126, page trigger PAGE/2, ID trigger 2. That branch does not define
 * SSV6XXX_AMPDU_DIVIDER at all (a non-ECO vendor build would not compile
 * ssv6xxx_init_hw()); the value 2 is kept for the aggregate sizing, where it
 * is not verifiable against the vendor.
 */
#define SSV6XXX_NG_ID_TX_THRESHOLD	63
#define SSV6XXX_NG_ID_RX_THRESHOLD	63
#define SSV6XXX_NG_PAGE_TX_THRESHOLD	126
#define SSV6XXX_NG_PAGE_RX_THRESHOLD	126
#define SSV6XXX_NG_AMPDU_DIVIDER	2
/*
 * Floor for the page count an A-MPDU container is sized on. A container
 * smaller than this holds no useful MPDU (a 1500-byte frame takes ~6 pages
 * with ALLOC_RSVD), and the aggregation would start dropping frames through
 * its "does not fit an empty container" path whenever the firmware's pool is
 * momentarily empty. At the floor the aggregate is simply held back by
 * hci_xmit() until pages return, which is where the wait belongs.
 */
#define SSV6XXX_NG_AMPDU_MIN_PAGES	16
#define SSV6XXX_NG_TX_LOWTHRESHOLD_PAGE_TRIGGER \
	(SSV6XXX_NG_PAGE_TX_THRESHOLD / 2)
#define SSV6XXX_NG_TX_LOWTHRESHOLD_ID_TRIGGER	2

#define SSV6XXX_NG_ID_AC_RESERVED	1
#define SSV6XXX_NG_ID_AC_BK_OUT_QUEUE	8
#define SSV6XXX_NG_ID_AC_BE_OUT_QUEUE	15
#define SSV6XXX_NG_ID_AC_VI_OUT_QUEUE	16
#define SSV6XXX_NG_ID_AC_VO_OUT_QUEUE	16
#define SSV6XXX_NG_ID_MANAGER_QUEUE	8

#define SSV6XXX_NG_HW_MMU_PAGE_SHIFT	0x8
#define SSV6XXX_NG_HW_MMU_PAGE_MASK	0xff
#define SSV6XXX_NG_PACKET_ADDR_2_ID(addr) (((addr) >> 16) & 0x7f)

#define SSV6XXX_NG_ALLOC_RSVD \
	(TXPB_OFFSET + (SSV6200_TX_PKT_RSVD_SETTING * 16))

/* Driver-side station slots; the vendor's SSV_RC_MAX_STA. */
#define SSV_RC_MAX_STA			8
#define SSV_RC_MAX_HARDWARE_SUPPORT	2

#define SSV6200_MAX_HW_MAC_ADDR		2
#define SSV6200_ID_NUMBER		128

#define SSV6XXX_NG_MAX_FRAME_SIZE	8192
/*
 * Largest frame the firmware stages for the host: RX descriptor + PHY info +
 * the MPDU (the HT maximum A-MSDU is 7935 bytes; mac80211 advertises A-MSDU
 * reception and the peer picks the length) + the trailing PHY info padding.
 * The card keeps a staged frame queued until it has been read in full, so a
 * frame longer than the read capacity would wedge the RX path (CARD_PKT_LEN
 * never clears). The buffer covers the worst case and anything larger is
 * consumed into a scratch buffer and discarded (ssv6xxx_ng_bus_read_discard()).
 */
#define SSV6XXX_NG_MAX_TX_Q_LEN		64
#define SSV6XXX_NG_LOW_TX_Q_LEN		32
#define SSV6XXX_NG_RX_BATCH		32
/*
 * Upper bound on the frames read off the bus but not yet handed to mac80211:
 * the RX read stage (d->rx_wq) runs concurrently with the delivery
 * (rx_deliver_work on d->wq), so a delivery that cannot keep up (software
 * crypto under load) would otherwise grow the list without bound. When the
 * limit is hit the drain stops reading; the frames stay staged on the card
 * and the next ISR/poll kick re-enters the drain once delivery caught up.
 */
#define SSV6XXX_NG_RX_PENDING_MAX	(SSV6XXX_NG_RX_BATCH * 2)

#define SSV6XXX_NG_NUM_HW_STA		2
#define SSV6XXX_NG_MAX_BCAST_QUEUE_LEN	16

/* Rates per frame mac80211 may pick, matching hw->max_rates. */
#define SSV6XXX_NG_HW_MAX_RATE_TRIES	7

/* MAC decision tables (reference smac/dev_tbl.h). */
#define SSV6XXX_NG_MAC_DECITBL1_SIZE	16
#define SSV6XXX_NG_MAC_DECITBL2_SIZE	9

#define SSV6XXX_NG_ACTION_DO_NOTHING	0
#define SSV6XXX_NG_ACTION_UPDATE_NAV	1
#define SSV6XXX_NG_ACTION_RESET_NAV	2
#define SSV6XXX_NG_ACTION_SIGNAL_ACK	3
#define SSV6XXX_NG_FRAME_ACCEPT		0
#define SSV6XXX_NG_FRAME_DROP		1

#define SSV6XXX_NG_SET_DEC_TBL(_type, _mask, _action, _drop) \
	((u16)((_type) << 9 | (_mask) << 3 | (_action) << 1 | (_drop)))

/* ------------------------------------------------------------------------ */
/* HCI (reference hci/hctrl.h, hci/ssv_hci.h)                               */
/* ------------------------------------------------------------------------ */

#define SSV6XXX_NG_HW_TXQ_NUM		5
#define SSV6XXX_NG_HW_TXQ_MAX_SIZE	64
#define SSV6XXX_NG_HW_TXQ_RESUME_THRES \
	((SSV6XXX_NG_HW_TXQ_MAX_SIZE >> 2) * 3)

#define SSV6XXX_NG_HCI_FLAGS_ENQUEUE_HEAD 0x00000001
#define SSV6XXX_NG_HCI_FLAGS_NO_FLOWCTRL 0x00000002

#define SSV6XXX_NG_INT_RX		0x00000001
#define SSV6XXX_NG_INT_TX		0x00000002
#define SSV6XXX_NG_INT_SOC		0x00000004
#define SSV6XXX_NG_INT_LOW_EDCA_0	0x00000008
#define SSV6XXX_NG_INT_LOW_EDCA_1	0x00000010
#define SSV6XXX_NG_INT_LOW_EDCA_2	0x00000020
#define SSV6XXX_NG_INT_LOW_EDCA_3	0x00000040
#define SSV6XXX_NG_INT_RESOURCE_LOW	0x00000080

/* WMM access classes, indexed like mac80211's queue mapping. */
#define SSV6XXX_NG_WMM_AC_VO		0
#define SSV6XXX_NG_WMM_AC_VI		1
#define SSV6XXX_NG_WMM_AC_BE		2
#define SSV6XXX_NG_WMM_AC_BK		3
#define SSV6XXX_NG_WMM_NUM_AC		4
#define SSV6XXX_NG_WMM_TID_NUM		8

/* ------------------------------------------------------------------------ */
/* A-MPDU                                                                   */
/* ------------------------------------------------------------------------ */

/*
 * One BA block in hardware (vendor SSV6200_RX_BA_MAX_SESSIONS), one 64-slot
 * window per TID, the vendor's 800 ms BA-wait timeout and its 50 ms timer run
 * at half period here.
 */
#define SSV6XXX_NG_RX_BA_MAX_SESSIONS	1
#define SSV6XXX_NG_BA_WAIT_TIMEOUT_MS	800
#define SSV6XXX_NG_AMPDU_TIMER_PERIOD_MS 25
#define SSV6XXX_NG_RC_REPORT_INTERVAL_MS 40
/*
 * Only hardware WSIDs (0..1) can be reported by the firmware (vendor gate
 * `tx_desc->wsid < SSV_RC_MAX_HARDWARE_SUPPORT` in ssv6xxx_tx_rate_update()).
 */
#define SSV6XXX_NG_TX_REPORT_HW_WSID_MAX	SSV_RC_MAX_HARDWARE_SUPPORT
#define SSV6XXX_NG_AMPDU_FC_UPPER	64
#define SSV6XXX_NG_AMPDU_FC_LOWER	48

/* AMPDU_STATE_START/_OPERATION/_STOP of the vendor. */
#define SSV6XXX_NG_AMPDU_STATE_START		0x01
#define SSV6XXX_NG_AMPDU_STATE_OPERATION	0x02
#define SSV6XXX_NG_AMPDU_STATE_STOP		0x04

#define SSV6XXX_NG_AMPDU_STATE_MSK \
	(SSV6XXX_NG_AMPDU_STATE_START | SSV6XXX_NG_AMPDU_STATE_OPERATION | \
	 SSV6XXX_NG_AMPDU_STATE_STOP)

/* Vendor enum AMPDU_TX_STATUS_E. */
enum ssv6xxx_ng_ampdu_tx_status {
	SSV6XXX_NG_AMPDU_ST_NON_AMPDU,
	SSV6XXX_NG_AMPDU_ST_AGGREGATED,
	SSV6XXX_NG_AMPDU_ST_SENT,
	SSV6XXX_NG_AMPDU_ST_RETRY,
	SSV6XXX_NG_AMPDU_ST_DROPPED,
	SSV6XXX_NG_AMPDU_ST_DONE,
};

/*
 * No struct ieee80211_sta * is kept past the callback that handed it over:
 * mac80211 tears stations down (and RCU-frees them) while our workqueues may
 * still hold frames for them, so every consumer resolves the station through
 * the device-lifetime d->sta[] slot instead.
 */
#define SSV6XXX_NG_STA_IDX_NONE	0xff

/* TX bookkeeping parked in skb->head (counterpart of struct SKB_info_st). */
struct ssv6xxx_ng_skb_info {
	u8 sta_idx;		/* d->sta[] slot, SSV6XXX_NG_STA_IDX_NONE none */
	u16 mpdu_retry_counter;
	unsigned long aggr_timestamp;
	u16 ampdu_tx_status;
	u16 ampdu_tx_final_retry_count;
	u16 lowest_rate;
	/*
	 * The retry ladder the firmware says it actually tried (NO-BA event,
	 * one notify block per aggregate). Stashed per MPDU at the NO-BA and
	 * consumed by the release path to fill the tx status rate chain with
	 * the real attempt counts.
	 */
	bool tried_valid;
	struct ssv62xx_tx_rate tried[SSV62XX_TX_MAX_RATES];
	struct fw_rc_retry_params rates[SSV62XX_TX_MAX_RATES];
};

/*
 * Aggregate container, parked in skb->head (vendor struct ampdu_hdr_st).
 * Never on the same skb as ssv6xxx_ng_skb_info: a container is built by the
 * driver, an MPDU arrives from mac80211.
 */
struct ssv6xxx_ng_ampdu_hdr {
	u32 first_sn;
	struct sk_buff_head mpdu_q;
	u32 max_size;
	u32 size;
	struct ssv6xxx_ng_ampdu_tid *ampdu_tid;
	u16 ssn[SSV6XXX_NG_AGGR_NUM_MAX];
	u16 mpdu_num;
	struct fw_rc_retry_params rates[SSV62XX_TX_MAX_RATES];
	u8 sta_idx;		/* d->sta[] slot of the first MPDU's station */
};

/* Counterpart of the vendor AMPDU_TID_st, without debugfs/encryption members. */
struct ssv6xxx_ng_ampdu_tid {
	unsigned long timestamp;
	u32 tidno;
	u16 ac;
	u16 ssv_baw_size;
	u8 agg_num_max;
	u8 state;
	u32 last_seqno;
	struct sk_buff_head ampdu_skb_tx_queue;
	struct sk_buff_head retry_queue;
	struct sk_buff *aggr_pkts[SSV6XXX_NG_BA_WINDOW];
	u32 aggr_pkt_num;
	u16 ssv_baw_head;
	struct sk_buff *cur_ampdu_pkt;
	struct sk_buff_head early_aggr_ampdu_q;
	u32 early_aggr_skb_num;
	/* Vendor AMPDU_MIB_st, kept for the debug logs. */
	u32 mib_mpdu_counter;
	u32 mib_retry_counter;
	u32 mib_ampdu_counter;
	u32 mib_aggr_retry_counter;
	u32 mib_discard_counter;
	u32 mib_ba_counter;
	u32 mib_pass_counter;
};

/* ------------------------------------------------------------------------ */
/* Structures                                                               */
/* ------------------------------------------------------------------------ */

struct ssv6xxx_ng_dev;

/* Reduced struct ssv6xxx_cfg: every runtime knob is a module parameter. */
struct ssv6xxx_ng_cfg {
	u32 hw_caps;
	u32 def_chan;
	u32 crystal_type;
	u32 volt_regulator;
	/*
	 * Efuse calibration results, logged at info level by probe. Kept with
	 * the vendor's spelling (ssv_cfg.h:37-38) even though nothing programs
	 * them: they are the only way to tell a factory-calibrated part from a
	 * blank efuse without reading the map again.
	 */
	u32 r_calbration_result;
	u32 sar_result;
	u32 crystal_frequency_offset;
	u32 tx_power_index_1;
	u32 tx_power_index_2;
	u32 chip_identity;
	u32 wifi_tx_gain_level_gn;
	u32 wifi_tx_gain_level_b;
	u8 maddr[2][ETH_ALEN];
};

/* Per-station driver data (hw->sta_data_size). */
struct ssv6xxx_ng_sta {
	int idx;		/* driver station slot */
	int hw_wsid;		/* WSID programmed into the hardware, -1 none */
	u32 beacon_rssi;	/* 6-bit fixed point, smoothed beacons */
	bool valid;
	/*
	 * Station address by value, not a pointer into the mac80211 station:
	 * sta_remove() runs concurrently with the RX delivery and the pointer
	 * would be zeroed (or RCU-freed) under it.
	 */
	u8 addr[ETH_ALEN];
	/*
	 * The hardware security engine holds this station's pairwise key and
	 * decrypts its unicast frames (vendor sta_priv->has_hw_decrypt). Read
	 * by rx_deliver_work against this by-value slot state.
	 */
	bool has_hw_decrypt;

	/*
	 * A-MPDU TX state, one window per TID. All of it is initialised for
	 * *every* slot by
	 * ssv6xxx_ng_ampdu_init() before the slot can be published with
	 * ->valid: rx_work and the delayed work resolve these queues by slot
	 * index and by wsid, even when no station occupies the slot yet.
	 */
	struct ssv6xxx_ng_ampdu_tid ampdu_tid[SSV6XXX_NG_WMM_TID_NUM];

	/* Single-MPDU firmware report throttle (vendor RC_PID_REPORT_INTERVAL). */
	unsigned long last_report;
};

/* Per-vif driver data (hw->vif_data_size). */
struct ssv6xxx_ng_vif {
	int idx;
	bool assoc;
	/* Group traffic is hardware-decrypted with this cipher (ME_*). */
	u8 group_cipher;
	/* Group key slot last programmed into the hardware, 0 = none. */
	u8 group_key_idx;
	/*
	 * Group key material per slot (vendor vif_info->sramKey shadow), kept
	 * so sta_add() can re-propagate a group key to a WSID that appeared
	 * after the key was installed.
	 */
	u8 group_key[3][SECURITY_KEY_LEN];
	/* Broadcast/multicast frames are hardware-decrypted (vendor vif_priv). */
	bool has_hw_decrypt;
	bool is_security_valid;
};

struct ssv6xxx_ng_hw {
	struct ssv6xxx_ng_dev *dev;
	char chip_id[24];
	u64 chip_tag;
	/*
	 * TX gain actually programmed into ADR_TX_GAIN_FACTOR by init_hw(): the
	 * revision default (ops->def_tx_gain) with the tx_gain_gn/tx_gain_b
	 * table rows applied. Stored so probe can log it without scanning the
	 * patched PHY table again. apply_tx_power() keeps it current when the
	 * regulatory level changes at runtime.
	 */
	u32 tx_power_setting;
	/*
	 * ADR_TX_GAIN_FACTOR baseline: ops->def_tx_gain with the module
	 * parameters applied and no regulatory level. apply_tx_power() rebuilds
	 * the register value from this, so level 0 restores the chip's own
	 * value bit-exactly (Z's 0x60606060 and Q's asymmetric 2/5 halves are
	 * not expressible as one wifi_tx_gain[] row).
	 */
	u32 tx_gain_default;
	/*
	 * Regulatory level currently in effect (0 = none, the chip default is
	 * programmed). Logged by the ifup line; the parameter indices may make
	 * one half quieter than this.
	 */
	u32 tx_power_level;
	/*
	 * Last TX power target in dBm the driver worked from (INT_MIN = none
	 * configured yet, the radio runs on the chip default). Reported by
	 * get_txpower() and by the ifup line.
	 */
	int tx_power_dbm;
	u32 tx_desc_len;
	u32 rx_desc_len;
	u32 rx_pinfo_pad;
	u32 tx_page_available;
	/*
	 * Free TX pages the firmware last reported (ADR_TX_ID_ALL_INFO's
	 * tx_use_page complement), written by the drain each round and read by
	 * the aggregation when it sizes a container. Advisory and racy on
	 * purpose: the drain runs on d->tx_wq, the aggregation on the ordered
	 * workqueue, and a stale value only mis-sizes one aggregate. Both sides
	 * use READ_ONCE()/WRITE_ONCE().
	 *
	 * It exists because tx_page_available is static in this port (only the
	 * RX/security pbuf allocations touch it, there is no host-side TX pbuf
	 * pool): sizing containers on it alone produced 62-page aggregates -
	 * half the 126-page MMU - that then had to wait for a completion to
	 * free room, so the drain wrote one aggregate per round with an empty
	 * queue behind it (measured 2026-12: "q1 held back: 15680 bytes need
	 * 62 pages, have pages 47").
	 */
	u32 tx_page_free;
	u32 ampdu_divider;
	u8 page_count[SSV6200_ID_NUMBER];
	u32 hw_buf_ptr[SSV_RC_MAX_STA];
	u32 hw_sec_key[SSV_RC_MAX_STA];
	u32 hw_pinfo;
	struct ssv6xxx_ng_cfg cfg;
	u32 n_addresses;
	struct mac_address maddr[SSV6200_MAX_HW_MAC_ADDR];
	/* Z/P channel-dependent calibration rows, latched on start(). */
	u8 ipd_channel_touch;
	struct ssv6xxx_ch_cfg *p_ch_cfg;
	u32 ch_cfg_size;
	/*
	 * Per-device copies of the tables init_hw() patches: the RF patch, the
	 * crystal type, the TX gain setting and the regulator choice are all
	 * applied in place and the result is uploaded to the firmware, so two
	 * adapters of different revisions must not share one image. phy_tables.c
	 * keeps the pristine templates; tables_alloc() copies them here in probe,
	 * before init_hw() runs. generic_deci_tbl and wifi_tx_gain are read-only
	 * and stay shared.
	 */
	ssv_cabrio_reg *phy_setting;
	ssv_cabrio_reg *asic_rf_setting;
	u32 *phy_info_tbl;
	struct ssv6xxx_iqk_cfg *iqk_cfg;
};

struct ssv6xxx_ng_hw_txq {
	u32 txq_no;
	struct sk_buff_head qhead;
	int max_qsize;
	int resum_thres;
	u32 tx_pkt;
};

struct ssv6xxx_ng_tx {
	u16 seq_no;
	int hw_txqid[SSV6XXX_NG_WMM_NUM_AC];
	int ac_txqid[SSV6XXX_NG_WMM_NUM_AC];
	/*
	 * Flow control state. Spinlock-protected: the producers run on three
	 * different workqueues (tx_work on the ordered wq, the HCI drain on
	 * d->tx_wq, the A-MPDU flush on the ordered wq) and a lost update here
	 * would leave a mac80211 queue stopped with no one to wake it.
	 */
	spinlock_t fc_lock;
	u32 flow_ctrl_status;
	/*
	 * Queues stopped by the software watermark in ssv6xxx_ng_tx() (distinct
	 * from the hardware-side flow_ctrl_status): tx_wake_check() wakes only
	 * what this mask says is actually stopped instead of calling
	 * ieee80211_wake_queues() on every drain.
	 */
	u32 soft_stopped;
	ktime_t fc_since;		/* when flow_ctrl_status went non-zero */
	struct mutex queue_mutex;	/* hardware queue pause/resume */
	struct mutex drain_mutex;	/* one drainer at a time */
	/*
	 * TX stall state (written only under drain_mutex): when a queue stays
	 * non-empty and a drain round writes nothing, this is when the stall
	 * began, and whether the probe has already exhausted its samples for
	 * it. The signature is the firmware holding pages/IDs forever (the
	 * bidir wedge of 2025-11: ISR storm on latched RESOURCE_LOW, then the
	 * card stops answering entirely). The dump itself is emitted by the
	 * stall probe (d->stall_probe), not by the drain tail.
	 */
	unsigned long stall_since;
	bool stall_reported;
};

struct ssv6xxx_ng_hw_resource {
	u32 free_tx_page;
	u32 free_tx_id;
	int max_tx_frame[SSV6XXX_NG_HW_TXQ_NUM];
};

/* Hardware TXQ info words ADR_TX_ID_ALL_INFO / _INFO2. */
struct ssv6xxx_ng_hci_txq_info {
	u32 tx_use_page : 8;
	u32 tx_use_id : 6;
	u32 txq0_size : 4;
	u32 txq1_size : 4;
	u32 txq2_size : 5;
	u32 txq3_size : 5;
};

struct ssv6xxx_ng_hci_txq_info2 {
	u32 tx_use_page : 9;
	u32 tx_use_id : 8;
	u32 txq4_size : 4;
	u32 rsvd : 11;
};

/*
 * Data-path counters, exported through <wiphy debugfs>/stats.
 *
 * The five transfer counters (cmd52, cmd53_reg, cmd53_sram, cmd53_tx,
 * cmd53_rx) are per-request, not per-semantic-operation: one increment for
 * every CMD52/CMD53 the mmc core is asked to emit, retries included, which is
 * what /proc/interrupts counts and what the cost of a frame is made of. Their
 * sum is printed as sdio_req (debugfs.c). A register read is two of them (the
 * address write and the data read are two CMD53s), a frame is one, a drain
 * round's resource readout is four. Every transfer this driver issues fits in
 * one request: the largest is a 32 KiB firmware block, 256 blocks of the
 * 128-byte block size, under the 511-block cap of IO_RW_EXTENDED.
 */
struct ssv6xxx_ng_stats {
	atomic64_t cmd52;		/* Fn1/CCCR CMD52s */
	atomic64_t cmd53_reg;		/* register-window CMD53s */
	atomic64_t cmd53_sram;		/* SRAM payload CMD53s */
	atomic64_t cmd53_tx;		/* TX frame CMD53s */
	atomic64_t cmd53_rx;		/* RX frame CMD53s */
	atomic64_t bytes_tx;
	atomic64_t bytes_rx;
	atomic64_t tx_frames;		/* frames handed to SDIO */
	atomic64_t rx_frames;		/* frames read off the bus */
	/*
	 * Hardware decryption (sec.c, spec.md §5.8). A frame is reported as
	 * RX_FLAG_DECRYPTED only when the key bookkeeping *and* the RX
	 * descriptor say the security engine ran
	 * (ssv6xxx_ng_rx_desc_decrypted()); everything else keeps its
	 * protected bit and goes to mac80211's software crypto, exactly as
	 * with hw_decrypt=0. The payload classification counts the marked
	 * frames and is the gate's canary: rx_hw_dec_opaque > 0 means a frame
	 * was reported decrypted while still carrying its IV/MIC.
	 */
	atomic64_t rx_hw_dec;		/* protected data frames marked decrypted */
	atomic64_t rx_hw_dec_snap;	/* ... payload starts with LLC/SNAP */
	atomic64_t rx_hw_dec_amsdu;	/* ... A-MSDU: not checkable */
	atomic64_t rx_hw_dec_opaque;	/* ... no SNAP: still looks encrypted */
	atomic64_t rx_hw_dec_short;	/* ... too short to classify */
	atomic64_t rx_hw_dec_group;	/* ... of which group-addressed */
	atomic64_t rx_hw_dec_group_snap;/* ... group-addressed and LLC/SNAP */
	atomic64_t rx_hw_dec_gated;	/* ... descriptor: engine did not run */
	atomic64_t rx_hw_dec_gated_sta;	/* ... with addr2 == the station (a bug) */
	atomic64_t rx_hw_dec_gated_other;/* ... with a foreign addr2 (inherent) */
	atomic64_t rx_prot_sw;		/* protected frames left to mac80211 */
	atomic64_t rx_no_sta;		/* ... of which addr2 matched no station */
	atomic64_t ba_mpdus;		/* MPDUs covered by a BA walk */
	atomic64_t ba_acked;
	atomic64_t ba_retry;		/* MPDUs marked RETRY by a BA walk */
	atomic64_t ba_beyond;		/* ... of which past the BA bitmap horizon */
	atomic64_t rx_wq_lat_n;		/* rx_work runs */
	atomic64_t rx_wq_lat_ns;	/* summed queue->start latency of rx_work */
	atomic64_t rx_wq_lat_gt5ms;	/* ... runs that waited more than 5 ms */
	atomic64_t rx_wq_lat_max_ns;
	atomic64_t ba_win_full;		/* parked aggregate did not fit the BA window */
	atomic64_t ba_win_blocked;	/* sync_window() refused a parked aggregate */
	atomic64_t fc_stops;		/* an AC queue went stopped (flow control) */
	atomic64_t fc_stopped_ns;	/* time with at least one AC stopped */
	atomic64_t txq_full_stops;	/* tx_pending hit MAX_TX_Q_LEN */
	atomic64_t tx_stalls;		/* TX stall reports (queue busy, 0 sent) */
	atomic64_t rx_work_ns;		/* busy time per work item */
	atomic64_t rx_deliver_ns;
	atomic64_t tx_work_ns;
	/*
	 * Interrupt and drain-round instrumentation. hci_rounds counts the
	 * rounds of hci_do_tx(), timed from entry to the mask decision: the
	 * cost of a round is what a TX kick pays before the bus is free again,
	 * and the two resource registers read at its head are four of the
	 * requests counted above - the ratio hci_rounds / tx_frames says how
	 * much of the TX path is the resource readout. The isr_* counters say
	 * how often the SDIO IRQ handler runs per frame (isr_calls /
	 * rx_frames): the handler does not mask its sources, so a source left
	 * asserted until the work item drains it re-enters here, and each
	 * re-entry is one CMD52 plus a queue_work().
	 */
	atomic64_t hci_rounds;
	atomic64_t hci_round_ns;
	atomic64_t isr_calls;
	atomic64_t isr_rx;		/* ... with INT_RX asserted */
	atomic64_t isr_resource_low;	/* ... with RESOURCE_LOW asserted */
	/* RX scatter: removed - see the verdict comment in rx.c / todo.md. */

	/*
	 * Bus error accounting, one counter per transfer class, incremented
	 * only on the failure branches (spec.md, SDIO error policy). The
	 * volume counters above cannot answer "how often does the bus fail",
	 * which is the question a -EILSEQ in dmesg raises: a handful of
	 * isolated errors is a marginal clock, a stream of them is a dead
	 * link, and without the count the two look the same.
	 */
	atomic64_t reg_err;		/* register-window CMD53s failed */
	atomic64_t byte_err;		/* Fn1/CCCR CMD52s failed */
	atomic64_t sram_err;		/* SRAM payload writes failed */
	atomic64_t frame_err_tx;	/* TX frame CMD53s failed */
	atomic64_t frame_err_rx;	/* RX frame CMD53s failed */
};

struct ssv6xxx_ng_dev {
	struct ieee80211_hw *hw;
	struct device *dev;
	struct sdio_func *func;

	unsigned int data_io_port;
	unsigned int reg_io_port;
	bool irq_claimed;


	struct ssv6xxx_ng_hw sh;
	struct ssv6xxx_ng_tx tx;

	/* mac80211 bookkeeping. */
	struct ieee80211_supported_band sband;
	struct ieee80211_channel *channels;
	struct ieee80211_rate *bitrates;
	struct ieee80211_channel *cur_channel;
	int hw_chan;

	/* Station slots (vendor ssv_sta_info[], SSV_RC_MAX_STA of them). */
	struct ssv6xxx_ng_sta sta[SSV_RC_MAX_STA];
	struct ieee80211_vif *vif;
	u8 bssid[ETH_ALEN];
	u8 mac[ETH_ALEN];
	u16 aid;
	bool assoc;
	bool use_short_preamble;

	/* TX path. */
	struct sk_buff_head tx_pending;
	struct work_struct tx_work;

	/*
	 * TX completion deferred off the ordered workqueue: ampdu_action() and
	 * the ->stop teardown run in mac80211's context, and mac80211 forbids
	 * concurrent delivery, so they park the frames here and the work item
	 * completes them in the one delivery context. tx_status_done() parks
	 * the single MPDUs of an HCI drain the same way (the drain also runs
	 * from the RX read stage on d->rx_wq, which may not deliver).
	 */
	struct sk_buff_head tx_done;
	/* Prepared singles: status filled by the producer, delivered as-is. */
	struct sk_buff_head tx_status;
	struct work_struct tx_done_work;

	/*
	 * Three workqueues. d->wq is ordered: every mac80211 delivery runs here,
	 * one item at a time (RX delivery, TX status, the ampdu timer), which
	 * is what mac80211 requires. d->rx_wq and d->tx_wq carry only SDIO-side
	 * work (RX read stage and HCI TX drain respectively, max_active = 1);
	 * both run concurrently with d->wq and with each other - the SDIO I/O of
	 * one direction must not wait behind a mac80211 delivery or behind the
	 * other direction's bus transfers. The delivery ordering mac80211 needs
	 * stays on d->wq; the cross-stage serialisation (drain_mutex, rx_mutex,
	 * ampdu_mutex, hci_mutex) is explicit.
	 */
	struct workqueue_struct *wq;
	struct workqueue_struct *rx_wq;
	struct workqueue_struct *tx_wq;

	struct ssv6xxx_ng_stats stats;

	/*
	 * Consecutive bus errors, cleared by the next successful transfer of
	 * any class. The cumulative counters above give a rate, not a streak:
	 * escalation off a wedged link needs "N in a row", which a counter
	 * that never resets cannot express. Atomic because the RX stage (d->rx_wq),
	 * the TX drain (d->tx_wq) and the SDIO IRQ thread all reach the
	 * transfer helpers; a lost increment there only delays escalation.
	 */
	atomic_t bus_err_streak;

	/* HCI. */
	struct mutex hci_mutex;
	spinlock_t int_lock;
	u32 int_mask;
	/* Last value written to SSV6XXX_NG_REG_INT_MASK, to skip idempotent
	 * CMD52 writes (hci_work() flips RESOURCE_LOW once per TX kick). */
	u8 int_mask_written;
	bool int_mask_written_valid;
	struct ssv6xxx_ng_hw_txq hw_txq[SSV6XXX_NG_HW_TXQ_NUM];
	bool hci_start;
	/* TX drain kicked by the ISR on a RESOURCE_LOW assert (the vendor
	 * drains inline in the ISR thread, ssv6xxx_hci_isr -> _do_tx). */
	struct work_struct hci_kick_work;
	/*
	 * TX stall probe: a delayed work armed by the drain tail when a round
	 * leaves frames queued and writes nothing. The 2025-11 bidir wedge had
	 * exactly that state - 18 MPDUs queued, no frame reaching SDIO - and
	 * produced no dump at all, because the report lived in the drain tail
	 * and a dead firmware kicks no further round for it to report from.
	 * This one re-arms itself, so it keeps sampling a silent card, and it
	 * stops as soon as the queues move or after SSV6XXX_NG_STALL_PROBES
	 * samples (bounded: a wedge that lasts minutes must not fill dmesg).
	 */
	struct delayed_work stall_probe;
	/* Samples emitted for the current stall; drain_mutex-serialised. */
	u32 stall_probes;

	/* RX path: stage 1 on d->rx_wq, stage 2 on the ordered d->wq. */
	/*
	 * When rx_work was last queued. atomic64: the writer runs in the SDIO
	 * IRQ thread, the reader in rx_work on another CPU - a plain ktime_t
	 * would tear on 32-bit ARM and corrupt the latency measurement.
	 */
	atomic64_t rx_queued_ns;
	struct work_struct rx_work;		/* stage 1: SDIO read into rx_pending */
	struct work_struct rx_deliver_work;	/* stage 2: parse + mac80211 */
	struct sk_buff_head rx_pending;
	struct mutex rx_mutex;
	u8 *rx_buf;

	/* A-MPDU: aggregation state, BA session, firmware reports. */
	struct delayed_work ampdu_work;
	struct mutex ampdu_mutex;
	u8 rx_ba_tid;
	u8 rx_ba_ra[ETH_ALEN];
	u16 rx_ba_ssn;
	struct ieee80211_sta *rx_ba_sta;
	int rx_ba_sessions;
	bool ampdu_started;	/* ampdu_work is armed */

	/* SDIO buffers: physically contiguous, never vmalloc. */
	u8 *fw_buf;
	/*
	 * Register-window payloads live here, not on the stack: sdio_memcpy_*io()
	 * hands the buffer to the DMA (sg_set_buf() -> virt_to_page()), which a
	 * vmalloc'd kernel stack under CONFIG_VMAP_STACK is not valid for. The
	 * sdio host claim serialises access, so one buffer serves every caller.
	 */
	u8 io_buf[8];
	/* PS command of interface_reset(): same reason. */
	struct cfg_host_cmd reset_cmd;

	bool started;
	bool registered;		/* ieee80211_register_hw() succeeded */
	/*
	 * set_channel() runs for every probe of a software scan: a power change
	 * that arrives meanwhile is left to the tuning that closes the scan
	 * instead of poking the radio between two channels.
	 */
	bool scanning;
#ifdef CONFIG_PM
	/*
	 * Whether the SDIO host kept the card powered across the last system
	 * suspend, i.e. whether MMC_PM_KEEP_POWER was advertised and accepted
	 * (sdio.c, ssv6xxx_ng_sdio_suspend()). When it was not, the chip was
	 * reset and the ->start() that follows the resume rebuilds everything,
	 * because the firmware it was running is gone.
	 */
	bool pm_keep_power;
#endif
#ifdef CONFIG_DEBUG_FS
	/*
	 * The stats file, removed explicitly in mac80211_unregister() before
	 * ieee80211_unregister_hw(): the wiphy's debugfs tree is torn down there,
	 * but our file keeps its ->private pointing at this device, so it must be
	 * gone before the private data can be freed.
	 */
	struct dentry *stats_dentry;
#endif
	/*
	 * Version the firmware published in ADR_TX_SEG, i.e. what actually
	 * booted, kept for the info-level ->start summary. fw_check_version()
	 * fails ->start on a mismatch, so a live interface means this is
	 * SSV6XXX_NG_FW_VERSION.
	 */
	u32 fw_version;

	/* Saved 11b CCA registers for the scan window. */
	u32 scan_cca;
	u32 scan_cca1;

	struct mutex mem_mutex;
	struct mutex lock;

	const struct ssv6xxx_ng_ops *ops;
};

/* ------------------------------------------------------------------------ */
/* Per-revision data (ops.h)                                                */
/* ------------------------------------------------------------------------ */

struct ssv6xxx_ng_ops {
	const char *name;
	const ssv_cabrio_reg *rf_patch;
	unsigned int rf_patch_len;
	const u32 *phy_info;
	unsigned int phy_info_len;
	struct ssv6xxx_ch_cfg *ch_cfg;
	unsigned int ch_cfg_size;
	u32 def_tx_gain;
	u32 chip_identity;
};

/* ------------------------------------------------------------------------ */
/* Function prototypes                                                      */
/* ------------------------------------------------------------------------ */

/* sdio.c */
int ssv6xxx_ng_read_reg(struct ssv6xxx_ng_dev *d, u32 addr, u32 *val);
int ssv6xxx_ng_write_reg(struct ssv6xxx_ng_dev *d, u32 addr, u32 val);
int ssv6xxx_ng_write_zero_block(struct ssv6xxx_ng_dev *d, u32 addr, u32 size);
int ssv6xxx_ng_reg_set_bits(struct ssv6xxx_ng_dev *d, u32 addr, u32 set,
			    u32 clr);
int ssv6xxx_ng_write_sram(struct ssv6xxx_ng_dev *d, u32 addr, const u8 *data,
			  u32 size);
int ssv6xxx_ng_bus_write(struct ssv6xxx_ng_dev *d, const void *buf, size_t len);
int ssv6xxx_ng_bus_write_skb(struct ssv6xxx_ng_dev *d, struct sk_buff *skb);
int ssv6xxx_ng_bus_read_frame(struct ssv6xxx_ng_dev *d, void *buf,
			      unsigned int readsize);
/*
 * One snapshot of the RX drain inputs: INT_STATUS (0x08) and CARD_PKT_LEN
 * (0x10/0x11), three CMD52s. Measured: no CMD53 form works on those registers
 * (-110 in every shape, a single byte included), so three requests is this
 * chip's floor - see the comment in sdio.c and spec.md §5.1.
 */
int ssv6xxx_ng_rx_peek_status(struct ssv6xxx_ng_dev *d, u8 *status, u16 *len);
int ssv6xxx_ng_bus_read_discard(struct ssv6xxx_ng_dev *d, unsigned int readsize);
int ssv6xxx_ng_irq_setmask_nolock(struct ssv6xxx_ng_dev *d, u8 mask);
int ssv6xxx_ng_irq_trigger(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_irq_getstatus(struct ssv6xxx_ng_dev *d, u8 *status);
int ssv6xxx_ng_irq_claim(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_irq_release(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_interface_reset(struct ssv6xxx_ng_dev *d);
/* Bus clock the SDIO stack runs the card at (read-only, for the log). */
u32 ssv6xxx_ng_bus_clock(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_sdio_register(void);
void ssv6xxx_ng_sdio_unregister(void);

/* efuse.c */
int ssv6xxx_ng_efuse_select_mac(struct ssv6xxx_ng_dev *d);

/* firmware.c */
int ssv6xxx_ng_fw_download(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_fw_check_version(struct ssv6xxx_ng_dev *d);

/* init.c */
int ssv6xxx_ng_init_hw(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_tables_alloc(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_tables_free(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_init_mac(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_do_iq_calib(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_set_channel(struct ssv6xxx_ng_dev *d, int ch);
/*
 * Program the TX gain level for hw->conf.power_level. Callers hold d->lock.
 * Returns 0 or a bus error; a failed INIT_CALI re-send is only warned about.
 */
int ssv6xxx_ng_apply_tx_power(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_rf_enable(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_rf_disable(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_update_decision_table(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_rc_update_basic_rate(struct ssv6xxx_ng_dev *d, u32 basic_rates);
u32 ssv6xxx_ng_pbuf_alloc(struct ssv6xxx_ng_dev *d, u32 size, int type);
bool ssv6xxx_ng_pbuf_free(struct ssv6xxx_ng_dev *d, u32 pbuf_addr);
void ssv6xxx_ng_deinit_mac(struct ssv6xxx_ng_dev *d);

/* hci.c */
int ssv6xxx_ng_hci_start(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_hci_stop(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_hci_enqueue(struct ssv6xxx_ng_dev *d, struct sk_buff *skb,
			   int txqid, u32 flags);
void ssv6xxx_ng_hci_txq_flush(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_hci_send_cmd(struct ssv6xxx_ng_dev *d, struct sk_buff *skb);
void ssv6xxx_ng_hci_work(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_hci_alloc(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_hci_free(struct ssv6xxx_ng_dev *d);

/* tx.c */
void ssv6xxx_ng_tx(struct ieee80211_hw *hw, struct ieee80211_tx_control *ctrl,
		   struct sk_buff *skb);
void ssv6xxx_ng_tx_work(struct work_struct *work);
void ssv6xxx_ng_tx_done_work(struct work_struct *work);
void ssv6xxx_ng_tx_complete_defer(struct ssv6xxx_ng_dev *d,
				  struct sk_buff_head *list);
void ssv6xxx_ng_tx_status_done(struct ssv6xxx_ng_dev *d,
			       struct sk_buff_head *list);
void ssv6xxx_ng_tx_flow_control(struct ssv6xxx_ng_dev *d, int hw_txqid,
				bool fc_en);
void ssv6xxx_ng_tx_flush(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_tx_alloc(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_tx_free(struct ssv6xxx_ng_dev *d);
u32 ssv6xxx_ng_tx_update_desc(struct ssv6xxx_ng_dev *d, struct sk_buff *skb);
u32 ssv6xxx_ng_tx_update_desc_ampdu(struct ssv6xxx_ng_dev *d,
				    struct sk_buff *skb);
u8 ssv6xxx_ng_tx_control_rate_hw(struct ieee80211_tx_info *info);
void ssv6xxx_ng_tx_desc_set_ampdu_rates(struct sk_buff *skb,
					struct ssv6200_tx_desc *tx_desc);
bool ssv6xxx_ng_tx_report_wanted(struct ssv6xxx_ng_dev *d, u8 sta_idx,
				 __le16 fc);

/* rx.c */
void ssv6xxx_ng_rx_work(struct work_struct *work);
void ssv6xxx_ng_rx_deliver_work(struct work_struct *work);
int ssv6xxx_ng_rx_alloc(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_rx_free(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_rx_event(struct ssv6xxx_ng_dev *d, struct sk_buff *skb);
struct ssv6xxx_ng_sta *ssv6xxx_ng_find_sta(struct ssv6xxx_ng_dev *d,
					   const u8 *addr);

/* ampdu.c */
int ssv6xxx_ng_ampdu_init(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_ampdu_deinit(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_ampdu_params *params);
int ssv6xxx_ng_ampdu_tx_handler(struct ssv6xxx_ng_dev *d,
				struct sk_buff *skb);
void ssv6xxx_ng_ampdu_sent(struct ssv6xxx_ng_dev *d, struct sk_buff *ampdu);
u32 ssv6xxx_ng_ampdu_flush(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_ampdu_check_timeout(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_ampdu_ba_handler(struct ssv6xxx_ng_dev *d,
				 struct sk_buff *skb);
void ssv6xxx_ng_ampdu_no_ba_handler(struct ssv6xxx_ng_dev *d,
				    struct sk_buff *skb);
void ssv6xxx_ng_ampdu_bar_handler(struct ssv6xxx_ng_dev *d,
				  struct sk_buff *skb);
void ssv6xxx_ng_rc_mpdu_report(struct ssv6xxx_ng_dev *d,
			       struct sk_buff *skb);
int ssv6xxx_ng_ampdu_hw_init(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_ampdu_work(struct work_struct *work);
void ssv6xxx_ng_ampdu_sta_init(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_sta *priv);
void ssv6xxx_ng_ampdu_sta_fini(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_sta *priv);
void ssv6xxx_ng_ampdu_release_priv(struct ssv6xxx_ng_dev *d,
				   struct ssv6xxx_ng_sta *priv);
void ssv6xxx_ng_ampdu_rx_ba_ctrl(struct ssv6xxx_ng_dev *d, bool on);
void ssv6xxx_ng_ampdu_arm(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_ampdu_disarm(struct ssv6xxx_ng_dev *d);

/* main.c */
extern const struct ieee80211_ops ssv6xxx_ng_ops_template;
void ssv6xxx_ng_config_init(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_mac80211_alloc(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_mac80211_unregister(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_mac80211_free(struct ssv6xxx_ng_dev *d);

extern struct ssv6xxx_ng_ops ssv6xxx_ng_ops_q_p1;
extern struct ssv6xxx_ng_ops ssv6xxx_ng_ops_q_p2;
extern struct ssv6xxx_ng_ops ssv6xxx_ng_ops_z;
extern struct ssv6xxx_ng_ops ssv6xxx_ng_ops_p;
extern struct ssv6xxx_ng_ops ssv6xxx_ng_ops_q;

const char *ssv6xxx_ng_firmware_name(void);
const u8 *ssv6xxx_ng_param_mac(void);
unsigned int ssv6xxx_ng_crystal_type(void);
unsigned int ssv6xxx_ng_tx_id_threshold(void);
unsigned int ssv6xxx_ng_max_aggr_num(void);
unsigned int ssv6xxx_ng_tx_burst_pages(void);
bool ssv6xxx_ng_regs_trace(void);
void ssv6xxx_ng_rx_queue(struct ssv6xxx_ng_dev *d);
unsigned int ssv6xxx_ng_volt_regulator(void);
unsigned int ssv6xxx_ng_def_chan(unsigned int def);
unsigned int ssv6xxx_ng_tx_gain_gn(void);
unsigned int ssv6xxx_ng_tx_gain_b(void);
unsigned int ssv6xxx_ng_tx_max_eirp_dbm(void);

/* Descriptor helpers. */
static inline struct ssv6200_tx_desc *
ssv6xxx_ng_tx_desc(struct sk_buff *skb)
{
	return (struct ssv6200_tx_desc *)skb->data;
}

static inline struct ssv6200_rx_desc *
ssv6xxx_ng_rx_desc(struct sk_buff *skb)
{
	return (struct ssv6200_rx_desc *)skb->data;
}

static inline struct ssv6xxx_ng_skb_info *
ssv6xxx_ng_skb_info(struct sk_buff *skb)
{
	return (struct ssv6xxx_ng_skb_info *)skb->head;
}

static inline struct ssv6xxx_ng_ampdu_hdr *
ssv6xxx_ng_ampdu_hdr(struct sk_buff *skb)
{
	return (struct ssv6xxx_ng_ampdu_hdr *)skb->head;
}

/*
 * The aggregate's MPDU header: every MPDU carries its 4-byte delimiter, so
 * the 802.11 header starts after it (vendor ampdu_skb_hdr()).
 */
static inline struct ieee80211_hdr *
ssv6xxx_ng_ampdu_mpdu_hdr(struct sk_buff *skb)
{
	return (struct ieee80211_hdr *)(skb->data + SSV6XXX_NG_AMPDU_DELIM_LEN);
}

static inline u16 ssv6xxx_ng_ampdu_mpdu_ssn(struct sk_buff *skb)
{
	return (u16)(le16_to_cpu(ssv6xxx_ng_ampdu_mpdu_hdr(skb)->seq_ctrl) >> 4);
}

/* Size of the largest structure that lives at skb->head on a TX skb. */
#define SSV6XXX_NG_TX_HEAD_MIN(_a, _b) ((_a) > (_b) ? (_a) : (_b))

#endif /* _SSV6XXX_NG_H_ */
