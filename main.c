// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - module parameters, mac80211 registration and ieee80211_ops
 *
 * Station mode only, 2.4 GHz, 11b/g/n HT20 single stream, software crypto
 * (hardware decryption of received frames when `hw_decrypt` is on, sec.c),
 * minstrel_ht as the rate controller. A-MPDU (TX aggregation + the single RX
 * block-ack session) is implemented in ampdu.c and gated by the `ampdu`
 * parameter.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/etherdevice.h>
#include <linux/stringify.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "ssv6xxx_ng.h"
#include "debugfs.h"
#include "ops.h"
#include "phy_tables.h"
#include "sec.h"

/* ------------------------------------------------------------------------ */
/* Module parameters                                                        */
/* ------------------------------------------------------------------------ */

static char *firmware_name = "ssv6051-sw.bin";
module_param_named(firmware_name, firmware_name, charp, 0444);
MODULE_PARM_DESC(firmware_name, "Firmware image passed to request_firmware()");

/*
 * `mac` is declared further down with its own setter (a plain charp module
 * parameter would accept a malformed address silently).
 */
static char *mac_param;

static unsigned int crystal_type = 24;
module_param_named(crystal_type, crystal_type, uint, 0444);
MODULE_PARM_DESC(crystal_type, "Crystal frequency in MHz: 24, 26 or 40");

static unsigned int volt_regulator = 1;
module_param_named(volt_regulator, volt_regulator, uint, 0444);
MODULE_PARM_DESC(volt_regulator, "Regulator type: 0 = DCDC, 1 = LDO");

static unsigned int def_chan = 6;
module_param_named(def_chan, def_chan, uint, 0444);
MODULE_PARM_DESC(def_chan, "Channel programmed before the first set_channel (1-14)");

/*
 * EIRP in dBm the module radiates at TX gain level 0; declared to cfg80211 as
 * every channel's max_power. This is a statement about the radio, not a limit
 * the driver enforces: cfg80211 applies chan->max_power = min(this, the
 * regulatory domain's max_reg_power) (net/wireless/reg.c), so declaring more
 * than the PA can deliver makes `iw phy` lie and lets mac80211 ask for a power
 * the hardware never reaches. 18 dBm is a datasheet-class estimate for a
 * 2.4 GHz part with an integrated antenna (conducted output plus antenna gain),
 * not a measurement of this board - replace it with the module figure when
 * there is one (spec.md §3/§4).
 *
 * The same number is the anchor of the dBm-to-gain-level mapping (level 0 =
 * this power, one level = -0.5 dB), so it must stay the EIRP level 0 really
 * produces, not an aspiration.
 */
static unsigned int tx_max_eirp_dbm = 18;
module_param_named(tx_max_eirp_dbm, tx_max_eirp_dbm, uint, 0444);
MODULE_PARM_DESC(tx_max_eirp_dbm,
	"EIRP in dBm radiated at TX gain level 0, declared as the channels' max_power (datasheet estimate, not a measurement)");

/* Declared power outside this range is a configuration mistake, not a driver
 * capability: no 2.4 GHz domain allows more than 30 dBm EIRP and 0 dBm would
 * tell cfg80211 the radio transmits nothing.
 */
#define SSV6XXX_NG_TX_MAX_EIRP_DBM_MIN 1
#define SSV6XXX_NG_TX_MAX_EIRP_DBM_MAX 30

static unsigned int tx_gain_gn;
module_param_named(tx_gain_gn, tx_gain_gn, uint, 0444);
MODULE_PARM_DESC(tx_gain_gn,
	"Index into the 2.4 GHz TX gain table for 11g/n (0 = loudest row, ~0.5 dB quieter per step), 0 = chip default; can only reduce the level the regulatory target allows");

/*
 * A-MPDU TX aggregation and the single RX BA session. Validated on hardware:
 * aggregates reach the air, the peer answers with BlockAcks and the BA window
 * drains without timeouts (see spec.md section 5.7). With 0 the driver is
 * byte-for-byte the pre-A-MPDU behaviour: no aggregation capability, no BA
 * session in either direction, no delayed work.
 *
 * Note what that costs on a real network: the association's HT capabilities
 * still advertise A-MPDU (the flag is not part of the IE, mac80211 always sends
 * the configured ampdu_factor/density), so the AP keeps aggregating while this
 * end has no BA agreement and loses most subframes. Measured 2026-12 on an
 * RK322x: RX fell to ~1 Mbit/s in 128 KB bursts with whole seconds of no
 * progress, against tens of Mbit/s with ampdu=1. The parameter is therefore a
 * TX-side A/B knob, not a way to make RX faster on an aggregating AP; a real
 * "no aggregation" mode would have to give up 11n in the association
 * (todo.md).
 */
static bool ampdu = true;
module_param_named(ampdu, ampdu, bool, 0444);
MODULE_PARM_DESC(ampdu,
	"A-MPDU TX aggregation and RX BA session (default on); with 0 an aggregating AP loses most RX subframes, see spec.md §3");

/*
 * Hardware decryption of received data frames (CCMP and TKIP), sec.c. The
 * keys are programmed into the security engine's SRAM tables and the frames
 * arrive at mac80211 already decrypted; .set_key() still returns
 * -EOPNOTSUPP, so transmitted frames keep mac80211's software encryption
 * and the RX frames are marked RX_FLAG_DECRYPTED. With 0 the driver is
 * byte-for-byte the pre-offload behaviour (mac80211 software crypto both
 * ways) - the fallback if the engine misbehaves on a given network.
 */
static bool hw_decrypt = true;
module_param_named(hw_decrypt, hw_decrypt, bool, 0444);
MODULE_PARM_DESC(hw_decrypt,
	"Decrypt received data frames with the hardware security engine (CCMP/TKIP, default on)");

static unsigned int tx_gain_b;
module_param_named(tx_gain_b, tx_gain_b, uint, 0444);
MODULE_PARM_DESC(tx_gain_b,
	"As tx_gain_gn, for 11b");

/*
 * High-water mark of TX IDs in flight (ADR_TRX_ID_THRESHOLD, 8-bit field;
 * the vendor programs 63, the non-SSV6200_ECO branch of ssv6200.h). One HCI
 * drain round hands out at most this many frames, then waits for the firmware
 * to release the IDs (resource-low interrupt / rx kick): a higher value
 * pipelines more frames into the chip while the previous batch is still on
 * air, which is what caps the uplink throughput. Measured on hardware: 19
 * stalls TCP under loss.
 */
static unsigned int tx_id_threshold = 63;
module_param_named(tx_id_threshold, tx_id_threshold, uint, 0444);
MODULE_PARM_DESC(tx_id_threshold,
	"Max TX IDs in flight before the resource-low interrupt (1-127, default 63, vendor 63)");

/*
 * Vendor ssmac/ampdu.c:1052 `volatile int max_aggr_num = 24` — a runtime
 * knob there (tunable via the debug interface), the per-TID agg_num_max and
 * the aggregation fill limit. The BA window is 64 slots, so with 24 MPDUs
 * per aggregate only 2.67 aggregates fit in flight: a third parked aggregate
 * waits for BA completions (the ba_win_full counter). Lowering it trades
 * per-aggregate overhead for window room and faster ACK turnaround. 24 is
 * the shipped vendor value; the hardware sweet spot is found by test.
 */
static unsigned int max_aggr_num = 24;
module_param_named(max_aggr_num, max_aggr_num, uint, 0444);
MODULE_PARM_DESC(max_aggr_num,
	"Max MPDUs per TX A-MPDU (1-24, default 24, vendor 24); with the 64-slot BA window this caps how many aggregates can be in flight");

/*
 * Page budget of a single HCI drain round. The 2025-11 bidir wedge showed the
 * firmware dying when the drain handed it 2-3 back-to-back ~16 KB aggregates
 * (63 pages each, half of the 126-page pool per aggregate): this caps what one
 * round may hand over, the remainder waits for the next RESOURCE_LOW/enqueue
 * kick. 0 = unlimited (vendor behaviour).
 */
static unsigned int tx_burst_pages = 64;
module_param_named(tx_burst_pages, tx_burst_pages, uint, 0444);
MODULE_PARM_DESC(tx_burst_pages,
	"Max firmware pages handed to the chip per TX drain round (0 = unlimited, default 64 = one max-size aggregate)");

/*
 * Trace of the register window: `read_reg()`/`write_reg()` log address, value
 * and size for every successful access when this is on *and* dynamic debug is
 * enabled for the module. Off by default, and not because the rule in
 * spec.md §1.8 ("every register access logs") was dropped: one access is on
 * the frame path. The RX drain takes its gate+length snapshot from
 * ADR_SYSTEM_INFORMATION_REG (`rx_peek_status()`, one register read per
 * received frame plus one per drain pass, spec.md §5.1), so this trace alone
 * produces ~2900 lines/s at 30 Mbit/s - more than every other callsite in the
 * driver together, and each line is a printk on the workqueue that also reads
 * the bus (spec.md §8.3: the whole module at once costs 33 -> 3.7 Mbit/s).
 * With the parameter off, `+p` on the module stays usable during traffic and
 * the register trace is one sysfs write away for bring-up and for a stalled
 * drain, where the access rate is low and the sequence is the evidence.
 *
 * Writable (0644) on purpose: unlike the thresholds above, flipping it while
 * the interface is up is the point - a reproducer does not reload the module.
 */
static bool regs_trace;
module_param_named(regs_trace, regs_trace, bool, 0644);
MODULE_PARM_DESC(regs_trace,
	"Log every register-window read/write (address, value, size) at debug level (default 0: one access per received frame, see spec.md §8.3)");

bool ssv6xxx_ng_regs_trace(void)
{
	return regs_trace;
}

const char *ssv6xxx_ng_firmware_name(void)
{
	if (!firmware_name || !*firmware_name)
		return "ssv6051-sw.bin";
	return firmware_name;
}

static u8 param_mac[ETH_ALEN];
static bool param_mac_valid;
/*
 * Serialises mac_param against the sysfs .get: param_set frees and re-strdups
 * the string, and a concurrent param_get_charp could read the freed pointer.
 * (0444 makes the set insmod-only, the lock makes it correct regardless.)
 */
static DEFINE_MUTEX(ssv6xxx_ng_param_mac_lock);

static int ssv6xxx_ng_param_mac_set(const char *val,
				    const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&ssv6xxx_ng_param_mac_lock);

	/*
	 * Keep the raw string for the sysfs .get (module_param_cb has no
	 * auto-free; the one allocation lives as long as the module).
	 */
	kfree(mac_param);
	mac_param = NULL;

	param_mac_valid = false;

	if (!val) {
		mutex_unlock(&ssv6xxx_ng_param_mac_lock);
		return 0;
	}

	ret = sscanf(val, "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx",
		     &param_mac[0], &param_mac[1], &param_mac[2],
		     &param_mac[3], &param_mac[4], &param_mac[5]);
	if (ret != ETH_ALEN) {
		pr_err("ssv6xxx_ng: mac: '%s' is not aa:bb:cc:dd:ee:ff\n", val);
		mutex_unlock(&ssv6xxx_ng_param_mac_lock);
		return -EINVAL;
	}

	if (!is_valid_ether_addr(param_mac)) {
		pr_err("ssv6xxx_ng: mac: %pM is not a valid unicast address\n",
		       param_mac);
		mutex_unlock(&ssv6xxx_ng_param_mac_lock);
		return -EINVAL;
	}

	mac_param = kstrdup(val, GFP_KERNEL);
	if (!mac_param) {
		mutex_unlock(&ssv6xxx_ng_param_mac_lock);
		return -ENOMEM;
	}
	param_mac_valid = true;
	mutex_unlock(&ssv6xxx_ng_param_mac_lock);
	return 0;
}

static int ssv6xxx_ng_param_mac_get(char *buf, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&ssv6xxx_ng_param_mac_lock);
	ret = param_get_charp(buf, kp);
	mutex_unlock(&ssv6xxx_ng_param_mac_lock);

	return ret;
}

static const struct kernel_param_ops ssv6xxx_ng_mac_param_ops = {
	.set = ssv6xxx_ng_param_mac_set,
	.get = ssv6xxx_ng_param_mac_get,
};

module_param_cb(mac, &ssv6xxx_ng_mac_param_ops, &mac_param, 0444);
MODULE_PARM_DESC(mac, "MAC address override (aa:bb:cc:dd:ee:ff), wins over the efuse");

const u8 *ssv6xxx_ng_param_mac(void)
{
	return param_mac_valid ? param_mac : NULL;
}

unsigned int ssv6xxx_ng_crystal_type(void)
{
	switch (crystal_type) {
	case 26:
		return SSV6XXX_IQK_CFG_XTAL_26M;
	case 40:
		return SSV6XXX_IQK_CFG_XTAL_40M;
	case 24:
		return SSV6XXX_IQK_CFG_XTAL_24M;
	default:
		pr_warn("ssv6xxx_ng: crystal_type %u unknown, using 24 MHz\n",
			crystal_type);
		return SSV6XXX_IQK_CFG_XTAL_24M;
	}
}

unsigned int ssv6xxx_ng_volt_regulator(void)
{
	return volt_regulator == SSV6XXX_VOLT_DCDC_CONVERT ?
		SSV6XXX_VOLT_DCDC_CONVERT : SSV6XXX_VOLT_LDO_CONVERT;
}

unsigned int ssv6xxx_ng_def_chan(unsigned int def)
{
	if (def_chan >= 1 && def_chan <= 14)
		return def_chan;
	return def;
}

unsigned int ssv6xxx_ng_tx_gain_gn(void)
{
	return tx_gain_gn < ssv6xxx_ng_wifi_tx_gain_len ? tx_gain_gn : 0;
}

unsigned int ssv6xxx_ng_tx_gain_b(void)
{
	return tx_gain_b < ssv6xxx_ng_wifi_tx_gain_len ? tx_gain_b : 0;
}

unsigned int ssv6xxx_ng_tx_max_eirp_dbm(void)
{
	unsigned int eirp = tx_max_eirp_dbm;

	if (eirp < SSV6XXX_NG_TX_MAX_EIRP_DBM_MIN)
		eirp = SSV6XXX_NG_TX_MAX_EIRP_DBM_MIN;
	else if (eirp > SSV6XXX_NG_TX_MAX_EIRP_DBM_MAX)
		eirp = SSV6XXX_NG_TX_MAX_EIRP_DBM_MAX;
	else
		return eirp;

	pr_warn("ssv6xxx_ng: tx_max_eirp_dbm %u out of range %u-%u, declaring %u dBm\n",
		tx_max_eirp_dbm, SSV6XXX_NG_TX_MAX_EIRP_DBM_MIN,
		SSV6XXX_NG_TX_MAX_EIRP_DBM_MAX, eirp);

	return eirp;
}

unsigned int ssv6xxx_ng_tx_id_threshold(void)
{
	/* 8-bit register field, pool of SSV6200_ID_NUMBER (128) IDs. */
	if (tx_id_threshold < 1 || tx_id_threshold > 127)
		return SSV6XXX_NG_ID_TX_THRESHOLD;

	return tx_id_threshold;
}

unsigned int ssv6xxx_ng_max_aggr_num(void)
{
	/* Compile-time bound: the ampdu.h wire arrays are sized MAX_AGGR_NUM. */
	if (max_aggr_num < 1 || max_aggr_num > SSV6XXX_NG_AGGR_NUM_MAX)
		return SSV6XXX_NG_AGGR_NUM_MAX;

	return max_aggr_num;
}

unsigned int ssv6xxx_ng_tx_burst_pages(void)
{
	/* 0 = unlimited (vendor behaviour); above the pool it would only
	 * stall every round against the free_tx_page check. */
	if (tx_burst_pages > SSV6XXX_NG_PAGE_TX_THRESHOLD)
		return SSV6XXX_NG_PAGE_TX_THRESHOLD;

	return tx_burst_pages;
}

/* ------------------------------------------------------------------------ */
/* Revision ops                                                             */
/* ------------------------------------------------------------------------ */

const struct ssv6xxx_ng_ops *ssv6xxx_ng_ops_by_identity(u32 chip_identity)
{
	switch (chip_identity) {
	case SSV6051Q_P1:
		return &ssv6xxx_ng_ops_q_p1;
	case SSV6051Q_P2:
		return &ssv6xxx_ng_ops_q_p2;
	case SSV6051Q:
		return &ssv6xxx_ng_ops_q;
	case SSV6051Z:
		return &ssv6xxx_ng_ops_z;
	case SSV6051P:
		return &ssv6xxx_ng_ops_p;
	default:
		return NULL;
	}
}

/* ------------------------------------------------------------------------ */
/* Band table                                                               */
/* ------------------------------------------------------------------------ */

/*
 * No max_power here: the declared EIRP is the tx_max_eirp_dbm parameter and
 * ssv6xxx_ng_mac80211_alloc() patches it into the copy cfg80211 owns. A
 * compiled-in value would be a second copy of the same statement, free to
 * diverge from the parameter silently.
 */
#define SSV6XXX_NG_CHAN2G(_freq, _idx) \
	{ .band = NL80211_BAND_2GHZ, .center_freq = (_freq), \
	  .hw_value = (_idx) }

static const struct ieee80211_channel ssv6xxx_ng_channels_2ghz[] = {
	SSV6XXX_NG_CHAN2G(2412, 1),  SSV6XXX_NG_CHAN2G(2417, 2),
	SSV6XXX_NG_CHAN2G(2422, 3),  SSV6XXX_NG_CHAN2G(2427, 4),
	SSV6XXX_NG_CHAN2G(2432, 5),  SSV6XXX_NG_CHAN2G(2437, 6),
	SSV6XXX_NG_CHAN2G(2442, 7),  SSV6XXX_NG_CHAN2G(2447, 8),
	SSV6XXX_NG_CHAN2G(2452, 9),  SSV6XXX_NG_CHAN2G(2457, 10),
	SSV6XXX_NG_CHAN2G(2462, 11), SSV6XXX_NG_CHAN2G(2467, 12),
	SSV6XXX_NG_CHAN2G(2472, 13), SSV6XXX_NG_CHAN2G(2484, 14),
};

/* hw_value is the firmware rate index (see ssv6xxx_ng_rate_legacy_to_hw). */
#define SSV6XXX_NG_RATE(_bitrate, _hw_rate, _flags) \
	{ .bitrate = (_bitrate), .hw_value = (_hw_rate), .flags = (_flags), \
	  .hw_value_short = (_flags) & IEEE80211_RATE_SHORT_PREAMBLE ? \
	  (_hw_rate) + 3 : 0 }

static const struct ieee80211_rate ssv6xxx_ng_rates_2ghz[] = {
	SSV6XXX_NG_RATE(10, 0, 0),
	SSV6XXX_NG_RATE(20, 1, IEEE80211_RATE_SHORT_PREAMBLE),
	SSV6XXX_NG_RATE(55, 2, IEEE80211_RATE_SHORT_PREAMBLE),
	SSV6XXX_NG_RATE(110, 3, IEEE80211_RATE_SHORT_PREAMBLE),
	SSV6XXX_NG_RATE(60, 7, 0),
	SSV6XXX_NG_RATE(90, 8, 0),
	SSV6XXX_NG_RATE(120, 9, 0),
	SSV6XXX_NG_RATE(180, 10, 0),
	SSV6XXX_NG_RATE(240, 11, 0),
	SSV6XXX_NG_RATE(360, 12, 0),
	SSV6XXX_NG_RATE(480, 13, 0),
	SSV6XXX_NG_RATE(540, 14, 0),
};

#define HT_CAP_RX_STBC_ONE_STREAM 0x1

/*
 * Fill the static configuration init_hw() reads back. The vendor derives it in
 * ssv6xxx_read_configuration()/ssv6xxx_apply_cfg_file() while the card is
 * probed; here it comes from the module parameters, so it is ready as soon as
 * the ops are known.
 */
void ssv6xxx_ng_config_init(struct ssv6xxx_ng_dev *d)
{
	d->sh.cfg.hw_caps = SSV6200_HW_CAP_HT | SSV6200_HW_CAP_2GHZ |
			   SSV6200_HT_CAP_SGI_20 | SSV6200_HW_CAP_SECURITY;
	/*
	 * Both aggregation capabilities follow the parameter. The RX one gates
	 * AMPDU_AGGREGATION and every ampdu_action() branch, the TX one the
	 * aggregate build and the hardware delimiter check; setting AMPDU_RX
	 * unconditionally kept mac80211 negotiating sessions that ampdu=0 is
	 * documented to disable.
	 */
	if (ampdu)
		d->sh.cfg.hw_caps |= SSV6200_HW_CAP_AMPDU_TX |
				     SSV6200_HW_CAP_AMPDU_RX;
	if (!hw_decrypt)
		d->sh.cfg.hw_caps &= ~SSV6200_HW_CAP_SECURITY;
	d->sh.cfg.def_chan = ssv6xxx_ng_def_chan(6);
	d->sh.cfg.crystal_type = ssv6xxx_ng_crystal_type();
	d->sh.cfg.volt_regulator = ssv6xxx_ng_volt_regulator();
	d->sh.cfg.wifi_tx_gain_level_gn = ssv6xxx_ng_tx_gain_gn();
	d->sh.cfg.wifi_tx_gain_level_b = ssv6xxx_ng_tx_gain_b();
}

/* = vendor ieee80211_register_hw() half of ssv6xxx_init_device() = */
int ssv6xxx_ng_mac80211_alloc(struct ssv6xxx_ng_dev *d)
{
	struct ieee80211_hw *hw = d->hw;
	struct wiphy *wiphy = hw->wiphy;
	struct ieee80211_sta_ht_cap *ht_cap = &d->sband.ht_cap;
	unsigned int eirp, i;
	int ret;

	/* An unsigned long bitmap in this kernel, not a scalar. */
	ieee80211_hw_set(hw, SIGNAL_DBM);
	/* Only with the RX capability: ampdu=0 must not negotiate sessions. */
	if (d->sh.cfg.hw_caps & SSV6200_HW_CAP_AMPDU_RX)
		ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	hw->queues = 4;
	hw->max_rates = 4;
	hw->max_rate_tries = SSV6XXX_NG_HW_MAX_RATE_TRIES;
	hw->max_listen_interval = 1;
	/*
	 * Both the single-MPDU bookkeeping and the aggregate header live at
	 * skb->head; they are never on the same skb, so the larger of the two
	 * sets the headroom (vendor init.c does the same).
	 */
	hw->extra_tx_headroom = TXPB_OFFSET +
		SSV6XXX_NG_TX_HEAD_MIN(sizeof(struct ssv6xxx_ng_skb_info),
				       sizeof(struct ssv6xxx_ng_ampdu_hdr));
	hw->sta_data_size = sizeof(struct ssv6xxx_ng_sta);
	hw->vif_data_size = sizeof(struct ssv6xxx_ng_vif);
	/*
	 * RX aggregates are bounded by the hardware BA bitmap (ADR_BA_SB0/SB1,
	 * 64 bits) and by mac80211's HT maximum (64, net/mac80211/rx.c warns
	 * above it); the vendor clamps nothing (smac/dev.c takes params->buf_size
	 * as-is). mac80211 sizes both the peer's aggregate and its software
	 * reorder window from this (agg-rx.c:363), so any value below 64 is a
	 * self-imposed throughput cap.
	 */
	hw->max_rx_aggregation_subframes = SSV6XXX_NG_BA_WINDOW;
	hw->max_tx_aggregation_subframes = 64;

	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	/* ciphers: left to mac80211's software set. */
	wiphy->cipher_suites = NULL;
	wiphy->n_cipher_suites = 0;

	d->channels = kmemdup(ssv6xxx_ng_channels_2ghz,
			      sizeof(ssv6xxx_ng_channels_2ghz), GFP_KERNEL);
	/*
	 * ieee80211_rate is not plain data: mac80211 reads through it and
	 * cfg80211 bitrates are plain ints. kmemdup is fine here because the
	 * table is only ever read from, unlike the channel array whose flags
	 * cfg80211 clears while applying the regulatory limits.
	 */
	d->bitrates = kmemdup(ssv6xxx_ng_rates_2ghz,
			      sizeof(ssv6xxx_ng_rates_2ghz), GFP_KERNEL);
	if (!d->channels || !d->bitrates) {
		ret = -ENOMEM;
		goto err;
	}

	/*
	 * Declared EIRP, one value for the whole band: the module's output is
	 * flat enough across 2.4 GHz that per-channel numbers would be made
	 * up. cfg80211 clamps this to the regulatory domain's max_reg_power
	 * (chan->max_power = min(orig_mpwr, max_reg_power), reg.c).
	 */
	eirp = ssv6xxx_ng_tx_max_eirp_dbm();
	for (i = 0; i < ARRAY_SIZE(ssv6xxx_ng_channels_2ghz); i++)
		d->channels[i].max_power = eirp;

	d->sband.band = NL80211_BAND_2GHZ;
	d->sband.channels = d->channels;
	d->sband.n_channels = ARRAY_SIZE(ssv6xxx_ng_channels_2ghz);
	d->sband.bitrates = d->bitrates;
	d->sband.n_bitrates = ARRAY_SIZE(ssv6xxx_ng_rates_2ghz);

	memset(ht_cap, 0, sizeof(*ht_cap));
	ht_cap->cap = IEEE80211_HT_CAP_SM_PS;
	ht_cap->cap |= HT_CAP_RX_STBC_ONE_STREAM <<
		       IEEE80211_HT_CAP_RX_STBC_SHIFT;
	ht_cap->cap |= IEEE80211_HT_CAP_SGI_20;
	ht_cap->ampdu_factor = IEEE80211_HT_MAX_AMPDU_32K;
	ht_cap->ampdu_density = IEEE80211_HT_MPDU_DENSITY_8;
	ht_cap->mcs.rx_mask[0] = 0xff;
	ht_cap->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	ht_cap->mcs.rx_highest = cpu_to_le16(72);
	ht_cap->ht_supported = true;

	d->sband.ht_cap = *ht_cap;
	wiphy->bands[NL80211_BAND_2GHZ] = &d->sband;

	memcpy(d->sh.maddr[0].addr, d->mac, ETH_ALEN);
	wiphy->addresses = d->sh.maddr;
	wiphy->n_addresses = 1;

	ret = ieee80211_register_hw(hw);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: ieee80211_register_hw "
			"failed %d\n", ret);
		goto err;
	}

	d->registered = true;
	ssv6xxx_ng_debugfs_init(d);

	return 0;

err:
	kfree(d->channels);
	kfree(d->bitrates);
	d->channels = NULL;
	d->bitrates = NULL;
	return ret;
}

/*
 * Unregister and drop the band tables. Kept separate from
 * ssv6xxx_ng_mac80211_free() because the device (and its private data) is
 * still in use afterwards: the SDIO teardown runs on the same struct.
 */
void ssv6xxx_ng_mac80211_unregister(struct ssv6xxx_ng_dev *d)
{
	if (!d->registered)
		return;

	d->registered = false;
	ssv6xxx_ng_debugfs_exit(d);
	ieee80211_unregister_hw(d->hw);

	kfree(d->channels);
	kfree(d->bitrates);
	d->channels = NULL;
	d->bitrates = NULL;
}

/* Last user of the ieee80211_hw: the private data goes with it. */
void ssv6xxx_ng_mac80211_free(struct ssv6xxx_ng_dev *d)
{
	struct ieee80211_hw *hw = d->hw;

	ssv6xxx_ng_mac80211_unregister(d);

	if (hw)
		ieee80211_free_hw(hw);
}

/* ------------------------------------------------------------------------ */
/* mac80211 operations                                                      */
/* ------------------------------------------------------------------------ */

/* Defined next to sta_add(); ->start() re-programs the surviving slots. */
static void ssv6xxx_ng_sta_wsid_program(struct ssv6xxx_ng_dev *d,
					struct ssv6xxx_ng_sta *priv);

/*
 * Stop everything that touches the chip, without the mac80211 side effects of
 * ->stop: used by ->stop itself and by the restart path, where mac80211 calls
 * ->start again without a ->stop in between (ieee80211_reconfig()).
 */
static void ssv6xxx_ng_mac_teardown(struct ssv6xxx_ng_dev *d,
				    bool keep_stations)
{
	unsigned int i;
	struct sk_buff *skb;
	u32 reg_wsid[] = { ADR_WSID0, ADR_WSID1 };

	d->started = false;

	/* No A-MPDU work may run into the teardown below. */
	ssv6xxx_ng_ampdu_disarm(d);
	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		if (!d->sta[i].valid)
			continue;
		ssv6xxx_ng_ampdu_release_priv(d, &d->sta[i]);
		/*
		 * The key material is gone with the MAC state - init_mac()
		 * zeroes the key SRAM on the restart path, the firmware reset
		 * does the same on ->stop - so until set_key() runs again the
		 * frames have to go to mac80211's software crypto instead of
		 * being reported as already decrypted.
		 */
		d->sta[i].has_hw_decrypt = false;

		if (keep_stations) {
			/*
			 * A restart: mac80211 keeps the station and does NOT
			 * call ->sta_add() again - ieee80211_reconfig_stations()
			 * runs for AP/AP_VLAN interfaces only (util.c) and this
			 * driver is station-only - so the slot must stay valid,
			 * or find_sta() stops matching and every unicast frame
			 * is dropped. Only the A-MPDU state is discarded
			 * (mac80211 renegotiates the sessions) and the hardware
			 * WSID programming is re-done by ->start() after
			 * init_mac()'s soft reset cleared it.
			 */
			ssv6xxx_ng_ampdu_sta_fini(d, &d->sta[i]);
			continue;
		}

		/*
		 * ->stop: free the slot, with the same re-priming
		 * sta_remove() uses. The deauth has already run sta_remove()
		 * (which tolerates an already free slot).
		 */
		if (d->sta[i].hw_wsid >= 0 &&
		    d->sta[i].hw_wsid < SSV6XXX_NG_NUM_HW_STA)
			ssv6xxx_ng_write_reg(d, reg_wsid[d->sta[i].hw_wsid],
					     0x00);
		ssv6xxx_ng_ampdu_sta_fini(d, &d->sta[i]);
		d->sta[i].valid = false;
		d->sta[i].idx = i;
		d->sta[i].hw_wsid = -1;
		d->sta[i].addr[0] = 0;
		d->sta[i].beacon_rssi = 0;
	}
	if (d->rx_ba_sessions) {
		d->rx_ba_sessions = 0;
		d->rx_ba_sta = NULL;
		ssv6xxx_ng_ampdu_rx_ba_ctrl(d, false);
	}

	/*
	 * The release_priv() calls above park TX completions on d->tx_done
	 * (ampdu_tx_stop() defers off the mac80211 context); the ordered
	 * workqueue completes them after this returns.
	 */
	ssv6xxx_ng_rf_disable(d);
	ssv6xxx_ng_hci_stop(d);

	cancel_work_sync(&d->tx_work);
	cancel_work_sync(&d->rx_work);
	cancel_work_sync(&d->rx_deliver_work);

	/*
	 * Frames read off the bus but never delivered (stop raced the RX
	 * stages): they were consumed from the card, so dropping is all that
	 * is left.
	 */
	while ((skb = skb_dequeue(&d->rx_pending)))
		dev_kfree_skb_any(skb);

	ssv6xxx_ng_tx_flush(d);

	/*
	 * The WSID packet buffers allocated by init_mac() are NOT released
	 * here: ->start() runs init_mac() on every start (vendor
	 * ssv6200_start()) and releases the previous set itself, so the
	 * buffers stay valid for the interface that is still up, and
	 * ADR_SCRT_SET / ADR_INFO_IDX_ADDR never point at IDs the allocator
	 * has handed back. ->remove() releases the last set.
	 *
	 * Forget the vif this instance was running. ieee80211_reconfig() does NOT
	 * call ->remove_interface() before calling ->add_interface() again, so
	 * keeping d->vif here would make the re-add fail with -EOPNOTSUPP and
	 * trip the WARN_ON in util.c:2012, taking the interface down after every
	 * restart. Everything that read d->vif was cancelled above.
	 */
	d->vif = NULL;
	memset(d->bssid, 0, ETH_ALEN);
	d->assoc = false;
	d->aid = 0;
}

/* = vendor ssv6200_start() = */
static int ssv6xxx_ng_start(struct ieee80211_hw *hw)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ieee80211_channel *chan = hw->conf.chandef.chan;
	int ch = chan ? chan->hw_value : d->sh.cfg.def_chan;
	unsigned int i;
	int ret;

	mutex_lock(&d->lock);

	/*
	 * Never bring the radio up on a channel the regulatory domain disabled.
	 * cfg80211 marks the channel and mac80211 refuses such a chandef, but
	 * the invariant belongs to the driver too: ->start is the one place that
	 * programs a channel without a preceding ->config, and a DISABLED
	 * channel means "no transmission at all".
	 */
	if (chan && (chan->flags & IEEE80211_CHAN_DISABLED)) {
		dev_err(d->dev, "ssv6xxx_ng: ifup: channel %u MHz is disabled by the regulatory domain, not starting\n",
			chan->center_freq);
		mutex_unlock(&d->lock);
		return -EINVAL;
	}

	dev_dbg(d->dev, "ssv6xxx_ng: ifup: start, channel %d\n", ch);

	/*
	 * ieee80211_reconfig() calls ->start again after a restart without a
	 * preceding ->stop, so tear the previous instance down first: the HCI
	 * would still be armed and the TX queues would be flushed twice. The
	 * station slots survive, because mac80211 still holds those stations.
	 */
	if (d->started)
		ssv6xxx_ng_mac_teardown(d, true);

	/*
	 * Vendor ssv6200_start() calls ssv6xxx_init_mac() on every start, and
	 * so does this: the MAC soft reset, the WSID packet buffers, the PHY
	 * info tables and the decision table are all re-established, in this
	 * order, before the firmware is booted on top of that state.
	 *
	 * deinit_mac() first, unconditionally: it releases the buffer set the
	 * previous instance allocated, and any partial set a failed init_mac()
	 * left behind (init_mac() stores each allocation as it goes and
	 * returns -ENOMEM mid-loop, so a retry without this would orphan the
	 * pages the firmware allocator has already handed out).
	 */
	dev_dbg(d->dev, "ssv6xxx_ng: ifup: MAC init\n");
	ssv6xxx_ng_deinit_mac(d);
	ret = ssv6xxx_ng_init_mac(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: ifup: MAC init failed %d\n",
			ret);
		goto out;
	}

	/*
	 * init_mac()'s soft reset cleared ADR_WSID0/1: program the slots that
	 * survived a restart again, or the firmware stops matching the peer's
	 * unicast traffic to its WSID.
	 */
	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		if (d->sta[i].valid)
			ssv6xxx_ng_sta_wsid_program(d, &d->sta[i]);
	}

	ret = ssv6xxx_ng_fw_download(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: ifup: firmware download "
			"failed %d\n", ret);
		goto out;
	}

	ret = ssv6xxx_ng_fw_check_version(d);
	if (ret)
		goto out;

	/*
	 * The firmware is running: enable the PHY macro engine, which the
	 * vendor leaves off until the version check passes.
	 */
	ret = ssv6xxx_ng_reg_set_bits(d, ADR_PHY_EN_1,
				      (1 << RG_PHY_MD_EN_SFT),
				      RG_PHY_MD_EN_MSK);
	if (ret)
		goto out;

	/*
	 * Program the TX power before calibrating: INIT_CALI ships the whole
	 * PHY image plus the TX_SCALE defaults, so a level applied afterwards
	 * would leave the firmware's own calibration anchored to the probe
	 * value (d->lock is already held here).
	 */
	ssv6xxx_ng_apply_tx_power(d);

	ret = ssv6xxx_ng_do_iq_calib(d);
	if (ret)
		dev_warn(d->dev, "ssv6xxx_ng: phy: INIT_CALI failed %d\n", ret);

	/*
	 * Z/P: latch the values the calibration left in the channel rows; the
	 * first set_channel() to 1..12 restores them.
	 *
	 * Only while the rows hold the 1..12 programming and the firmware is
	 * about to be tuned into that range: after a session on 13/14
	 * (ipd_channel_touch) the registers hold the 13/14 values, and
	 * latching those would program them back on channels 1..12. A failed
	 * read leaves the row's previous value alone (read_reg() returns
	 * 0xffffffff on a bus error, which would poison the restore value).
	 */
	if (d->sh.p_ch_cfg && d->sh.ch_cfg_size && !d->sh.ipd_channel_touch &&
	    ch <= 12) {
		u32 val;

		for (i = 0; i < d->sh.ch_cfg_size; i++) {
			if (!ssv6xxx_ng_read_reg(d, d->sh.p_ch_cfg[i].reg_addr,
						 &val))
				d->sh.p_ch_cfg[i].ch1_12_value = val;
		}
	}

	ret = ssv6xxx_ng_set_channel(d, ch);
	if (ret)
		dev_warn(d->dev, "ssv6xxx_ng: phy: channel %d failed %d\n", ch,
			 ret);

	d->cur_channel = chan;

	/*
	 * Flag the device live before the interrupt is claimed, so a frame that
	 * arrives immediately is drained rather than dropped by rx_work.
	 */
	d->started = true;

	ret = ssv6xxx_ng_hci_start(d);
	if (ret) {
		d->started = false;
		/*
		 * Never reached the firmware stop path, so the MAC is in an
		 * unknown state: the next ->start re-runs init_mac() from
		 * scratch anyway, which is what the vendor's ->start does on
		 * every call.
		 */
		goto out;
	}

	ssv6xxx_ng_rf_enable(d);

	ieee80211_wake_queues(hw);

	/*
	 * Drain whatever the firmware queued while ->start was running.
	 *
	 * mac80211 sets local->started before calling ->start (driver-ops.c),
	 * so IRQs raised during the MAC init, the firmware download, the clock
	 * switch and INIT_CALI reach ssv6xxx_ng_sdio_isr() while d->started is
	 * still false and are dropped there on purpose (nothing may be delivered
	 * before the handler state exists). Those frames are never announced
	 * again, so without this kick rx_work would not run until the next RX
	 * interrupt and everything the firmware queued in that window would sit
	 * in the queue.
	 */
	ssv6xxx_ng_rx_queue(d);

	/*
	 * The one info-level line of ->start: the version that actually booted
	 * (the gate above accepted it), the channel the radio is tuned to, the
	 * TX power level that came out of it and the bus clock it ended up on.
	 * Everything else ->start does is per-frame or per-register detail and
	 * stays at debug level.
	 *
	 * A plain `ip link set up` has no channel yet, so mac80211 has not
	 * computed power_level and the radio runs on the chip default: say so
	 * instead of printing "0 dBm", which would read as a real setting.
	 */
	if (d->sh.tx_power_dbm != INT_MIN)
		dev_info(d->dev, "ssv6xxx_ng: ifup: done, firmware v%u, "
			 "channel %d, tx power %d dBm (level %u), bus %u Hz\n",
			 d->fw_version, ch, d->sh.tx_power_dbm,
			 d->sh.tx_power_level, ssv6xxx_ng_bus_clock(d));
	else
		dev_info(d->dev, "ssv6xxx_ng: ifup: done, firmware v%u, "
			 "channel %d, tx power unset (level %u), bus %u Hz\n",
			 d->fw_version, ch, d->sh.tx_power_level,
			 ssv6xxx_ng_bus_clock(d));

out:
	mutex_unlock(&d->lock);
	return ret;
}

/* = vendor ssv6200_stop() = */
static void ssv6xxx_ng_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	/* Where the radio was: the teardown does not report it back. */
	int ch = d->hw_chan;

	mutex_lock(&d->lock);

	dev_dbg(d->dev, "ssv6xxx_ng: ifdown: stop%s\n",
		suspend ? " (system suspend)" : "");

	ssv6xxx_ng_mac_teardown(d, false);

	dev_info(d->dev, "ssv6xxx_ng: ifdown: done, channel %d\n", ch);

	mutex_unlock(&d->lock);
}

static int ssv6xxx_ng_add_interface(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ssv6xxx_ng_vif *priv = (struct ssv6xxx_ng_vif *)vif->drv_priv;

	if (vif->type != NL80211_IFTYPE_STATION)
		return -EOPNOTSUPP;

	if (d->vif)
		return -EOPNOTSUPP;

	memset(priv, 0, sizeof(*priv));
	d->vif = vif;

	dev_dbg(d->dev, "ssv6xxx_ng: ifup: interface %pM added\n", vif->addr);

	return 0;
}

static void ssv6xxx_ng_remove_interface(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif)
{
	struct ssv6xxx_ng_dev *d = hw->priv;

	dev_dbg(d->dev, "ssv6xxx_ng: ifdown: interface %pM removed\n",
		vif->addr);

	d->vif = NULL;
	memset(d->bssid, 0, ETH_ALEN);
	d->assoc = false;
}

static int ssv6xxx_ng_config(struct ieee80211_hw *hw, int radio_idx,
			     u32 changed)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ieee80211_channel *chan = hw->conf.chandef.chan;

	/*
	 * Never tune a channel the regulatory domain disabled: cfg80211 flags
	 * it and mac80211 should not ask, but this is the only path that
	 * programs the radio for a new channel and "disabled" means the driver
	 * must not radiate there at all. Refuse before touching anything.
	 */
	if ((changed & IEEE80211_CONF_CHANGE_CHANNEL) && chan &&
	    (chan->flags & IEEE80211_CHAN_DISABLED)) {
		dev_err(d->dev, "ssv6xxx_ng: phy: channel %u MHz is disabled by the regulatory domain, not tuning\n",
			chan->center_freq);
		return -EINVAL;
	}

	if ((changed & IEEE80211_CONF_CHANGE_CHANNEL) && chan && d->started) {
		if (!d->cur_channel ||
		    d->cur_channel->hw_value != chan->hw_value) {
			mutex_lock(&d->lock);
			ssv6xxx_ng_set_channel(d, chan->hw_value);
			d->cur_channel = chan;
			mutex_unlock(&d->lock);
		}
	}

	/*
	 * Power without a channel change: reprogram ADR_TX_GAIN_FACTOR only, no
	 * retuning (set_channel() already ended with its own apply, so a
	 * combined change costs a second no-op call here).
	 *
	 * This is the hw-wide level. `iw dev wlan0 set txpower` does not come
	 * through here: with NL80211_FEATURE_VIF_TXPOWER mac80211 stores it per
	 * vif and defers hw->conf.power_level to the next channel change, so
	 * that path is BSS_CHANGED_TXPOWER in bss_info_changed().
	 */
	if ((changed & IEEE80211_CONF_CHANGE_POWER) && d->started) {
		mutex_lock(&d->lock);
		ssv6xxx_ng_apply_tx_power(d);
		mutex_unlock(&d->lock);
	}

	return 0;
}

static u64 ssv6xxx_ng_prepare_multicast(struct ieee80211_hw *hw,
					struct netdev_hw_addr_list *mc_list)
{
	return (u64)mc_list->count;
}

/*
 * The chip runs one fixed RX filter table (the decision table programmed by
 * init_mac()); no filter bit is wired to a register here, so what mac80211
 * asks for is acknowledged and otherwise ignored - same as the vendor, which
 * only clips the flag set.
 */
#define SSV6XXX_NG_SUPPORTED_FILTERS \
	(FIF_ALLMULTI | FIF_CONTROL | FIF_OTHER_BSS | FIF_BCN_PRBRESP_PROMISC)

static void ssv6xxx_ng_configure_filter(struct ieee80211_hw *hw,
					unsigned int changed_flags,
					unsigned int *total_flags,
					u64 multicast)
{
	(void)hw;
	(void)changed_flags;
	(void)multicast;

	*total_flags &= SSV6XXX_NG_SUPPORTED_FILTERS;
}

static void ssv6xxx_ng_bss_info_changed(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif,
					struct ieee80211_bss_conf *info,
					u64 changed)
{
	struct ssv6xxx_ng_dev *d = hw->priv;

	if (changed & BSS_CHANGED_ERP_PREAMBLE)
		d->use_short_preamble = info->use_short_preamble;

	if (changed & BSS_CHANGED_BASIC_RATES)
		ssv6xxx_ng_rc_update_basic_rate(d, info->basic_rates);

	if ((changed & BSS_CHANGED_BSSID) && info->bssid) {
		memcpy(d->bssid, info->bssid, ETH_ALEN);
		ssv6xxx_ng_write_reg(d, ADR_BSSID_0,
				     get_unaligned_le32(&d->bssid[0]));
		/*
		 * 16 bits, not 32: ADR_BSSID_1 carries BSSID[47:32] only
		 * (GET_BSSID_47_32 masks 0x0000ffff). The vendor casts the
		 * 6-byte address to u32 here and so reads two bytes past the
		 * array and writes them into the reserved upper half; the low
		 * half - the only part the MAC compares - is identical either
		 * way, so use the width the field actually has.
		 */
		ssv6xxx_ng_write_reg(d, ADR_BSSID_1,
				     get_unaligned_le16(&d->bssid[4]));
		dev_dbg(d->dev, "ssv6xxx_ng: mac: BSSID %pM\n", d->bssid);
	}

	if (changed & BSS_CHANGED_ERP_SLOT) {
		u32 regval = 0;

		ssv6xxx_ng_read_reg(d, ADR_MTX_DUR_SIFS_G, &regval);
		regval &= MTX_DUR_BURST_SIFS_G_I_MSK;
		regval |= 0xa << MTX_DUR_BURST_SIFS_G_SFT;
		regval &= MTX_DUR_SLOT_G_I_MSK;
		regval |= (info->use_short_slot ? 9 : 20) << MTX_DUR_SLOT_G_SFT;
		ssv6xxx_ng_write_reg(d, ADR_MTX_DUR_SIFS_G, regval);
	}

	if (changed & BSS_CHANGED_ASSOC) {
		/* Association state lives on the vif in this kernel. */
		d->assoc = vif->cfg.assoc;
		d->aid = vif->cfg.aid;
		dev_dbg(d->dev, "ssv6xxx_ng: mac: assoc %d aid %u\n",
			vif->cfg.assoc, vif->cfg.aid);
	}

	/*
	 * `iw dev wlan0 set txpower`: mac80211 recomputes the vif's own level
	 * and notifies here, but leaves hw->conf.power_level until the next
	 * channel change, so this is the only hook that sees the setting.
	 * During a software scan every probe is a set_channel() and the tuning
	 * that closes the scan applies the new level anyway (apply_tx_power()
	 * reads the vif level), so nothing is poked between two channels.
	 *
	 * Last in the handler on purpose: mac80211 sends BSS_CHANGED_TXPOWER
	 * together with the association programming, and the BSSID/slot setup
	 * above must not queue behind an SDIO round trip. Note that
	 * apply_tx_power() refuses to re-send INIT_CALI while associated.
	 */
	if ((changed & BSS_CHANGED_TXPOWER) && d->started && !d->scanning) {
		mutex_lock(&d->lock);
		ssv6xxx_ng_apply_tx_power(d);
		mutex_unlock(&d->lock);
	}
}

static int ssv6xxx_ng_conf_tx(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif, unsigned int link_id,
			      u16 ac,
			      const struct ieee80211_tx_queue_params *params)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	u32 cw;
	u8 hw_txqid;

	if (ac >= SSV6XXX_NG_WMM_NUM_AC)
		return -EINVAL;

	hw_txqid = d->tx.hw_txqid[ac];

	cw = (params->aifs - 1) & 0xf;
	cw |= ((ilog2(params->cw_min + 1)) & 0xf) << TXQ1_MTX_Q_ECWMIN_SFT;
	cw |= ((ilog2(params->cw_max + 1)) & 0xf) << TXQ1_MTX_Q_ECWMAX_SFT;
	cw |= ((params->txop) & 0xff) << TXQ1_MTX_Q_TXOP_LIMIT_SFT;

	ssv6xxx_ng_write_reg(d, ADR_TXQ0_MTX_Q_AIFSN + 0x100 * hw_txqid, cw);

	return 0;
}

static void ssv6xxx_ng_sw_scan_start(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     const u8 *mac_addr)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	u32 cca = 0, cca1 = 0;

	/* Widen 11b CCA while scanning, as the vendor does. */
	ssv6xxx_ng_read_reg(d, ADR_RX_11B_CCA_CONTROL, &cca);
	ssv6xxx_ng_write_reg(d, ADR_RX_11B_CCA_CONTROL, 0x0);
	ssv6xxx_ng_read_reg(d, ADR_RX_11B_CCA_1, &cca1);
	ssv6xxx_ng_write_reg(d, ADR_RX_11B_CCA_1, 0x20230080);

	d->scan_cca = cca;
	d->scan_cca1 = cca1;
	d->scanning = true;

	dev_dbg(d->dev, "ssv6xxx_ng: phy: scan start\n");
}

static void ssv6xxx_ng_sw_scan_complete(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif)
{
	struct ssv6xxx_ng_dev *d = hw->priv;

	ssv6xxx_ng_write_reg(d, ADR_RX_11B_CCA_CONTROL, d->scan_cca);
	ssv6xxx_ng_write_reg(d, ADR_RX_11B_CCA_1, d->scan_cca1);
	d->scanning = false;

	dev_dbg(d->dev, "ssv6xxx_ng: phy: scan complete\n");
}

/*
 * What the driver programmed, not a measurement: the dBm value comes from the
 * `tx_max_eirp_dbm` anchor the gain level was derived from, so it is nominal
 * (spec.md §4). INT_MIN means no target was ever configured and the radio runs
 * on the chip default: report what mac80211 itself believes in that case.
 */
static int ssv6xxx_ng_get_txpower(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  unsigned int link_id, int *dbm)
{
	struct ssv6xxx_ng_dev *d = hw->priv;

	if (d->sh.tx_power_dbm == INT_MIN)
		*dbm = d->hw->conf.power_level;
	else
		*dbm = d->sh.tx_power_dbm;

	return 0;
}

/*
 * Program a station slot's hardware WSID: address, enable, and the per-TID RX
 * sequence counters cleared, exactly as the vendor does in ssv6200_sta_add().
 * WSID 0 and 1 exist in hardware; WSIDs 2..7 are firmware-only and need no
 * register setup, so they are ignored here.
 *
 * Called from sta_add() and again from ->start() after init_mac()'s MAC soft
 * reset cleared ADR_WSID0/1 for the slots that survived a restart.
 */
static void ssv6xxx_ng_sta_wsid_program(struct ssv6xxx_ng_dev *d,
					struct ssv6xxx_ng_sta *priv)
{
	u32 reg_wsid[] = { ADR_WSID0, ADR_WSID1 };
	u32 reg_tid0[] = { ADR_WSID0_TID0_RX_SEQ, ADR_WSID1_TID0_RX_SEQ };
	u32 reg_tid7[] = { ADR_WSID0_TID7_RX_SEQ, ADR_WSID1_TID7_RX_SEQ };
	unsigned int i;
	u32 addr;

	if (priv->hw_wsid < 0 || priv->hw_wsid >= SSV6XXX_NG_NUM_HW_STA)
		return;

	addr = get_unaligned_le32(&priv->addr[0]);
	ssv6xxx_ng_write_reg(d, reg_wsid[priv->hw_wsid] + 4, addr);
	/* 16 bits: ADR_PEER_MAC0_1 holds MAC[47:32] only. */
	addr = get_unaligned_le16(&priv->addr[4]);
	ssv6xxx_ng_write_reg(d, reg_wsid[priv->hw_wsid] + 8, addr);
	ssv6xxx_ng_write_reg(d, reg_wsid[priv->hw_wsid], 1);

	for (i = reg_tid0[priv->hw_wsid]; i <= reg_tid7[priv->hw_wsid]; i += 4)
		ssv6xxx_ng_write_reg(d, i, 0);

	dev_dbg(d->dev, "ssv6xxx_ng: mac: wsid %d programmed for %pM\n",
		priv->hw_wsid, priv->addr);
}

static int ssv6xxx_ng_sta_add(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ssv6xxx_ng_sta *priv = (struct ssv6xxx_ng_sta *)sta->drv_priv;
	unsigned int i;
	int slot = -1;

	memset(priv, 0, sizeof(*priv));
	priv->hw_wsid = -1;
	memcpy(priv->addr, sta->addr, ETH_ALEN);

	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		if (!d->sta[i].valid) {
			slot = i;
			break;
		}
	}

	if (slot < 0) {
		dev_err(d->dev, "ssv6xxx_ng: mac: no free station slot\n");
		return -ENOSPC;
	}

	priv->idx = slot;
	d->sta[slot].idx = slot;
	memcpy(d->sta[slot].addr, sta->addr, ETH_ALEN);
	d->sta[slot].beacon_rssi = 0;
	d->sta[slot].has_hw_decrypt = false;
	d->sta[slot].hw_wsid = slot;

	/*
	 * The A-MPDU queues must exist before the slot becomes reachable from
	 * rx_work, which resolves stations by wsid and by address on another
	 * CPU: `valid` is the publish point, so it is set last.
	 */
	ssv6xxx_ng_ampdu_sta_init(d, &d->sta[slot]);
	d->sta[slot].valid = true;

	ssv6xxx_ng_sta_wsid_program(d, &d->sta[slot]);

	priv->hw_wsid = slot;

	/*
	 * Tell the firmware which side of the security engine this WSID is
	 * on (vendor ssv6200_sta_add, FW_WSID_WATCH_LIST): software until a
	 * key is installed, then sec.c promotes it to hardware.
	 */
	ssv6xxx_ng_sta_sec_add(d, priv);

	dev_dbg(d->dev, "ssv6xxx_ng: mac: station %pM in slot %d (wsid %d)\n",
		sta->addr, slot, priv->hw_wsid);

	return 0;
}

static int ssv6xxx_ng_sta_remove(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ssv6xxx_ng_sta *priv = (struct ssv6xxx_ng_sta *)sta->drv_priv;
	u32 reg_wsid[] = { ADR_WSID0, ADR_WSID1 };
	int slot;

	/*
	 * Resolve the slot instead of trusting priv->idx: sta->drv_priv can be a
	 * struct whose idx was already zeroed (or a stale value) when mac80211
	 * tears a station down from the disassociation path, and a wrong index
	 * hands release_priv() a slot that was never primed.
	 */
	for (slot = 0; slot < SSV_RC_MAX_STA; slot++) {
		if (d->sta[slot].valid &&
		    ether_addr_equal(d->sta[slot].addr, sta->addr))
			break;
	}
	if (slot >= SSV_RC_MAX_STA) {
		dev_dbg(d->dev, "ssv6xxx_ng: mac: station %pM not in a slot\n",
			sta->addr);
		return 0;
	}

	/*
	 * Stop the A-MPDU sessions and complete whatever the TID windows hold,
	 * before the slot disappears.
	 */
	ssv6xxx_ng_ampdu_release_priv(d, &d->sta[slot]);

	if (d->sta[slot].hw_wsid >= 0 &&
	    d->sta[slot].hw_wsid < SSV6XXX_NG_NUM_HW_STA)
		ssv6xxx_ng_write_reg(d, reg_wsid[d->sta[slot].hw_wsid], 0x00);

	/* Only this station could have owned the single hardware BA block. */
	if (d->rx_ba_sta == sta) {
		d->rx_ba_sessions = 0;
		d->rx_ba_sta = NULL;
		ssv6xxx_ng_ampdu_rx_ba_ctrl(d, false);
	}

	/*
	 * Firmware watch list bookkeeping for the security engine; today a
	 * no-op because this driver's station always occupies hardware WSID
	 * 0, for which the register clear above is the whole teardown
	 * (vendor ssv6200_sta_remove).
	 */
	ssv6xxx_ng_sta_sec_remove(d, priv);

	/*
	 * Free the slot, but leave it USABLE: d->sta[] is zeroed memory after
	 * this point, and an all-NULL sk_buff_head is a landmine - rx_work can
	 * still deliver SOC_EVT_RC_MPDU_REPORT for this wsid and skb_dequeue()
	 * would write to offset 0x4. Re-prime the slot instead of memset()ing
	 * it, and keep ->valid false so nothing treats it as a station.
	 */
	ssv6xxx_ng_ampdu_sta_fini(d, &d->sta[slot]);
	d->sta[slot].valid = false;
	d->sta[slot].idx = slot;
	d->sta[slot].hw_wsid = -1;
	d->sta[slot].addr[0] = 0;
	d->sta[slot].beacon_rssi = 0;
	d->sta[slot].has_hw_decrypt = false;

	memset(priv, 0, sizeof(*priv));
	priv->hw_wsid = -1;

	return 0;
}

static u64 ssv6xxx_ng_get_tsf(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif)
{
	/* No usable TSF readout on this part. */
	return 0;
}

/* ------------------------------------------------------------------------ */
/* ieee80211_ops                                                            */
/* ------------------------------------------------------------------------ */

const struct ieee80211_ops ssv6xxx_ng_ops_template = {
	.tx = ssv6xxx_ng_tx,
	.wake_tx_queue = ieee80211_handle_wake_tx_queue,
	.start = ssv6xxx_ng_start,
	.stop = ssv6xxx_ng_stop,
	.add_interface = ssv6xxx_ng_add_interface,
	.remove_interface = ssv6xxx_ng_remove_interface,
	.config = ssv6xxx_ng_config,
	.prepare_multicast = ssv6xxx_ng_prepare_multicast,
	.configure_filter = ssv6xxx_ng_configure_filter,
	.bss_info_changed = ssv6xxx_ng_bss_info_changed,
	.conf_tx = ssv6xxx_ng_conf_tx,
	.sw_scan_start = ssv6xxx_ng_sw_scan_start,
	.sw_scan_complete = ssv6xxx_ng_sw_scan_complete,
	.sta_add = ssv6xxx_ng_sta_add,
	.sta_remove = ssv6xxx_ng_sta_remove,
	.set_key = ssv6xxx_ng_set_key,
	/* Installed unconditionally; the caps gate every action. */
	.ampdu_action = ssv6xxx_ng_ampdu_action,
	.get_tsf = ssv6xxx_ng_get_tsf,
	.get_txpower = ssv6xxx_ng_get_txpower,
	/* Channel contexts: mandatory in this kernel for a non-MLO driver. */
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
};


/* ------------------------------------------------------------------------ */
/* Module                                                                   */
/* ------------------------------------------------------------------------ */

static int __init ssv6xxx_ng_init(void)
{
	int ret;

	/*
	 * The SSV6XXX_NG_TX_RC_* mirrors in util.h feed the tx status rate
	 * chain: a drift from the mac80211 values silently corrupts the
	 * minstrel_ht statistics (see ssv6xxx_ng_rate_hw_to_tx()).
	 */
	BUILD_BUG_ON(SSV6XXX_NG_TX_RC_USE_SHORT_PREAMBLE !=
		     IEEE80211_TX_RC_USE_SHORT_PREAMBLE);
	BUILD_BUG_ON(SSV6XXX_NG_TX_RC_MCS != IEEE80211_TX_RC_MCS);
	BUILD_BUG_ON(SSV6XXX_NG_TX_RC_GREEN_FIELD !=
		     IEEE80211_TX_RC_GREEN_FIELD);
	BUILD_BUG_ON(SSV6XXX_NG_TX_RC_SHORT_GI != IEEE80211_TX_RC_SHORT_GI);

	pr_debug("ssv6xxx_ng: probe: module init\n");

	ret = ssv6xxx_ng_sdio_register();
	if (ret)
		pr_err("ssv6xxx_ng: sdio driver registration failed %d\n", ret);

	return ret;
}

static void __exit ssv6xxx_ng_exit(void)
{
	ssv6xxx_ng_sdio_unregister();
	pr_debug("ssv6xxx_ng: remove: module exit\n");
}

module_init(ssv6xxx_ng_init);
module_exit(ssv6xxx_ng_exit);

MODULE_AUTHOR("ssv6xxx-ng contributors");
MODULE_DESCRIPTION("SSV6051 SDIO WLAN driver (mac80211 soft-MAC, station mode)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("ssv6051-sw.bin");
