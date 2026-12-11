// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - RX data path
 *
 * Frames arrive length-prefixed from the data window. Each one starts with a
 * 16-byte RX descriptor and a 20-byte PHY info block, followed by the 802.11
 * frame and a 4-byte padding copy of the PHY info. HOST_EVENT frames carry
 * firmware events instead of a frame.
 *
 * Three contexts. Stage 1 (rx_work, scheduled from the SDIO interrupt, on the
 * dedicated d->rx_wq) reads the staged frames off the bus
 * into d->rx_pending - SDIO I/O only, no mac80211 call. Stage 2
 * (rx_deliver_work, on the ordered workqueue d->wq) parses and delivers them
 * - software crypto included - with ieee80211_rx_ni() (BH disabled, as
 * mac80211 requires from process context). The stages run on different
 * workqueues precisely so they overlap: the bus reads the next batch while
 * mac80211 processes the previous one, instead of alternating behind it on
 * one workqueue. The ordered workqueue still serialises every mac80211
 * delivery (RX here, TX status via tx_done_work) against each other, as
 * mac80211 requires - which is why the HCI drain, reachable from stage 1
 * through the TX kick, completes its single MPDUs through tx_done_work too
 * and carries no delivery of its own.
 *
 * Source: reference/ssv6xxx/smac/dev.c (_process_rx_q, _proc_data_rx_skb),
 * reference/ssv6xxx/hci/ssv_hci.c (_do_rx).
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/etherdevice.h>
#include <linux/unaligned.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>

#include "ssv6xxx_ng.h"
#include "rx.h"
#include "sec.h"
#include "debugfs.h"

#define SSV6XXX_NG_RSSI_SMOOTHING_SHIFT		5
#define SSV6XXX_NG_RSSI_DECIMAL_POINT_SHIFT	6
#define SSV6XXX_NG_RSSI_MAX			88

/* ------------------------------------------------------------------------ */
/* Signal strength                                                          */
/* ------------------------------------------------------------------------ */

/*
 * Beacon RSSI is smoothed in 6-bit fixed point, exactly like the vendor:
 *   smoothed = (rssi << 6 + (smoothed << 5 - smoothed)) >> 5
 */
static u8 ssv6xxx_ng_smooth_rssi(struct ssv6xxx_ng_sta *sta, u8 rpci)
{
	if (sta->beacon_rssi) {
		sta->beacon_rssi =
			(((u32)rpci << SSV6XXX_NG_RSSI_DECIMAL_POINT_SHIFT) +
			 ((sta->beacon_rssi << SSV6XXX_NG_RSSI_SMOOTHING_SHIFT) -
			  sta->beacon_rssi)) >>
			SSV6XXX_NG_RSSI_SMOOTHING_SHIFT;
		return (u8)(sta->beacon_rssi >>
			    SSV6XXX_NG_RSSI_DECIMAL_POINT_SHIFT);
	}

	sta->beacon_rssi = (u32)rpci << SSV6XXX_NG_RSSI_DECIMAL_POINT_SHIFT;
	return rpci;
}

struct ssv6xxx_ng_sta *ssv6xxx_ng_find_sta(struct ssv6xxx_ng_dev *d,
					  const u8 *addr)
{
	unsigned int i;

	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		struct ssv6xxx_ng_sta *sta = &d->sta[i];

		/* addr is a by-value copy, safe against a concurrent
		 * sta_remove() zeroing it: no pointer into the mac80211
		 * station is dereferenced here. */
		if (sta->valid && ether_addr_equal(sta->addr, addr))
			return sta;
	}

	return NULL;
}

/* ------------------------------------------------------------------------ */
/* HOST_EVENT frames                                                        */
/* ------------------------------------------------------------------------ */

/*
 * Name of every ssv6xxx_soc_event value this enumeration build defines, so a
 * run of `module ssv6xxx_ng +p` shows which events the firmware actually
 * sends. The two shapes follow regs/ssv6200_common.h, where USE_CMD_RESP
 * shifts the first entries.
 *
 * SOC_EVT_NOA is not decoded: regs/ssv6200_common.h:274 puts it inside a
 * CONFIG_P2P_NOA block that this build does not define, so the value does not
 * exist here. Defining it would shift SOC_EVT_USER_END and every later entry by
 * one, i.e. mis-decode and mis-dispatch RESET_HOST/WATCHDOG_TRIGGER, which are
 * handled by value below. A firmware built with CONFIG_P2P_NOA reports NOA as 5,
 * the number SOC_EVT_USER_END has here, so the id alone cannot tell them apart -
 * hence the raw id in the log line and `unknown` rather than a guess.
 */
static const char *ssv6xxx_ng_host_event_name(u32 event)
{
	switch (event) {
#ifdef USE_CMD_RESP
	case SOC_EVT_CMD_RESP:
		return "CMD_RESP";
	case SOC_EVT_SCAN_RESULT:
		return "SCAN_RESULT";
	case SOC_EVT_DEAUTH:
		return "DEAUTH";
#else
	case SOC_EVT_GET_REG_RESP:
		return "GET_REG_RESP";
#endif
	case SOC_EVT_NO_BA:
		return "NO_BA";
	case SOC_EVT_RC_MPDU_REPORT:
		return "RC_MPDU_REPORT";
	case SOC_EVT_RC_AMPDU_REPORT:
		return "RC_AMPDU_REPORT";
	case SOC_EVT_LOG:
		return "LOG";
	case SOC_EVT_USER_END:
		return "USER_END";
	case SOC_EVT_SDIO_TEST_COMMAND:
		return "SDIO_TEST_COMMAND";
	case SOC_EVT_RESET_HOST:
		return "RESET_HOST";
	case SOC_EVT_SDIO_TXTPUT_RESULT:
		return "SDIO_TXTPUT_RESULT";
	case SOC_EVT_WATCHDOG_TRIGGER:
		return "WATCHDOG_TRIGGER";
	default:
		return "unknown";
	}
}

void ssv6xxx_ng_rx_event(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	struct cfg_host_event *evt = (struct cfg_host_event *)skb->data;

	/* Never parse a truncated event header. */
	if (skb->len < sizeof(*evt)) {
		dev_dbg(d->dev, "ssv6xxx_ng: rx: short event (%u bytes)\n",
			skb->len);
		dev_kfree_skb_any(skb);
		return;
	}

	/*
	 * One line per event, whatever it is: the only way to find out which
	 * events this firmware sends at all, including the ones no branch
	 * below handles (they land in `default` and report "unknown"). Events
	 * are sparse - keepalives, NO_BA, the two RC reports - so this does
	 * not flood the ring even with the module's dynamic debug on.
	 */
	dev_dbg(d->dev, "ssv6xxx_ng: rx: host event %u (%s) seq %u len %u\n",
		evt->h_event, ssv6xxx_ng_host_event_name(evt->h_event),
		evt->evt_seq_no, skb->len);

	switch (evt->h_event) {
	case SOC_EVT_WATCHDOG_TRIGGER:
		/*
		 * The firmware's keepalive. The host-side watchdog is not ported (see
		 * todo.md): this firmware does not answer HOST_CMD_WATCHDOG_START,
		 * so nothing would ever consume the flag.
		 */
		dev_kfree_skb_any(skb);
		break;
	case SOC_EVT_RESET_HOST:
		dev_dbg(d->dev, "ssv6xxx_ng: reset: firmware asked for a "
			"restart\n");
		dev_kfree_skb_any(skb);
		ieee80211_restart_hw(d->hw);
		break;
	case SOC_EVT_NO_BA:
		/* Consumes the skb itself. */
		ssv6xxx_ng_ampdu_no_ba_handler(d, skb);
		break;
	case SOC_EVT_RC_MPDU_REPORT:
		/* Consumes the skb itself. */
		ssv6xxx_ng_rc_mpdu_report(d, skb);
		break;
	case SOC_EVT_RC_AMPDU_REPORT:
		/*
		 * The BA path already reported the per-MPDU outcomes; the vendor
		 * feeds its own PID controller with this event, which is not
		 * ported (see todo.md).
		 */
		dev_kfree_skb_any(skb);
		break;
	case SOC_EVT_SDIO_TXTPUT_RESULT:
	case SOC_EVT_SDIO_TEST_COMMAND:
		dev_kfree_skb_any(skb);
		break;
	default:
		/* Logged above as "unknown": no branch handles it. */
		dev_kfree_skb_any(skb);
		break;
	}
}

/* ------------------------------------------------------------------------ */
/* Data frames                                                              */
/* ------------------------------------------------------------------------ */

/*
 * Hardware-decryption diagnostics.
 *
 * A frame marked RX_FLAG_DECRYPTED makes mac80211 skip its own decryption *and*
 * ieee80211_drop_unencrypted()'s accounting, so a frame the engine did not
 * touch would reach the stack as ciphertext with nothing recording it. The
 * gate in ssv6xxx_ng_rx_data() now asks the descriptor first; this classifies
 * the payload anyway, because the two must agree: rx_hw_dec_opaque > 0 means a
 * frame was reported decrypted while still carrying its IV/MIC, i.e. the
 * descriptor signal is not sufficient and the marking needs another source.
 * The descriptor fields are logged beside it for the same reason.
 *
 * The detail lines are bounded to the first frames after ifup (enough to
 * characterise the signature) and then only the suspicious ones, rate-limited:
 * dmesg must stay readable.
 */
#define SSV6XXX_NG_SEC_DIAG_FRAMES	16

static const char *ssv6xxx_ng_sec_payload_name(enum ssv6xxx_ng_sec_payload kind)
{
	switch (kind) {
	case SSV6XXX_NG_SEC_PAYLOAD_SNAP:
		return "snap";
	case SSV6XXX_NG_SEC_PAYLOAD_AMSDU:
		return "amsdu";
	case SSV6XXX_NG_SEC_PAYLOAD_OPAQUE:
		return "opaque";
	case SSV6XXX_NG_SEC_PAYLOAD_SHORT:
	default:
		return "short";
	}
}

static void ssv6xxx_ng_rx_sec_diag(struct ssv6xxx_ng_dev *d,
				   struct sk_buff *skb,
				   struct ieee80211_hdr *hdr,
				   u16 fc,
				   const struct ssv6200_rx_desc *rxdesc,
				   bool group)
{
	struct ssv6xxx_ng_stats *s = &d->stats;
	unsigned int hdrlen = ieee80211_hdrlen(hdr->frame_control);
	enum ssv6xxx_ng_sec_payload kind;
	const u8 *payload = NULL;
	u32 avail = 0;
	bool amsdu = false;

	/*
	 * A-MSDU present is bit 7 of the QoS control field, little-endian: the
	 * first byte ieee80211_get_qos_ctl() points at.
	 */
	if (ieee80211_is_data_qos(fc))
		amsdu = !!(ieee80211_get_qos_ctl(hdr)[0] &
			   (IEEE80211_QOS_CTL_A_MSDU_PRESENT & 0xff));

	if (skb->len > SSV6XXX_RX_DESC_LEN + hdrlen) {
		payload = skb->data + SSV6XXX_RX_DESC_LEN + hdrlen;
		avail = skb->len - SSV6XXX_RX_DESC_LEN - hdrlen;
	}

	kind = ssv6xxx_ng_sec_payload_kind(payload, avail, amsdu);

	atomic64_inc(&s->rx_hw_dec);
	if (group) {
		atomic64_inc(&s->rx_hw_dec_group);
		if (kind == SSV6XXX_NG_SEC_PAYLOAD_SNAP)
			atomic64_inc(&s->rx_hw_dec_group_snap);
	}
	switch (kind) {
	case SSV6XXX_NG_SEC_PAYLOAD_SNAP:
		atomic64_inc(&s->rx_hw_dec_snap);
		break;
	case SSV6XXX_NG_SEC_PAYLOAD_AMSDU:
		atomic64_inc(&s->rx_hw_dec_amsdu);
		break;
	case SSV6XXX_NG_SEC_PAYLOAD_SHORT:
		atomic64_inc(&s->rx_hw_dec_short);
		break;
	default:
		atomic64_inc(&s->rx_hw_dec_opaque);
		break;
	}

	if (atomic64_read(&s->rx_hw_dec) <= SSV6XXX_NG_SEC_DIAG_FRAMES)
		dev_dbg(d->dev, "ssv6xxx_ng: sec: rx wsid %u group %u payload %s "
			"RxResult 0x%02x desc_len %u hdr_offset %u hdr_len %u "
			"skb_len %u hdrlen %u avail %u unicast %u\n",
			(unsigned int)rxdesc->wsid, group,
			ssv6xxx_ng_sec_payload_name(kind),
			(unsigned int)rxdesc->RxResult, (unsigned int)rxdesc->len,
			(unsigned int)rxdesc->hdr_offset,
			(unsigned int)rxdesc->hdr_len, skb->len, hdrlen, avail,
			(unsigned int)rxdesc->unicast);
	else if (kind == SSV6XXX_NG_SEC_PAYLOAD_OPAQUE)
		dev_dbg_ratelimited(d->dev,
			"ssv6xxx_ng: sec: rx wsid %u opaque payload while marked "
			"decrypted (RxResult 0x%02x, skb_len %u)\n",
			(unsigned int)rxdesc->wsid,
			(unsigned int)rxdesc->RxResult, skb->len);
}

static void ssv6xxx_ng_rx_data(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	struct ssv6200_rx_desc *rxdesc = ssv6xxx_ng_rx_desc(skb);
	struct ssv6200_rxphy_info *rxphy =
		(struct ssv6200_rxphy_info *)(skb->data +
					      sizeof(struct ssv6200_rx_desc));
	struct ssv6200_rxphy_info_padding *rxpad;
	struct ieee80211_rx_status *rxs;
	struct ieee80211_hdr *hdr;
	struct ssv6xxx_ng_sta *sta = NULL;
	u16 fc;
	u8 rate_idx = 0;
	u32 flags = 0;
	u8 rpci;

	/*
	 * Shortest parseable frame: the descriptor plus the PHY info block
	 * (36 bytes) - rxphy below is read at offset 16 for 20 bytes and the
	 * padding at skb->len - 4, so anything shorter would read past
	 * skb->len (real frames are >= 56 bytes: descriptor + PHY info + a
	 * 10-byte control MPDU + FCS; a bare ACK never reaches the host).
	 * Drop instead of parsing bytes past skb->len.
	 */
	if (skb->len < SSV6XXX_RX_DESC_LEN +
		       sizeof(struct ssv6200_rxphy_info)) {
		dev_dbg(d->dev, "ssv6xxx_ng: rx: short frame (%u bytes)\n",
			skb->len);
		goto drop;
	}

	rxpad = (struct ssv6200_rxphy_info_padding *)
		(skb->data + skb->len -
		 sizeof(struct ssv6200_rxphy_info_padding));

	hdr = (struct ieee80211_hdr *)(skb->data + SSV6XXX_RX_DESC_LEN);
	fc = le16_to_cpu(hdr->frame_control);

	rxs = IEEE80211_SKB_RXCB(skb);
	memset(rxs, 0, sizeof(*rxs));

	ssv6xxx_ng_rate_hw_to_mac(rxdesc->rate_idx, &rate_idx, &flags);

	/* The firmware stamps at offset 28; honour it only when it is there. */
	if (skb->len >= 32)
		rxs->mactime = get_unaligned_le32(skb->data + 28);
	else
		rxs->mactime = 0;
	rxs->flag = RX_FLAG_MACTIME_START;
	if (flags & SSV6XXX_NG_RX_HT) {
		rxs->encoding = RX_ENC_HT;
		if (flags & SSV6XXX_NG_RX_SHORT_GI)
			rxs->enc_flags |= RX_ENC_FLAG_SHORT_GI;
	} else {
		rxs->encoding = RX_ENC_LEGACY;
		if (flags & SSV6XXX_NG_RX_SHORT_PRE)
			rxs->enc_flags |= RX_ENC_FLAG_SHORTPRE;
	}
	rxs->rate_idx = rate_idx;

	if (d->cur_channel) {
		rxs->band = d->cur_channel->band;
		rxs->freq = d->cur_channel->center_freq;
	} else {
		rxs->band = NL80211_BAND_2GHZ;
		rxs->freq = 2412;
	}
	rxs->antenna = 1;
	/*
	 * Vendor parity: the firmware flags an A-MPDU subframe, whose per-MPDU
	 * signal is not meaningful.
	 */
	if (rxphy->aggregate)
		rxs->flag |= RX_FLAG_NO_SIGNAL_VAL;

	/*
	 * Which PHY info copy to trust follows the vendor: rates below the
	 * OFDM range use the trailing padding copy (when its RSVD field is
	 * clear), the rest the rxphy_info block (when its service field is
	 * clear). Neither set: fall back to the smoothed beacon value.
	 *
	 * Both RPCI values are magnitudes and are clamped before negation: as
	 * `-(s8)rpci` a garbage value >= 128 (neither validity test is more
	 * than a heuristic) turned into a *positive* dBm, which cfg80211 reads
	 * as "better than 0 dBm". The vendor's `-rxphypad->rpci` gets this
	 * right only by integer promotion, and clamps beacons alone.
	 */
	sta = ssv6xxx_ng_find_sta(d, hdr->addr2);

	if (rxdesc->rate_idx < SSV6XXX_NG_RATE_OFDM_FIRST &&
	    rxpad->RSVD == 0) {
		rpci = rxpad->rpci;
		if ((ieee80211_is_beacon(fc) ||
		     ieee80211_is_probe_resp(fc)) && sta)
			rpci = ssv6xxx_ng_smooth_rssi(sta, rpci);
		/* The clamp is the min_t(): nothing to pre-clamp. */
		rxs->signal = -min_t(u8, rpci, SSV6XXX_NG_RSSI_MAX);
	} else if (rxdesc->rate_idx >= SSV6XXX_NG_RATE_OFDM_FIRST &&
		   rxphy->service == 0) {
		rpci = rxphy->rpci;
		if ((ieee80211_is_beacon(fc) ||
		     ieee80211_is_probe_resp(fc)) && sta)
			rpci = ssv6xxx_ng_smooth_rssi(sta, rpci);
		/* The clamp is the min_t(): nothing to pre-clamp. */
		rxs->signal = -min_t(u8, rpci, SSV6XXX_NG_RSSI_MAX);
	} else if (sta && sta->beacon_rssi) {
		/* Already 6-bit fixed point in 0..88. */
		rxs->signal = -(int)(sta->beacon_rssi >>
				     SSV6XXX_NG_RSSI_DECIMAL_POINT_SHIFT);
	} else {
		rxs->signal = -95;
	}

	/*
	 * The descriptor and the PHY info are parsed above, before the
	 * descriptor is pulled: the firmware appends the A-MPDU notification
	 * block to block-ack frames and it lives *inside* skb->len, so trimming
	 * first would hide it.
	 *
	 * A BA response is consumed here - the hardware already used it to
	 * acknowledge the aggregate - while a BAR is parsed for its window and
	 * then handed to mac80211 so it can release its reorder buffer (the
	 * vendor swallows both; see spec.md section 7).
	 */
	if (ieee80211_is_ctl(fc))
		/*
		 * Rate-limited: under a stalled link the AP spams BARs
		 * (dozens per ms observed on hardware, 2025-06) and the
		 * unrated version flooded the dmesg ring buffer, destroying
		 * the log history that the stall diagnosis needs.
		 */
		dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: rx: control frame stype "
			"0x%02x (%u bytes) from %pM\n", fc & 0x00f0, skb->len,
			hdr->addr2);

	if (ieee80211_is_back(fc)) {
		dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: rx: block ack response\n");
		ssv6xxx_ng_ampdu_ba_handler(d, skb);
		return;
	}

	if (ieee80211_is_back_req(fc)) {
		dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: rx: block ack request\n");
		ssv6xxx_ng_ampdu_bar_handler(d, skb);
	}

	/*
	 * Hardware decryption (sec.c): the security engine either ran for this
	 * frame or it did not, and the descriptor says which
	 * (ssv6xxx_ng_rx_desc_decrypted(), signature measured 2026-12). When it
	 * did, the firmware delivers the frame with the IV and the MIC
	 * stripped: clear the protected bit and tell mac80211, which then skips
	 * its own decryption (vendor _proc_data_rx_skb, smac/dev.c:5058-5113).
	 *
	 * The key bookkeeping alone is not enough. It says "this station's
	 * frames are hardware-decrypted", not "this frame was": frames that
	 * arrive unbound (wsid 15) come up with the IV and MIC intact, and
	 * claiming otherwise delivers ciphertext to the stack with mac80211's
	 * decryption *and* its drop accounting skipped. Those keep the
	 * protected bit and go to software crypto - the same path hw_decrypt=0
	 * takes, which is the configuration validated on the networks where the
	 * engine misbehaves.
	 *
	 * No frame is dropped here. A protected frame whose addr2 has no
	 * station used to be dropped (vendor parity, rx_drop_no_sta); with
	 * hw_decrypt=1 that silently removed traffic hw_decrypt=0 delivers, and
	 * multicast addresses were the visible case because only broadcast was
	 * routed to the group-key path. mac80211 now decides, with its own
	 * counters, what to do with a frame nobody owns.
	 */
	if (ssv6xxx_ng_hw_decrypt_enabled(d) &&
	    (ieee80211_is_data(fc) || ieee80211_is_data_qos(fc)) &&
	    ieee80211_has_protected(fc)) {
		bool group = is_multicast_ether_addr(hdr->addr1);
		bool hw_owns;

		if (group) {
			struct ssv6xxx_ng_vif *vif_priv = d->vif ?
				(struct ssv6xxx_ng_vif *)d->vif->drv_priv : NULL;

			hw_owns = vif_priv && vif_priv->has_hw_decrypt;
		} else if (!sta) {
			/* Already looked up for the RSSI smoothing above. */
			atomic64_inc(&d->stats.rx_no_sta);
			hw_owns = false;
		} else {
			hw_owns = sta->has_hw_decrypt;
		}

		if (hw_owns && ssv6xxx_ng_rx_desc_decrypted(rxdesc)) {
			ssv6xxx_ng_rx_sec_diag(d, skb, hdr, fc, rxdesc, group);
			hdr->frame_control &=
				~cpu_to_le16(IEEE80211_FCTL_PROTECTED);
			rxs->flag |= RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED;
		} else if (hw_owns) {
			/*
			 * The engine held the key and the descriptor says it did
			 * not run: the frame keeps its IV/MIC and goes to software
			 * crypto. On a link where the engine never runs this is
			 * every frame, so leave a bounded trace of why
			 * (wsid/RxResult) instead of only counting it.
			 */
			/*
			 * Frames relayed by a third party can never be bound to a
			 * hardware WSID (only the AP's two exist), so their gating
			 * is inherent; a frame the station sent being gated is the
			 * bug this pair of counters exists to find (spec.md §5.8).
			 */
			if (ether_addr_equal(hdr->addr2, d->bssid))
				atomic64_inc(&d->stats.rx_hw_dec_gated_sta);
			else
				atomic64_inc(&d->stats.rx_hw_dec_gated_other);

			if (atomic64_inc_return(&d->stats.rx_hw_dec_gated) <=
			    SSV6XXX_NG_SEC_DIAG_FRAMES)
				dev_dbg(d->dev,
					"ssv6xxx_ng: sec: rx gated wsid %u group %u "
					"RxResult 0x%02x skb_len %u addr1 %pM addr2 %pM "
					"(engine had the key, descriptor says it did "
					"not run)\n",
					(unsigned int)rxdesc->wsid, group,
					(unsigned int)rxdesc->RxResult, skb->len,
					hdr->addr1, hdr->addr2);
		} else {
			atomic64_inc(&d->stats.rx_prot_sw);
		}
	}

	/*
	 * No software decryption here beyond mac80211: any remaining protected
	 * frames are passed up as they are and mac80211's software crypto does
	 * the work.
	 */
	skb_pull(skb, SSV6XXX_RX_DESC_LEN);
	if (skb->len < d->sh.rx_pinfo_pad)
		goto drop;
	skb_trim(skb, skb->len - d->sh.rx_pinfo_pad);

	/*
	 * The mac80211 beacon monitor resets only on delivered beacons and
	 * probe responses, so log every one that reaches ieee80211_rx_ni():
	 * absence of this line during a BEACON_LOSS window means the frame
	 * never got here, not that mac80211 dropped it.
	 */
	if (ieee80211_is_beacon(fc) || ieee80211_is_probe_resp(fc))
		dev_dbg(d->dev, "ssv6xxx_ng: rx: %s from %pM len %u signal %d\n",
			ieee80211_is_beacon(fc) ? "beacon" : "probe resp",
			hdr->addr2, skb->len, rxs->signal);

	ieee80211_rx_ni(d->hw, skb);
	return;

drop:
	dev_kfree_skb_any(skb);
}

/* ------------------------------------------------------------------------ */
/* RX scatter: removed (measured verdict, see todo.md)                       */
/* ------------------------------------------------------------------------ */

/*
 * The RX scatter experiment (reading several staged frames in one CMD53 via
 * a raw mmc_request scatterlist, vendor hwif/sdio/sdio.c rw_scatter()) was
 * implemented and probed on hardware, and killed by the measurement: the
 * card streams consecutive frames into the over-read when it has them
 * (1.30 frames per group observed), but when its staging FIFO runs dry it
 * answers with stale idle tokens and sometimes underruns - a data CRC error
 * (-EILSEQ) - after which the SDIO slave controller wedges and every
 * subsequent access, CMD52 CCCR included, times out (-ETIMEDOUT) until a
 * power cycle. The over-read the mechanism is built on is therefore unsafe
 * on this firmware, quite apart from costing ~3.3x the useful bytes to save
 * ~22% of the CMD53s. The full verdict and the log evidence are in todo.md;
 * the code is in the git history.
 */

/* ------------------------------------------------------------------------ */
/* Drain                                                                    */
/* ------------------------------------------------------------------------ */

/*
 * Stage 1 — drain the card. The staged frame's length is peeked from
 * CARD_PKT_LEN first, then the frame is read straight off the bus into a
 * freshly allocated skb — the only copy is the SDIO transfer itself — and
 * nothing else happens: parsing, software crypto and the delivery to
 * mac80211 happen in the second work item (rx_deliver_work). The two stages
 * sit on different workqueues (d->rx_wq and the ordered d->wq) so the SDIO
 * bus keeps reading while mac80211 delivers the previous batch; the card
 * stages new frames in between. When the delivery falls behind, the pending
 * cap below stops the reads instead of letting d->rx_pending grow without
 * bound.
 *
 * The drain is gated on REG_INT_STATUS(INT_RX), read together with the staged
 * length in one snapshot (ssv6xxx_ng_rx_peek_status()), at
 * entry and re-read after every frame. CARD_PKT_LEN alone is NOT enough: measured on hardware, a
 * CMD53 issued while the frame is only mid-staging (e.g. the firmware is
 * retuning during a scan channel change) times out (-ETIMEDOUT) and leaves
 * CARD_PKT_LEN stuck at the staged length forever — every subsequent read
 * fails, the doorbell cannot revive the card and the next firmware download
 * fails too. The announcement is the firmware's "this frame is ready", not
 * a hint. The batch limit bounds the loop; when it is exhausted the next ISR
 * re-kick continues.
 */
/*
 * One gate+length snapshot, shared by every consume path of the drain loop.
 * Returns false (after recording a gap, if anything is staged) when the
 * caller must leave the loop: the snapshot failed or INT_RX is clear - a
 * read without the gate is what wedges the card.
 */
static bool ssv6xxx_ng_rx_next_snapshot(struct ssv6xxx_ng_dev *d, u8 *status,
					u16 *staged)
{
	int ret = ssv6xxx_ng_rx_peek_status(d, status, staged);

	if (ret || !(*status & SSV6XXX_NG_INT_RX))
		return false;

	return true;
}

/* Queue stage 1 and remember when, to measure how long it waits for the wq. */
void ssv6xxx_ng_rx_queue(struct ssv6xxx_ng_dev *d)
{
	/*
	 * Stamp before queueing: queue_work() returns with the work possibly
	 * already running on another CPU, which would then read the previous
	 * stamp (0 after probe) and record the time since boot as its
	 * latency - a sample the monotonic maximum in rx_work() never forgets.
	 */
	atomic64_set(&d->rx_queued_ns, ktime_get_ns());
	queue_work(d->rx_wq, &d->rx_work);
}

void ssv6xxx_ng_rx_work(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(work, struct ssv6xxx_ng_dev,
						rx_work);
	ktime_t start = ktime_get();
	s64 lat = ktime_get_ns() - atomic64_read(&d->rx_queued_ns);
	s64 max;
	u8 status = 0;
	u16 staged = 0;
	int i, ret;
	unsigned int queued_frames = 0;

	SSV6XXX_NG_STAT_INC(d, rx_wq_lat_n);
	SSV6XXX_NG_STAT_ADD(d, rx_wq_lat_ns, lat);
	if (lat > 5 * NSEC_PER_MSEC)
		SSV6XXX_NG_STAT_INC(d, rx_wq_lat_gt5ms);
	max = atomic64_read(&d->stats.rx_wq_lat_max_ns);
	while (lat > max &&
	       !atomic64_try_cmpxchg(&d->stats.rx_wq_lat_max_ns, &max, lat))
		;

	if (!d->started)
		return;

	mutex_lock(&d->rx_mutex);

	/*
	 * Only drain frames the firmware has announced as ready: the gate and
	 * the staged length come from one register read
	 * (ssv6xxx_ng_rx_peek_status(), spec.md §5.1).
	 */
	ret = ssv6xxx_ng_rx_peek_status(d, &status, &staged);
	if (ret || !(status & SSV6XXX_NG_INT_RX)) {
		/*
		 * Nothing announced as ready: a frame can still be staged
		 * without the assert (the firmware's own doze, spec.md), and
		 * the next DAT1 assert - or the next frame the firmware
		 * stages - re-enters this work through the ISR.
		 */
		mutex_unlock(&d->rx_mutex);
		return;
	}

	/*
	 * One host claim for the whole batch (perf-plan.md item 4a): the
	 * per-frame claim/release pairs (3 per frame before) were mutex
	 * round trips and, under bidir, handoffs with the TX drain, which
	 * holds the host for its whole round (hci.c). The hold is bounded by
	 * the batch (32 frames) - the same trade the TX drain made. The
	 * nested claims in the callees are counter bumps only. skb
	 * allocations inside the hold are GFP_ATOMIC: a GFP_KERNEL reclaim
	 * could recurse into the same mmc host (rootfs on the same
	 * controller) and self-deadlock on the claim.
	 */
	sdio_claim_host(d->func);

	for (i = 0; i < SSV6XXX_NG_RX_BATCH; i++) {
		struct ssv6200_rx_desc *rxdesc;
		struct sk_buff *skb;
		unsigned int readsize;

		/*
		 * Stage 2 runs concurrently on the ordered workqueue; when it
		 * cannot keep up, stop reading here. The frames stay staged
		 * on the card (whose staging buffer absorbs the burst) and
		 * the next ISR kick re-enters the drain once delivery
		 * has caught up - without this cap d->rx_pending would grow
		 * without bound.
		 */
		if (skb_queue_len(&d->rx_pending) >= SSV6XXX_NG_RX_PENDING_MAX)
			break;

		/*
		 * staged comes from the last status snapshot (entry or the
		 * tail of the previous iteration): gate and next length are
		 * one logical step, taken together.
		 */
		if (!staged) {
			/*
			 * One line per drain pass, and passes are kicked by
			 * the ISR back to back while frames arrive: each is a
			 * printk, i.e. ring buffer plus console printer, on
			 * the workqueue that also reads the bus. Ratelimited
			 * so an empty pass costs a jiffies compare: the first
			 * pass of a burst still shows the gate cleared, and
			 * isr_rx/rx_frames account for the rest.
			 */
			dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: rx: nothing "
					    "pending (%d, %u)\n", ret, staged);
			break;
		}
		/*
		 * Pure computation on the block size fixed at probe. Kept
		 * unsigned int on purpose: sdio_align_size() can return 65536
		 * for a staged length near 64 KiB, and a u16 would truncate it
		 * to 0 - a transfer that consumes nothing wedges the RX path.
		 */
		readsize = sdio_align_size(d->func, staged);

		if (readsize > SSV6XXX_NG_MAX_FRAME_SIZE) {
			/*
			 * Larger than the RX buffer: never parseable, but the
			 * card keeps the frame staged until read in full.
			 * Consume it into a scratch buffer and stop the batch;
			 * the next ISR kick drains the frames behind it. With the
			 * host claimed for the whole batch, release it around the
			 * scratch allocation (rare, pathological path).
			 */
			sdio_release_host(d->func);
			ret = ssv6xxx_ng_bus_read_discard(d, readsize);
			sdio_claim_host(d->func);
			if (!ret)
				dev_err_ratelimited(d->dev,
					"ssv6xxx_ng: rx: discarded an oversized "
					"staged frame (%u bytes)\n", staged);
			break;
		}

		if (staged < sizeof(struct ssv6200_rx_desc)) {
			dev_dbg(d->dev, "ssv6xxx_ng: rx: short descriptor "
				"(%u bytes)\n", staged);
			/* Consume it (d->rx_buf is large enough here). */
			if (ssv6xxx_ng_bus_read_frame(d, d->rx_buf, readsize))
				break;
			/*
			 * Consumed: the next read needs a fresh gate+length
			 * snapshot. Falling through to the loop-end peek (like
			 * every other consume path) is mandatory - continuing on
			 * the stale snapshot would read without the INT_RX gate,
			 * the read class that wedges the card.
			 */
			if (!ssv6xxx_ng_rx_next_snapshot(d, &status, &staged))
				break;
			continue;
		}

		/*
		 * The frame is read straight into the skb's data area: the SDIO
		 * transfer is the only copy. The allocation happens before the
		 * read (the frame is still staged at that point), so on failure
		 * it must be consumed anyway or it would wedge the queue.
		 * Unknown descriptor types are dropped after the read: splitting
		 * the allocation on c_type would need a partial SDIO read, whose
		 * consume semantics the firmware does not define. GFP_ATOMIC:
		 * the host is claimed for the whole batch (see above), and a
		 * GFP_KERNEL reclaim could recurse into the same mmc host
		 * (rootfs on the same controller) and self-deadlock on the
		 * claim - a dropped frame is the acceptable loss here.
		 */
		skb = __dev_alloc_skb(readsize, GFP_ATOMIC);
		if (!skb) {
			dev_err_ratelimited(d->dev, "ssv6xxx_ng: rx: "
				"no memory for a %u byte frame\n", staged);
			/*
			 * The frame is still staged here — consume it anyway or it
			 * wedges the queue (readsize is bounded by the RX buffer).
			 * Same rule as the short-descriptor path: a fresh snapshot
			 * before the next read, never the stale one.
			 */
			if (ssv6xxx_ng_bus_read_frame(d, d->rx_buf, readsize))
				break;
			if (!ssv6xxx_ng_rx_next_snapshot(d, &status, &staged))
				break;
			continue;
		}

		ret = ssv6xxx_ng_bus_read_frame(d, skb_put(skb, readsize),
						readsize);
		if (ret) {
			dev_kfree_skb_any(skb);
			break;
		}
		skb_trim(skb, staged);

		/*
		 * HOST_EVENT frames carry firmware events; M0/M2_RXEVENT carry
		 * received frames (M0 after a firmware flush). Anything else in
		 * this queue is not ours to deliver.
		 */
		rxdesc = (struct ssv6200_rx_desc *)skb->data;
		if (rxdesc->c_type != HOST_EVENT &&
		    rxdesc->c_type != M2_RXEVENT &&
		    rxdesc->c_type != M0_RXEVENT) {
			dev_dbg(d->dev, "ssv6xxx_ng: rx: drop descriptor type "
				"%u\n", rxdesc->c_type);
			dev_kfree_skb_any(skb);
		} else {
			skb_queue_tail(&d->rx_pending, skb);
			queued_frames++;
		}

		/* Snapshot the status and the next staged length: the firmware
		 * updates both per frame, and a mid-staging read (status gone
		 * stale, e.g. scan retune) wedges the card. The gate stays on
		 * INT_STATUS from the same snapshot that provides the next
		 * length. On the gap (INT_RX clear) stop -- the assert that
		 * lands re-enters the drain via the ISR. */
		if (!ssv6xxx_ng_rx_next_snapshot(d, &status, &staged))
			break;
	}

	sdio_release_host(d->func);

	mutex_unlock(&d->rx_mutex);

	/*
	 * Stage 2 delivers on the ordered workqueue. The TX path is fully
	 * decoupled: its drain is kicked by hci_enqueue() itself and by the
	 * SDIO ISR on a RESOURCE_LOW assert, never from the RX path.
	 */
	/*
	 * Stage 2 only has something to do when this pass actually read
	 * frames; a pass that exited on a gap or the pending cap with an
	 * empty list must not spend a work item on the ordered queue.
	 *
	 * rx_frames is added once per batch, not once per frame: the counter is
	 * an atomic64_t, i.e. a hashed spinlock with IRQs off on this target.
	 */
	if (queued_frames) {
		SSV6XXX_NG_STAT_ADD(d, rx_frames, queued_frames);
		queue_work(d->wq, &d->rx_deliver_work);
	}
	SSV6XXX_NG_STAT_ADD(d, rx_work_ns, ktime_to_ns(ktime_sub(ktime_get(), start)));
}

/*
 * Stage 2 — parse and deliver. Dispatches by descriptor type: firmware
 * events, the A-MPDU BA/BAR handlers and the data path with its software
 * crypto and ieee80211_rx_ni(). Runs on the ordered workqueue, so the
 * delivery can never overlap the TX-status completion or the ampdu_work -
 * while the bus reads the next batch on d->rx_wq.
 */
void ssv6xxx_ng_rx_deliver_work(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(work, struct ssv6xxx_ng_dev,
						rx_deliver_work);
	ktime_t start = ktime_get();
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&d->rx_pending))) {
		struct ssv6200_rx_desc *rxdesc =
			(struct ssv6200_rx_desc *)skb->data;

		if (rxdesc->c_type == HOST_EVENT)
			ssv6xxx_ng_rx_event(d, skb);
		else if (rxdesc->c_type == M2_RXEVENT ||
			 rxdesc->c_type == M0_RXEVENT)
			ssv6xxx_ng_rx_data(d, skb);
		else {
			dev_dbg(d->dev, "ssv6xxx_ng: rx: drop descriptor type "
				"%u\n", rxdesc->c_type);
			dev_kfree_skb_any(skb);
		}
	}

	/* Aggregates/retries enqueued during delivery kick their own drain
	 * (hci_enqueue() -> hci_kick_work), queued behind this item. */
	SSV6XXX_NG_STAT_ADD(d, rx_deliver_ns, ktime_to_ns(ktime_sub(ktime_get(), start)));
}

int ssv6xxx_ng_rx_alloc(struct ssv6xxx_ng_dev *d)
{
	INIT_WORK(&d->rx_work, ssv6xxx_ng_rx_work);
	INIT_WORK(&d->rx_deliver_work, ssv6xxx_ng_rx_deliver_work);
	skb_queue_head_init(&d->rx_pending);

	return 0;
}

void ssv6xxx_ng_rx_free(struct ssv6xxx_ng_dev *d)
{
	struct sk_buff *skb;

	cancel_work_sync(&d->rx_work);
	cancel_work_sync(&d->rx_deliver_work);

	/* Frames read but never delivered (device going away). */
	while ((skb = skb_dequeue(&d->rx_pending)))
		dev_kfree_skb_any(skb);
}
