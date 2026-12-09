// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - TX data path
 *
 * mac80211 .tx runs in atomic context, so it only parks the frame on a
 * per-driver pending list and schedules the work that fills in the hardware
 * descriptor, applies flow control and hands the frame to the HCI.
 *
 * Rate mapping: the vendor driver smuggles the hardware rate index through
 * rates[2].count / rates[3].count (its own rate-control algorithm). This
 * driver uses minstrel_ht, so rates[0].idx plus the RC flags are translated to
 * the firmware index directly in ssv6xxx_ng_tx_update_desc().
 *
 * Source: reference/ssv6xxx/smac/dev.c (ssv6xxx_update_txinfo, _ssv6xxx_tx,
 * ssv6200_tx, _process_tx_done, ssv6200_tx_flow_control).
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/etherdevice.h>
#include <linux/skbuff.h>

#include "ssv6xxx_ng.h"
#include "debugfs.h"
#include "tx.h"

/* ------------------------------------------------------------------------ */
/* Frame timing                                                             */
/* ------------------------------------------------------------------------ */

/*
 * Two rate descriptions are needed: the mac80211 one the frame was queued with
 * (single MPDU path) and the firmware one carried by rc_params[] (aggregates,
 * where every retry slot has its own drate/crate). Both end up in the same
 * duration arithmetic of util.c, so the two paths cannot drift apart.
 */
static void ssv6xxx_ng_dur_from_mac(struct ieee80211_tx_info *info,
				    bool unicast, struct ssv6xxx_ng_dur_rate *out)
{
	struct ieee80211_tx_rate *drate = &info->control.rates[0];
	bool is_ht = !!(drate->flags & IEEE80211_TX_RC_MCS);
	bool short_pre = false;
	u8 c_hw;

	memset(out, 0, sizeof(*out));
	memset(&out[1], 0, sizeof(out[1]));

	if (info->control.short_preamble ||
	    (drate->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE))
		short_pre = true;

	out->is_ht = is_ht;
	out->idx = (u8)drate->idx;
	out->sgi = !!(drate->flags & IEEE80211_TX_RC_SHORT_GI);
	out->ht40 = !!(drate->flags & IEEE80211_TX_RC_40_MHZ_WIDTH);
	out->greenfield = !!(drate->flags & IEEE80211_TX_RC_GREEN_FIELD);
	out->short_pre = short_pre;
	out->cck = !is_ht && drate->idx <= SSV6XXX_NG_RATE_CCK_LAST;
	out->kbps = ssv6xxx_ng_rate_kbps(is_ht, out->idx, out->sgi);

	c_hw = ssv6xxx_ng_tx_control_rate_hw(info);
	out[1].is_ht = false;
	out[1].idx = c_hw;
	out[1].cck = ssv6xxx_ng_fw_rate_cck(c_hw);
	out[1].kbps = ssv6xxx_ng_fw_rate_kbps(c_hw);
	out[1].short_pre = short_pre;

	(void)unicast;
}

/*
 * Build the control rate from rc_params[] instead of mac80211: the aggregate
 * carries the firmware rate indices, not rates[1].
 */
static void ssv6xxx_ng_dur_from_fw(u8 drate_idx, u8 crate_idx,
				   struct ssv6xxx_ng_dur_rate *out)
{
	memset(out, 0, sizeof(*out));
	memset(&out[1], 0, sizeof(out[1]));

	out->is_ht = ssv6xxx_ng_fw_rate_is_ht(drate_idx);
	out->idx = ssv6xxx_ng_fw_rate_mcs(drate_idx);
	out->sgi = ssv6xxx_ng_fw_rate_sgi(drate_idx);
	out->cck = ssv6xxx_ng_fw_rate_cck(drate_idx);
	out->kbps = ssv6xxx_ng_fw_rate_kbps(drate_idx);

	out[1].is_ht = false;
	out[1].idx = crate_idx;
	out[1].cck = ssv6xxx_ng_fw_rate_cck(crate_idx);
	out[1].kbps = ssv6xxx_ng_fw_rate_kbps(crate_idx);
}

/*
 * Fill rts_cts_nav / frame_consume_time / dl_length. Ported from
 * ssv6xxx_set_frame_duration(): with rc_params[] == NULL the values go into
 * the descriptor (single MPDU), otherwise into every rc_params[] entry and
 * the descriptor gets slot 0 (aggregate).
 */
static u32 ssv6xxx_ng_set_frame_duration(struct ieee80211_tx_info *info,
					 struct ssv6200_tx_desc *tx_desc,
					 struct fw_rc_retry_params *rc_params,
					 u16 len)
{
	struct ssv6xxx_ng_dur_rate rates[2];
	/*
	 * Written by every ssv6xxx_ng_frame_duration() call below; zeroed so a
	 * ladder with no enabled slot cannot return stack garbage.
	 */
	struct ssv6xxx_ng_dur_out dur = { };
	bool use_rts = tx_desc->do_rts_cts & IEEE80211_TX_RC_USE_RTS_CTS;
	bool use_cts = tx_desc->do_rts_cts & IEEE80211_TX_RC_USE_CTS_PROTECT;
	bool unicast = !!tx_desc->unicast;
	int n;

	if (!rc_params) {
		ssv6xxx_ng_dur_from_mac(info, unicast, rates);
		ssv6xxx_ng_frame_duration(&rates[0], &rates[1], use_rts, use_cts,
					  unicast, len, &dur);
		tx_desc->rts_cts_nav = dur.rts_cts_nav;
		tx_desc->frame_consume_time = dur.frame_consume_time;
		tx_desc->dl_length = dur.dl_length;
		return dur.ack_time;
	}

	for (n = 0; n < SSV62XX_TX_MAX_RATES; n++) {
		if (!rc_params[n].count)
			break;

		ssv6xxx_ng_dur_from_fw((u8)rc_params[n].drate,
				       (u8)rc_params[n].crate, rates);
		ssv6xxx_ng_frame_duration(&rates[0], &rates[1], use_rts,
					  use_cts, unicast, len, &dur);
		rc_params[n].rts_cts_nav = dur.rts_cts_nav;
		rc_params[n].frame_consume_time = dur.frame_consume_time;
		rc_params[n].dl_length = dur.dl_length;

		if (n == 0) {
			tx_desc->drate_idx = rc_params[0].drate;
			tx_desc->crate_idx = rc_params[0].crate;
			tx_desc->rts_cts_nav = rc_params[0].rts_cts_nav;
			tx_desc->frame_consume_time =
				rc_params[0].frame_consume_time;
			tx_desc->dl_length = rc_params[0].dl_length;
			/* keep the ack time of slot 0 for the NAV update */
			tx_desc->RSVD_3 = 0;
		}
	}

	return dur.ack_time;
}

/* ------------------------------------------------------------------------ */
/* Descriptor fill                                                          */
/* ------------------------------------------------------------------------ */

/*
 * Fill the 80-byte descriptor. `hdr_off` locates the 802.11 header: TXPB_OFFSET
 * for a single MPDU, TXPB_OFFSET + 4 for an aggregate whose first bytes are the
 * delimiter of the first MPDU (vendor ssv6xxx_update_txinfo() does the same,
 * while hdr_offset/len keep describing the descriptor's own geometry).
 *
 * `sta_idx` locates the station slot (SSV6XXX_NG_STA_IDX_NONE when the frame
 * has no station). It is an index into the device-lifetime d->sta[], never a
 * pointer into mac80211's station: an skb can sit parked for longer than the
 * station lives.
 */
static u32 ssv6xxx_ng_tx_fill_desc(struct ssv6xxx_ng_dev *d,
				   struct sk_buff *skb, u32 hdr_off,
				   u8 sta_idx, bool is_ampdu)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ssv6200_tx_desc *tx_desc = ssv6xxx_ng_tx_desc(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)(skb->data + hdr_off);
	struct ieee80211_tx_rate *rate = &info->control.rates[0];
	struct ssv6xxx_ng_sta *sta_priv = NULL;
	u16 fc = le16_to_cpu(hdr->frame_control);
	bool is_ht = !!(rate->flags & IEEE80211_TX_RC_MCS);
	bool short_gi = !!(rate->flags & IEEE80211_TX_RC_SHORT_GI);
	bool short_pre = !!(rate->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE);
	int ac, hw_txqid;
	u32 nav = 0;

	if (sta_idx < SSV_RC_MAX_STA && d->sta[sta_idx].valid)
		sta_priv = &d->sta[sta_idx];

	if (ieee80211_is_mgmt(fc) || ieee80211_is_nullfunc(fc) ||
	    ieee80211_is_qos_nullfunc(fc)) {
		ac = SSV6XXX_NG_WMM_NUM_AC;
		hw_txqid = SSV6XXX_NG_HW_TXQ_NUM - 1;
	} else {
		ac = skb_get_queue_mapping(skb);
		if (ac >= SSV6XXX_NG_WMM_NUM_AC)
			ac = SSV6XXX_NG_WMM_AC_BE;
		hw_txqid = d->tx.hw_txqid[ac];
	}

	memset(tx_desc, 0, SSV6XXX_TX_DESC_LEN);

	tx_desc->len = skb->len;
	tx_desc->c_type = M2_TXREQ;
	tx_desc->f80211 = 1;
	tx_desc->qos = ieee80211_is_data_qos(fc) ? 1 : 0;
	if (is_ht && ieee80211_is_mgmt(fc) && ieee80211_has_order(fc))
		tx_desc->ht = 1;
	tx_desc->use_4addr = ieee80211_has_a4(fc) ? 1 : 0;
	tx_desc->more_data = ieee80211_has_morefrags(fc) ? 1 : 0;
	tx_desc->stype_b5b4 = (fc >> 4) & 0x3;
	tx_desc->frag = (tx_desc->more_data ||
			 (le16_to_cpu(hdr->seq_ctrl) & 0xf)) ? 1 : 0;
	tx_desc->unicast = is_multicast_ether_addr(hdr->addr1) ? 0 : 1;
	tx_desc->tx_burst = tx_desc->frag ? 1 : 0;
	tx_desc->wsid = (!sta_priv || sta_priv->hw_wsid < 0) ?
			0x0f : (u32)sta_priv->hw_wsid;
	tx_desc->txq_idx = hw_txqid;
	tx_desc->hdr_offset = TXPB_OFFSET;
	tx_desc->hdr_len = ssv6xxx_ng_frame_hdrlen(fc, is_ht);
	tx_desc->payload_offset = tx_desc->hdr_offset + tx_desc->hdr_len;

	/*
	 * Protection, expressed with the mac80211 rate flags so the duration
	 * arithmetic below sees the same encoding the vendor used. The vendor
	 * never sends CTS-to-self: it upgrades USE_CTS_PROTECT to RTS/CTS
	 * right after (ssv6xxx_update_txinfo()).
	 */
	if (info->control.use_rts)
		tx_desc->do_rts_cts = IEEE80211_TX_RC_USE_RTS_CTS;
	else if (info->control.use_cts_prot)
		tx_desc->do_rts_cts = IEEE80211_TX_RC_USE_CTS_PROTECT;
	if (tx_desc->do_rts_cts == IEEE80211_TX_RC_USE_CTS_PROTECT)
		tx_desc->do_rts_cts = IEEE80211_TX_RC_USE_RTS_CTS;

	/* Data rate: the rate minstrel_ht picked for this frame. */
	if (is_ht)
		tx_desc->drate_idx = ssv6xxx_ng_rate_ht_to_hw((u8)rate->idx,
							      short_gi);
	else
		tx_desc->drate_idx = ssv6xxx_ng_rate_legacy_to_hw(
			(unsigned int)rate->idx, short_pre);

	/*
	 * Control rate: the rate ACK/RTS/CTS go out at, the vendor's
	 * ctrl_rate_idx looked up from the data rate.
	 */
	tx_desc->crate_idx = ssv6xxx_ng_tx_control_rate_hw(info);

	if (!tx_desc->unicast)
		tx_desc->ack_policy = 1;
	else if (tx_desc->qos)
		tx_desc->ack_policy = (*ieee80211_get_qos_ctl(hdr) & 0x60) >> 5;
	else if (ieee80211_is_ctl(fc))
		tx_desc->ack_policy = 1;

	tx_desc->security = 0;
	tx_desc->fCmdIdx = 0;
	/* No M_ENG_ENCRYPT: crypto runs in mac80211. */
	tx_desc->fCmd = ((hw_txqid + M_ENG_TX_EDCA0) << 4) | M_ENG_HWHCI;

	nav = ssv6xxx_ng_set_frame_duration(info, tx_desc, NULL,
					    skb->len + SSV6XXX_NG_FCS_LEN);

	/*
	 * An aggregate never carries a NAV in its first MPDU: the vendor guards
	 * this with `tx_desc->aggregation == 0`, and the ack policy of an
	 * aggregate is forced to 1 afterwards anyway.
	 */
	if (!is_ampdu && !tx_desc->tx_burst && tx_desc->ack_policy != 0x01)
		hdr->duration_id = cpu_to_le16((u16)nav);

	return (u32)hw_txqid;
}

/* Single MPDU: the station lives in skb->head as ssv6xxx_ng_skb_info. */
u32 ssv6xxx_ng_tx_update_desc(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	return ssv6xxx_ng_tx_fill_desc(d, skb, TXPB_OFFSET,
				       ssv6xxx_ng_skb_info(skb)->sta_idx, false);
}

/*
 * Aggregate: skb->head holds a struct ssv6xxx_ng_ampdu_hdr, the 802.11 header
 * follows the first MPDU's delimiter, and the station is the one recorded when
 * the container was filled.
 */
u32 ssv6xxx_ng_tx_update_desc_ampdu(struct ssv6xxx_ng_dev *d,
				    struct sk_buff *skb)
{
	return ssv6xxx_ng_tx_fill_desc(d, skb,
				       TXPB_OFFSET + SSV6XXX_NG_AMPDU_DELIM_LEN,
				       ssv6xxx_ng_ampdu_hdr(skb)->sta_idx, true);
}

/*
 * Vendor _add_ampdu_txinfo(): the aggregate descriptor carries the rc_params[]
 * ladder, so the durations of all three slots are computed from the firmware
 * rates and slot 0 is copied into the descriptor again.
 */
void ssv6xxx_ng_tx_desc_set_ampdu_rates(struct sk_buff *skb,
					struct ssv6200_tx_desc *tx_desc)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ssv6xxx_ng_ampdu_hdr *ampdu_hdr = ssv6xxx_ng_ampdu_hdr(skb);

	memcpy(&tx_desc->rc_params[0], ampdu_hdr->rates,
	       sizeof(tx_desc->rc_params));
	ssv6xxx_ng_set_frame_duration(info, tx_desc, &tx_desc->rc_params[0],
				      skb->len + SSV6XXX_NG_FCS_LEN);
}

/* The legacy control rate (ACK/RTS/CTS) the single-MPDU path would program. */
/*
 * The "control" rate (the one ACK/RTS/CTS are sent at) is the vendor's
 * ctrl_rate_idx column of ssv_11bgn_rate_table[] (smac/ssv_rc.c), looked up
 * from the data rate: CCK 1M -> 1M, CCK 2-11M -> 2M, short-preamble CCK ->
 * short 2M, OFDM 6/9M -> 6M, OFDM 12/18M -> 12M, OFDM 24M+ -> 24M, MCS0 ->
 * 6M, MCS1-2 -> 12M, MCS3+ -> 24M (LGI/SGI/GF alike). The vendor rate
 * controller filled rates[2] with exactly this value; minstrel_ht's rates[1]
 * is an unrelated basic rate, so the retry chain is not consulted. Returns
 * the firmware hw rate index of the control frame.
 */
u8 ssv6xxx_ng_tx_control_rate_hw(struct ieee80211_tx_info *info)
{
	struct ieee80211_tx_rate *drate = &info->control.rates[0];
	u8 d_hw;

	if (drate->flags & IEEE80211_TX_RC_MCS)
		d_hw = ssv6xxx_ng_rate_ht_to_hw((u8)drate->idx,
				!!(drate->flags & IEEE80211_TX_RC_SHORT_GI));
	else
		d_hw = ssv6xxx_ng_rate_legacy_to_hw((unsigned int)drate->idx,
				!!(info->control.short_preamble ||
				   (drate->flags &
				    IEEE80211_TX_RC_USE_SHORT_PREAMBLE)));

	return ssv6xxx_ng_ctrl_rate_of_hw(d_hw);
}

/* ------------------------------------------------------------------------ */
/* TX kick                                                                  */
/* ------------------------------------------------------------------------ */

/*
 * Drain the pending list: build the descriptor, enqueue on the hardware queue
 * and let the HCI push it out.
 */
/*
 * The firmware report marking (perf-plan.md item 1, REVISED): one data frame
 * per station per RC_REPORT_INTERVAL 40 ms carries tx_report +
 * RSVD_0 = SSV6XXX_RC_REPORT (vendor ssv6xxx_tx_rate_update(),
 * smac/dev.c:2202-2204) so the firmware answers SOC_EVT_RC_MPDU_REPORT. The
 * frame is completed on its SDIO write exactly like any other single - the
 * vendor does the same (_process_tx_done(), dev.c:2116, completes every
 * non-AMPDU frame) and its report consumer is the RC PID we never ported.
 * The report here is diagnostic-only: an earlier revision parked the frame
 * until the report (or the 20 ms fallback), which made the skb owned by the
 * report FIFO and the hardware queue at once and produced a
 * freed-skb-on-FIFO crash (rc_mpdu_report, skb_dequeue writing to 0x4,
 * 2025-06). Honest minstrel_ht feedback for non-aggregated traffic needs a
 * different mechanism - see todo.md. Management frames are never marked:
 * the firmware never reports them, and marking auth/assoc broke
 * association.
 */

/*
 * Wake the mac80211 queues the software watermark stopped (d->tx.soft_stopped)
 * when the pending list has drained below the low watermark and no hardware
 * flow control is active. Called at the end of the drain;
 * ssv6xxx_ng_tx_flow_control() does its own per-queue wake for the queues it
 * is resuming, with the same threshold. With nothing software-stopped this is
 * a no-op instead of an ieee80211_wake_queues() per drain.
 */
static void ssv6xxx_ng_tx_wake_check(struct ssv6xxx_ng_dev *d)
{
	unsigned long flags;

	spin_lock_irqsave(&d->tx.fc_lock, flags);
	if (d->tx.soft_stopped &&
	    skb_queue_len(&d->tx_pending) < SSV6XXX_NG_LOW_TX_Q_LEN &&
	    !d->tx.flow_ctrl_status) {
		d->tx.soft_stopped = 0;
		ieee80211_wake_queues(d->hw);
	}
	spin_unlock_irqrestore(&d->tx.fc_lock, flags);
}

static void ssv6xxx_ng_tx_drain(struct ssv6xxx_ng_dev *d)
{
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&d->tx_pending))) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
		struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
		struct ssv6xxx_ng_skb_info *skb_info = ssv6xxx_ng_skb_info(skb);
		struct ssv6200_tx_desc *tx_desc;
		int txqid;

		if (info->flags & IEEE80211_TX_CTL_ASSIGN_SEQ) {
			if (info->flags & IEEE80211_TX_CTL_FIRST_FRAGMENT)
				d->tx.seq_no += 0x10;
			hdr->seq_ctrl &= cpu_to_le16(IEEE80211_SCTL_FRAG);
			hdr->seq_ctrl |= cpu_to_le16(d->tx.seq_no);
		}

		/*
		 * A-MPDU: only for an operational TID and an HT rate; the
		 * handler takes the frame over completely (it builds the
		 * aggregate descriptor itself) or hands it back for the
		 * single-MPDU path.
		 */
		if ((info->flags & IEEE80211_TX_CTL_AMPDU) &&
		    (d->sh.cfg.hw_caps & SSV6200_HW_CAP_AMPDU_TX)) {
			int ret = ssv6xxx_ng_ampdu_tx_handler(d, skb);

			if (ret > 0)
				continue;
			if (ret < 0)
				continue;	/* skb_padto() freed it */
			info->flags &= ~IEEE80211_TX_CTL_AMPDU;
		}

		skb_push(skb, d->sh.tx_desc_len);
		txqid = ssv6xxx_ng_tx_update_desc(d, skb);
		tx_desc = ssv6xxx_ng_tx_desc(skb);

		/*
		 * Vendor marking (ssv6xxx_tx_rate_update(), smac/dev.c:2202-2204):
		 * one data frame per station per 40 ms carries tx_report +
		 * RSVD_0 = SSV6XXX_RC_REPORT, and the firmware answers with
		 * SOC_EVT_RC_MPDU_REPORT. The frame is NOT parked - the vendor
		 * completes every non-AMPDU frame on its SDIO write
		 * (_process_tx_done(), dev.c:2116) and the report feeds its RC PID
		 * only. Parking created a second owner for the skb and a
		 * freed-skb-on-FIFO crash class (rc_mpdu_report, 2025-06); the
		 * report is therefore diagnostic-only here and the honest feedback
		 * to minstrel_ht for non-aggregated traffic stays pending (see
		 * todo.md). Management frames are never marked (the data-only gate
		 * in tx_report_wanted()): marking auth/assoc broke association.
		 */
		if (ssv6xxx_ng_tx_report_wanted(d, skb_info->sta_idx,
						hdr->frame_control)) {
			tx_desc->tx_report = 1;
			tx_desc->RSVD_0 = SSV6XXX_RC_REPORT;
		}

		if (ssv6xxx_ng_hci_enqueue(d, skb, txqid, 0) < 0) {
			ieee80211_free_txskb(d->hw, skb);
			continue;
		}
	}

	/*
	 * If every enqueue above failed (or the drain was cut short), nobody
	 * else would wake the queues mac80211 stopped at the watermark: the
	 * only other waker, ssv6xxx_ng_tx_flow_control(), is reached only when
	 * hci_xmit() actually transmits something.
	 */
	ssv6xxx_ng_tx_wake_check(d);
}

void ssv6xxx_ng_tx_work(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(work, struct ssv6xxx_ng_dev,
						tx_work);
	ktime_t start;

	if (!d->hci_start)
		return;

	/*
	 * Runs on the ordered workqueue (d->wq): the descriptor fill and the
	 * hci_enqueue() of this batch cannot race the RX delivery or the
	 * ampdu timer, which share this queue one item at a time. The
	 * resulting SDIO drain runs on the dedicated d->tx_wq (every
	 * hci_enqueue() queues its own hci_kick_work), so the bus writes
	 * overlap the mac80211 work instead of waiting behind it.
	 *
	 * No d->lock here: ->stop()/->start() hold it across
	 * cancel_work_sync() and waiting for a mutex held by the caller would
	 * deadlock.
	 */
	start = ktime_get();
	ssv6xxx_ng_tx_drain(d);
	SSV6XXX_NG_STAT_ADD(d, tx_work_ns, ktime_to_ns(ktime_sub(ktime_get(), start)));
}

void ssv6xxx_ng_tx(struct ieee80211_hw *hw, struct ieee80211_tx_control *ctrl,
		   struct sk_buff *skb)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ssv6xxx_ng_skb_info *skb_info = ssv6xxx_ng_skb_info(skb);
	struct ssv6xxx_ng_sta *sta_priv = NULL;
	unsigned long flags;
	int ac;

	/*
	 * Capture the slot index now: ctrl->sta is valid only during this
	 * call, while the frame can sit parked on d->tx_pending far longer
	 * than the station lives (mac80211 zeroes drv_priv in sta_remove and
	 * RCU-frees the station afterwards).
	 */
	if (ctrl && ctrl->sta)
		sta_priv = (struct ssv6xxx_ng_sta *)ctrl->sta->drv_priv;
	skb_info->sta_idx =
		(sta_priv && sta_priv->idx >= 0 &&
		 sta_priv->idx < SSV_RC_MAX_STA) ?
		(u8)sta_priv->idx : SSV6XXX_NG_STA_IDX_NONE;

	skb_queue_tail(&d->tx_pending, skb);

	/*
	 * Same threshold as the vendor's ENABLE_TX_Q_FLOW_CONTROL build, but
	 * per AC (perf-plan.md item 3): a bulk burst on one class must not
	 * stop the others (VO/management latency under bulk traffic). The
	 * shared d->tx_pending list has no per-AC count, so the class of the
	 * frame that crossed the limit is the one paused; the hardware-side
	 * flow control (ssv6xxx_ng_tx_flow_control()) resumes per queue as
	 * the firmware frees pages.
	 */
	if (skb_queue_len(&d->tx_pending) >= SSV6XXX_NG_MAX_TX_Q_LEN) {
		ac = skb_get_queue_mapping(skb);
		if (ac < 0 || ac >= SSV6XXX_NG_WMM_NUM_AC)
			ac = SSV6XXX_NG_WMM_AC_BE;
		/*
		 * Under fc_lock so a concurrent resume (flow_control or
		 * tx_wake_check) cannot clear the bit between the check and the
		 * stop - a missed stop would leave the queue running forever.
		 */
		spin_lock_irqsave(&d->tx.fc_lock, flags);
		if (!(d->tx.soft_stopped & BIT(ac))) {
			d->tx.soft_stopped |= BIT(ac);
			SSV6XXX_NG_STAT_INC(d, txq_full_stops);
			ieee80211_stop_queue(hw, ac);
		}
		spin_unlock_irqrestore(&d->tx.fc_lock, flags);
	}

	queue_work(d->wq, &d->tx_work);
}

/*
 * TX completion, on the ordered workqueue - the one delivery context. Two
 * producers park frames here instead of delivering from their own context,
 * because mac80211 forbids concurrent ieee80211_tx_status*() alongside the
 * RX delivery:
 *
 *  - d->tx_status: single MPDUs whose SDIO write succeeded, parked by
 *    ssv6xxx_ng_tx_status_done() from the HCI drain. The drain runs on both
 *    the ordered workqueue and the RX read stage (d->rx_wq), so it may not
 *    deliver; the producer already pulled the descriptor and filled the
 *    status, this side delivers as-is.
 *  - d->tx_done: frames flushed at BA teardown (ampdu_tx_stop()), parked
 *    from ampdu_action()/->stop in mac80211's context.
 */
void ssv6xxx_ng_tx_complete_defer(struct ssv6xxx_ng_dev *d,
				  struct sk_buff_head *list)
{
	skb_queue_splice_tail_init(list, &d->tx_done);
	queue_work(d->wq, &d->tx_done_work);
}

void ssv6xxx_ng_tx_done_work(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(work, struct ssv6xxx_ng_dev,
						tx_done_work);
	struct sk_buff *skb;

	while ((skb = skb_dequeue(&d->tx_status)))
		ieee80211_tx_status_ni(d->hw, skb);

	while ((skb = skb_dequeue(&d->tx_done))) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

		ieee80211_tx_info_clear_status(info);
		/*
		 * Flushed at BA teardown, outcome unknown: leave rates[0].count
		 * at 0 so minstrel_ht ignores the frame instead of counting an
		 * attempt that failed without ACK.
		 */
		ieee80211_tx_status_ni(d->hw, skb);
	}
}

/* ------------------------------------------------------------------------ */
/* TX completion                                                            */
/* ------------------------------------------------------------------------ */

/*
 * Vendor _process_tx_done(). Three outcomes:
 *
 *  - an aggregate: only the container is freed here. Its MPDUs are tracked in
 *    the BA window and are reported when the BlockAck arrives (or the 800 ms
 *    timeout, or the session stop); ssv6xxx_ng_ampdu_sent() marks them SENT.
 *  - everything else (any non-AMPDU frame, tx_report-marked ones included):
 *    the descriptor is pulled, the status is filled with one ACKed attempt and the frame is parked on d->tx_status for
 *    ssv6xxx_ng_tx_done_work() to deliver on the ordered workqueue. This runs
 *    from the HCI drain, which serves both the ordered workqueue and the RX
 *    read stage (d->rx_wq) - and mac80211 delivery may only happen on the
 *    ordered workqueue, so the inline ieee80211_tx_status_ni() of the vendor
 *    became a park-and-deliver.
 */
void ssv6xxx_ng_tx_status_done(struct ssv6xxx_ng_dev *d,
			       struct sk_buff_head *list)
{
	struct sk_buff *skb;
	bool parked = false;

	while ((skb = skb_dequeue(list))) {
		struct ssv6200_tx_desc *tx_desc = ssv6xxx_ng_tx_desc(skb);

		if (tx_desc->c_type > M2_TXREQ) {
			dev_kfree_skb_any(skb);
			continue;
		}

		if (tx_desc->aggregation) {
			ssv6xxx_ng_ampdu_sent(d, skb);
			dev_kfree_skb_any(skb);
			continue;
		}

		skb_pull(skb, d->sh.tx_desc_len);
		{
			struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

			ieee80211_tx_info_clear_status(info);
			info->status.rates[0].count = 1;
			info->flags |= IEEE80211_TX_STAT_ACK;
		}
		skb_queue_tail(&d->tx_status, skb);
		parked = true;
	}

	/*
	 * Only when something landed on d->tx_status: this is the drain's tail,
	 * and a round of pure aggregates (or of frames dropped above) would
	 * otherwise spend a work item on the ordered workqueue for nothing.
	 */
	if (parked)
		queue_work(d->wq, &d->tx_done_work);
}

/* ------------------------------------------------------------------------ */
/* Flow control                                                             */
/* ------------------------------------------------------------------------ */

/*
 * Hardware queue flow control, per AC. The state is spinlock-protected: the
 * producers run on three different workqueues (tx_work on the ordered wq,
 * the HCI drain on d->tx_wq, the A-MPDU flush on the ordered wq) and a lost
 * update here would leave a mac80211 queue stopped with no one left to wake
 * it. The mac80211 stop/wake calls themselves are atomic-context safe.
 */
void ssv6xxx_ng_tx_flow_control(struct ssv6xxx_ng_dev *d, int hw_txqid,
				bool fc_en)
{
	unsigned long flags;
	u32 old_status;
	int ac;

	if (hw_txqid < 0 || hw_txqid >= SSV6XXX_NG_HW_TXQ_NUM)
		return;

	/* The management queue has no mac80211 counterpart. */
	if (hw_txqid == SSV6XXX_NG_HW_TXQ_NUM - 1)
		return;

	ac = d->tx.ac_txqid[hw_txqid];

	spin_lock_irqsave(&d->tx.fc_lock, flags);
	old_status = d->tx.flow_ctrl_status;

	if (!fc_en) {
		if (d->tx.flow_ctrl_status & BIT(ac)) {
			ieee80211_wake_queue(d->hw, ac);
			d->tx.flow_ctrl_status &= ~BIT(ac);
			/*
			 * The wake covers a software-watermark stop on the same
			 * queue: leaving soft_stopped set would stop tx() from
			 * re-stopping a queue that is running again.
			 */
			d->tx.soft_stopped &= ~BIT(ac);
		}
	} else {
		if (!(d->tx.flow_ctrl_status & BIT(ac))) {
			ieee80211_stop_queue(d->hw, ac);
			d->tx.flow_ctrl_status |= BIT(ac);
			SSV6XXX_NG_STAT_INC(d, fc_stops);
		}
	}

	if (!old_status && d->tx.flow_ctrl_status)
		d->tx.fc_since = ktime_get();
	else if (old_status && !d->tx.flow_ctrl_status)
		SSV6XXX_NG_STAT_ADD(d, fc_stopped_ns,
				    ktime_to_ns(ktime_sub(ktime_get(),
							  d->tx.fc_since)));

	/*
	 * Resume what this driver actually stopped, and only that.
	 *
	 * This runs after every frame handed to SDIO (hci_xmit() calls it to
	 * resume), so the previous blanket ieee80211_wake_queues() took
	 * local->queue_stop_reason_lock and walked all four queues on every
	 * transmitted frame even with nothing stopped. soft_stopped is exactly
	 * "queues the software watermark stopped"; a queue that is also
	 * hardware-flow-controlled is woken by the fc_en branch above instead,
	 * never here.
	 */
	if (skb_queue_len(&d->tx_pending) < SSV6XXX_NG_LOW_TX_Q_LEN) {
		unsigned int q;

		for (q = 0; q < d->hw->queues; q++) {
			if (!(d->tx.soft_stopped & BIT(q)))
				continue;
			if (d->tx.flow_ctrl_status & BIT(q))
				continue;
			d->tx.soft_stopped &= ~BIT(q);
			ieee80211_wake_queue(d->hw, q);
		}
	}

	spin_unlock_irqrestore(&d->tx.fc_lock, flags);
}

void ssv6xxx_ng_tx_flush(struct ssv6xxx_ng_dev *d)
{
	struct sk_buff *skb;
	unsigned long flags;

	spin_lock_irqsave(&d->tx.fc_lock, flags);
	/*
	 * The mac80211 queues are re-woken by ->start(); forget the
	 * software-watermark stops of the previous instance.
	 */
	d->tx.soft_stopped = 0;
	spin_unlock_irqrestore(&d->tx.fc_lock, flags);

	while ((skb = skb_dequeue(&d->tx_pending)))
		ieee80211_free_txskb(d->hw, skb);

	ssv6xxx_ng_hci_txq_flush(d);
}

/* ------------------------------------------------------------------------ */
/* Life cycle                                                               */
/* ------------------------------------------------------------------------ */

int ssv6xxx_ng_tx_alloc(struct ssv6xxx_ng_dev *d)
{
	INIT_WORK(&d->tx_work, ssv6xxx_ng_tx_work);
	INIT_WORK(&d->tx_done_work, ssv6xxx_ng_tx_done_work);
	skb_queue_head_init(&d->tx_done);
	skb_queue_head_init(&d->tx_status);

	/* AC_VO -> hw 3, AC_VI -> hw 2, AC_BE -> hw 1, AC_BK -> hw 0. */
	d->tx.hw_txqid[SSV6XXX_NG_WMM_AC_VO] = 3;
	d->tx.hw_txqid[SSV6XXX_NG_WMM_AC_VI] = 2;
	d->tx.hw_txqid[SSV6XXX_NG_WMM_AC_BE] = 1;
	d->tx.hw_txqid[SSV6XXX_NG_WMM_AC_BK] = 0;

	d->tx.ac_txqid[3] = SSV6XXX_NG_WMM_AC_VO;
	d->tx.ac_txqid[2] = SSV6XXX_NG_WMM_AC_VI;
	d->tx.ac_txqid[1] = SSV6XXX_NG_WMM_AC_BE;
	d->tx.ac_txqid[0] = SSV6XXX_NG_WMM_AC_BK;

	/*
	 * fc_lock, queue_mutex and drain_mutex are initialised in probe: the
	 * probe-time init_hw() reaches interface_reset(), which takes
	 * drain_mutex, well before this runs.
	 */

	return 0;
}

void ssv6xxx_ng_tx_free(struct ssv6xxx_ng_dev *d)
{
	struct sk_buff *skb;

	cancel_work_sync(&d->tx_work);
	cancel_work_sync(&d->tx_done_work);
	ssv6xxx_ng_tx_flush(d);

	/* Frames parked by ampdu_action()/teardown and never completed. */
	while ((skb = skb_dequeue(&d->tx_done)))
		ieee80211_free_txskb(d->hw, skb);

	/* Completed by the HCI drain but not yet delivered to mac80211. */
	while ((skb = skb_dequeue(&d->tx_status)))
		ieee80211_free_txskb(d->hw, skb);
}
