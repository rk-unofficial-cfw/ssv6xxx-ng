// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - A-MPDU: TX aggregation, BA session, firmware reports
 *
 * Port of reference/ssv6xxx/smac/ampdu.c. The vendor algorithm is reproduced
 * function by function (delimiter + CRC, 64-slot SSN/BA window, incremental
 * aggregation through cur_ampdu_pkt/early_aggr_ampdu_q, BA/NO-BA driven
 * release, the 3/2/2 firmware retry ladder and the 800 ms BA timeout); what
 * changed is the execution model:
 *
 *  - the vendor runs the work from its tx_task/rx_task kthreads, a timer
 *    callback and _process_tx_done()/_process_rx_q(). Here the aggregation
 *    happens in the existing tx_work/rx_work (process context, one drainer at
 *    a time) plus one per-device delayed_work that flushes half-built
 *    aggregates and expires the BA timeout - and only while at least one TID
 *    is operational. No tasklet, no kthread.
 *
 *  - the vendor keeps a global list of TIDs (sc->tx.ampdu_tx_que). Here the
 *    window lives in struct ssv6xxx_ng_sta (one per station slot) and the
 *    delayed work walks the occupied slots.
 *
 *  - the rate-control PID (ssv_rc.c/ssv_ht_rc.c) is not ported. The retry
 *    ladder is built from the HT data rate mac80211 picked plus the legacy
 *    control rate of the single-MPDU path (ssv6xxx_ng_ampdu_build_ladder());
 *    SOC_EVT_RC_AMPDU_REPORT stays a debug line and SOC_EVT_RC_MPDU_REPORT is
 *    diagnostic-only: the marked single MPDU is completed on its SDIO write
 *    like any other, the event only logs the firmware's view of it.
 *
 * Locking: d->ampdu_mutex protects the TID state, the window array, the
 * retry/early queues and the report FIFOs. The lock order is d->ampdu_mutex
 * before d->hci_mutex (an aggregate is handed to the HCI under it), and
 * d->tx.drain_mutex before d->ampdu_mutex (the HCI drain calls
 * ssv6xxx_ng_ampdu_sent() on an aggregate that just reached SDIO). There is no
 * path taking drain_mutex under ampdu_mutex, so the two never deadlock.
 *
 * ieee80211_tx_status*(), ieee80211_free_txskb(), ieee80211_rx() and the BA
 * stop callback are never called with ampdu_mutex held: released MPDUs are
 * moved to a local sk_buff_head (the vendor's release_queue) and reported once
 * the mutex is dropped.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/etherdevice.h>
#include <linux/skbuff.h>
#include <linux/jiffies.h>

#include "ssv6xxx_ng.h"
#include "debugfs.h"
#include "ampdu.h"

#define INDEX_PKT_BY_SSN(tid, ssn)					\
	((tid)->aggr_pkts[(ssn) % SSV6XXX_NG_BA_WINDOW])
#define NEXT_PKT_SN(sn)		(((sn) + 1) % SSV6XXX_NG_SN_MAX)
#define INC_PKT_SN(sn)		((sn) = NEXT_PKT_SN(sn))

#define SSV6XXX_NG_HCI_TAIL_NO_FC	SSV6XXX_NG_HCI_FLAGS_NO_FLOWCTRL
#define SSV6XXX_NG_HCI_HEAD_NO_FC					\
	(SSV6XXX_NG_HCI_FLAGS_ENQUEUE_HEAD | SSV6XXX_NG_HCI_FLAGS_NO_FLOWCTRL)

/* ------------------------------------------------------------------------ */
/* Small helpers                                                            */
/* ------------------------------------------------------------------------ */

static inline struct ssv6xxx_ng_sta *
ssv6xxx_ng_priv_of(struct ieee80211_sta *sta)
{
	return sta ? (struct ssv6xxx_ng_sta *)sta->drv_priv : NULL;
}

static inline bool ssv6xxx_ng_tid_operational(struct ssv6xxx_ng_ampdu_tid *tid)
{
	return tid->state == SSV6XXX_NG_AMPDU_STATE_OPERATION;
}

/*
 * The A-MPDU state is kept in the driver's station slot, not in
 * sta->drv_priv (both are a struct ssv6xxx_ng_sta, but only the slot is
 * guaranteed to outlive an in-flight frame and is what the BA/NO-BA handlers
 * can resolve from an address).
 */
static struct ssv6xxx_ng_sta *
ssv6xxx_ng_slot_of(struct ssv6xxx_ng_dev *d, struct ieee80211_sta *sta)
{
	struct ssv6xxx_ng_sta *priv = ssv6xxx_ng_priv_of(sta);

	if (!priv || priv->idx < 0 || priv->idx >= SSV_RC_MAX_STA)
		return NULL;
	if (!d->sta[priv->idx].valid)
		return NULL;

	return &d->sta[priv->idx];
}

static struct ssv6xxx_ng_ampdu_tid *
ssv6xxx_ng_tid_of(struct ssv6xxx_ng_dev *d, struct ieee80211_sta *sta,
		  u8 tidno)
{
	struct ssv6xxx_ng_sta *priv = ssv6xxx_ng_slot_of(d, sta);

	if (!priv || tidno >= SSV6XXX_NG_WMM_TID_NUM)
		return NULL;

	return &priv->ampdu_tid[tidno];
}

/* Vendor _is_skb_q_empty(): is the hardware queue this AC feeds empty? */
static bool ssv6xxx_ng_skb_q_empty(struct ssv6xxx_ng_dev *d,
				   struct sk_buff *skb)
{
	int ac = skb_get_queue_mapping(skb);
	int hw_txqid;

	if (ac < 0 || ac >= SSV6XXX_NG_WMM_NUM_AC)
		ac = SSV6XXX_NG_WMM_AC_BE;

	hw_txqid = d->tx.hw_txqid[ac];
	if (hw_txqid < 0 || hw_txqid >= SSV6XXX_NG_HW_TXQ_NUM)
		return true;

	return skb_queue_empty(&d->hw_txq[hw_txqid].qhead);
}

/* ------------------------------------------------------------------------ */
/* Delimiter                                                                */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ssv6200_ampdu_add_delimiter_and_crc32(): NAV 48 us, pad the MPDU to a
 * 4-byte boundary *plus* the 4 FCS bytes, then push the delimiter carrying the
 * original length + FCS and the CRC over its two length bytes. Returns false
 * when skb_padto() had to free the skb.
 */
static bool ssv6xxx_ng_ampdu_add_delimiter(struct sk_buff *mpdu)
{
	struct ssv6xxx_ng_ampdu_delimiter *delim;
	struct ieee80211_hdr *mpdu_hdr;
	u32 orig_len = mpdu->len;
	u32 pad = (4 - (orig_len % 4)) % 4;
	u32 field_len;

	mpdu_hdr = (struct ieee80211_hdr *)mpdu->data;
	mpdu_hdr->duration_id = SSV6XXX_NG_AMPDU_TX_NAV;

	if (skb_padto(mpdu, mpdu->len + (SSV6XXX_NG_AMPDU_FCS_LEN + pad)))
		return false;

	skb_put(mpdu, SSV6XXX_NG_AMPDU_FCS_LEN + pad);
	skb_push(mpdu, SSV6XXX_NG_AMPDU_DELIM_LEN);

	delim = (struct ssv6xxx_ng_ampdu_delimiter *)mpdu->data;
	field_len = orig_len + SSV6XXX_NG_AMPDU_FCS_LEN;
	delim->len_word = SSV6XXX_NG_DELIM_WORD(0, field_len);
	delim->signature = SSV6XXX_NG_AMPDU_SIGNATURE;
	delim->crc = ssv6xxx_ng_ampdu_delm_crc((const u8 *)delim);

	return true;
}

/*
 * Undo ssv6xxx_ng_ampdu_add_delimiter() on a frame that will not be
 * aggregated after all: drop the 4-byte delimiter and the FCS/pad it appended,
 * reconstructing the original MPDU length from the delimiter's length field.
 * Without this the single-MPDU path in tx_drain() fills the descriptor from a
 * header that starts four bytes past the 802.11 header.
 */
static void ssv6xxx_ng_ampdu_strip_delimiter(struct sk_buff *mpdu)
{
	struct ssv6xxx_ng_ampdu_delimiter *delim =
		(struct ssv6xxx_ng_ampdu_delimiter *)mpdu->data;
	u32 field_len = SSV6XXX_NG_DELIM_LEN_FIELD(delim);

	skb_pull(mpdu, SSV6XXX_NG_AMPDU_DELIM_LEN);
	if (field_len > SSV6XXX_NG_AMPDU_FCS_LEN &&
	    field_len - SSV6XXX_NG_AMPDU_FCS_LEN <= mpdu->len)
		skb_trim(mpdu, field_len - SSV6XXX_NG_AMPDU_FCS_LEN);
}

/* ------------------------------------------------------------------------ */
/* Aggregate container                                                      */
/* ------------------------------------------------------------------------ */

/*
 * Bytes of MPDUs a container may hold: the smaller of half the pool and what
 * the firmware has free right now.
 *
 * The vendor divides a pool counter that it also decrements per TX pbuf
 * allocation on the host. Here that counter (tx_page_available) is static -
 * only the RX/security pbuf allocations move it - so sizing on it alone always
 * produced aggregates of half the whole MMU (62 pages of 126) regardless of how
 * little was free. The firmware returns an aggregate's pages only when it
 * completes it, so an aggregate bigger than the free pool cannot go out at all:
 * the drain wrote one aggregate per round and left the queue empty behind it
 * ("q1 held back: 15680 bytes need 62 pages, have pages 47", measured 2026-12 -
 * one write every 5-20 ms, ~31 Mbit/s).
 *
 * tx_page_free is the drain's last reported free count (hci.c, READ_ONCE, only
 * ever stale by one round), so an aggregate is sized to fit what is there now.
 * The divider still applies to the static pool, which is what leaves room for
 * the next aggregate and for the management queue as the vendor intends; the
 * free count then caps it further.
 *
 * The floor matters: with the pool momentarily at 0 the size would collapse to
 * nothing, the container would be rejected by the tailroom check in
 * ssv6xxx_ng_ampdu_put_mpdu() and the frames would be dropped through the
 * "cannot fit an empty container" path. At SSV6XXX_NG_AMPDU_MIN_PAGES the
 * aggregate is merely held back by hci_xmit() until pages return - the same
 * wait, without losing frames.
 */
static u32 ssv6xxx_ng_ampdu_max_container(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	u32 pages;

	if (!sh->ampdu_divider)
		return 0;

	pages = min(READ_ONCE(sh->tx_page_free),
		    sh->tx_page_available / sh->ampdu_divider);

	if (pages < SSV6XXX_NG_AMPDU_MIN_PAGES)
		pages = min_t(u32, SSV6XXX_NG_AMPDU_MIN_PAGES,
			      sh->tx_page_available);

	return pages << SSV6XXX_NG_HW_MMU_PAGE_SHIFT;
}

/*
 * Vendor _alloc_ampdu_skb(): the container must hold up to
 * SSV_GET_MAX_AMPDU_SIZE() bytes of MPDUs, so that is what is allocated (see
 * ssv6xxx_ng_ampdu_max_container() for what that maximum is here). headroom
 * leaves room for the descriptor and the aggregate header, which live at
 * skb->head.
 *
 * `hdr->sta_idx` is copied from the first MPDU put into the container and is
 * what the descriptor fill reads (it resolves the WSID). A container that was
 * never filled therefore must never be handed to the descriptor code: a
 * container with `sta_idx == SSV6XXX_NG_STA_IDX_NONE` and `mpdu_num == 0` (the
 * pre-allocated cur_ampdu_pkt at session start) is only ever filled, never
 * sent.
 */
static struct sk_buff *ssv6xxx_ng_ampdu_alloc(struct ssv6xxx_ng_dev *d,
					      struct ssv6xxx_ng_ampdu_tid *tid,
					      u32 len)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr;
	struct sk_buff *ampdu;
	u32 headroom, cur_max, extra_room, max_phys_len, skb_len, offset;
	unsigned char *payload;

	cur_max = ssv6xxx_ng_ampdu_max_container(d);
	headroom = d->hw->extra_tx_headroom;
	extra_room = d->sh.tx_desc_len * 2 + 48;
	if (!cur_max || cur_max <= extra_room)
		return NULL;

	max_phys_len = (len && ((len + extra_room) < cur_max)) ?
		       (len + extra_room) : cur_max;
	skb_len = max_phys_len + headroom + 3;

	ampdu = __dev_alloc_skb(skb_len, GFP_KERNEL);
	if (!ampdu) {
		dev_err(d->dev, "ssv6xxx_ng: ampdu: allocation of %u bytes "
			"(%u requested) failed\n", skb_len, len);
		return NULL;
	}

	/*
	 * The aggregate body starts 4-byte aligned: the firmware walks the
	 * delimiters with word loads (vendor reserves the same way).
	 */
	payload = ampdu->data + headroom - d->sh.tx_desc_len;
	offset = ((size_t)payload) % 4U;
	if (offset) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: aligning data by %u\n",
			4 - offset);
		skb_reserve(ampdu, headroom + 4 - offset);
	} else {
		skb_reserve(ampdu, headroom);
	}

	hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
	memset(hdr, 0, sizeof(*hdr));
	skb_queue_head_init(&hdr->mpdu_q);
	hdr->max_size = max_phys_len - extra_room;
	hdr->ampdu_tid = tid;
	memset(hdr->ssn, 0xff, sizeof(hdr->ssn));

	return ampdu;
}

/*
 * Vendor _put_mpdu_to_ampdu(): copy the (already delimited) MPDU into the
 * container and adopt the first MPDU's tx_info, queue mapping and rates.
 *
 * Returns false when there is no tailroom: the container is untouched and
 * @mpdu is still unlinked anywhere, so the caller owns it and must complete
 * it (the vendor BUG_ONs here; bailing out silently would orphan an MPDU
 * the caller had already dequeued - leaked, never completed).
 */
static bool ssv6xxx_ng_ampdu_put_mpdu(struct ssv6xxx_ng_dev *d,
				      struct sk_buff *ampdu,
				      struct sk_buff *mpdu)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
	struct ssv6xxx_ng_skb_info *info = ssv6xxx_ng_skb_info(mpdu);
	bool first = (ampdu->len == 0);
	unsigned char *dest;

	if (skb_tailroom(ampdu) < mpdu->len) {
		dev_warn(d->dev, "ssv6xxx_ng: ampdu: no tailroom (%u < %u)\n",
			 skb_tailroom(ampdu), mpdu->len);
		return false;
	}

	dest = skb_tail_pointer(ampdu);
	skb_put(ampdu, mpdu->len);

	if (first) {
		struct ieee80211_tx_info *ampdu_info = IEEE80211_SKB_CB(ampdu);
		u32 max_for_rate = ssv6xxx_ng_ampdu_max_tx_len(info->lowest_rate);

		memcpy(ampdu_info, IEEE80211_SKB_CB(mpdu), sizeof(*ampdu_info));
		skb_set_queue_mapping(ampdu, skb_get_queue_mapping(mpdu));
		hdr->first_sn = ssv6xxx_ng_ampdu_mpdu_ssn(mpdu);
		hdr->sta_idx = info->sta_idx;
		if (max_for_rate && hdr->max_size > max_for_rate)
			hdr->max_size = max_for_rate;
		memcpy(hdr->rates, info->rates, sizeof(hdr->rates));
	}

	memcpy(dest, mpdu->data, mpdu->len);
	__skb_queue_tail(&hdr->mpdu_q, mpdu);
	hdr->ssn[hdr->mpdu_num++] = ssv6xxx_ng_ampdu_mpdu_ssn(mpdu);
	hdr->size += mpdu->len;

	if (hdr->size > hdr->max_size)
		dev_err(d->dev, "ssv6xxx_ng: ampdu: aggregate overflows "
			"(%u > %u)\n", hdr->size, hdr->max_size);

	return true;
}

/* ------------------------------------------------------------------------ */
/* Window bookkeeping                                                       */
/* ------------------------------------------------------------------------ */

/*
 * Vendor _sync_ampdu_pkt_arr(): install every MPDU of the aggregate in
 * aggr_pkts[ssn % 64], advance the window head on the first insertion and
 * count the occupancy. Returns false when an SSN is already held by another
 * skb: the aggregate is then not sent, which is how the vendor refuses a
 * duplicate sequence number.
 */
static bool ssv6xxx_ng_ampdu_sync_window(struct ssv6xxx_ng_dev *d,
					 struct ssv6xxx_ng_ampdu_tid *tid,
					 struct sk_buff *ampdu, bool retry)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
	struct sk_buff *mpdu;
	u32 sync_num = skb_queue_len(&hdr->mpdu_q);

	tid->mib_ampdu_counter++;

	if (!retry) {
		mpdu = skb_peek_tail(&hdr->mpdu_q);
		if (!mpdu)
			return false;
		if (INDEX_PKT_BY_SSN(tid, ssv6xxx_ng_ampdu_mpdu_ssn(mpdu))) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u ssn %u "
				"already in the window\n", tid->tidno,
				ssv6xxx_ng_ampdu_mpdu_ssn(mpdu));
			return false;
		}
		tid->mib_mpdu_counter += sync_num;
	} else {
		tid->mib_aggr_retry_counter++;
	}

	skb_queue_walk(&hdr->mpdu_q, mpdu) {
		u32 ssn = ssv6xxx_ng_ampdu_mpdu_ssn(mpdu);
		struct ssv6xxx_ng_skb_info *info = ssv6xxx_ng_skb_info(mpdu);
		struct sk_buff **slot = &INDEX_PKT_BY_SSN(tid, ssn);
		struct sk_buff *old = *slot;

		*slot = mpdu;
		if (!retry)
			tid->aggr_pkt_num++;
		info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_AGGREGATED;
		if (tid->ssv_baw_head == SSV6XXX_NG_ILLEGAL_SN)
			tid->ssv_baw_head = (u16)ssn;
		if (old && old != mpdu)
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u ssn %u "
				"replaced %u\n", tid->tidno, ssn,
				ssv6xxx_ng_ampdu_mpdu_ssn(old));
	}

	{
		u32 pages = ampdu->len + SSV6XXX_NG_ALLOC_RSVD;

		if (pages & SSV6XXX_NG_HW_MMU_PAGE_MASK)
			pages = (pages >> SSV6XXX_NG_HW_MMU_PAGE_SHIFT) + 1;
		else
			pages >>= SSV6XXX_NG_HW_MMU_PAGE_SHIFT;

		if (pages > SSV6XXX_NG_PAGE_TX_THRESHOLD / 2)
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: %u bytes need %u "
				"pages (limit %u)\n", ampdu->len, pages,
				SSV6XXX_NG_PAGE_TX_THRESHOLD / 2);
	}

	return true;
}

/*
 * Remove @skb from the TID's retry queue, if it is linked there.
 *
 * collect_retry() copies frames into the retry queue without removing them
 * from the BA window, so a frame can be in both. A later BA can then walk it
 * to DONE/DROPPED and release_frames() completes and frees it while it is
 * still linked in the retry queue - the next send_retry() would peek a freed
 * skb. Unlinking here keeps the invariant that everything in the retry queue
 * is an owned, live skb.
 */
static void ssv6xxx_ng_ampdu_retry_unlink(struct ssv6xxx_ng_ampdu_tid *tid,
					  struct sk_buff *skb)
{
	struct sk_buff *pos, *tmp;

	skb_queue_walk_safe(&tid->retry_queue, pos, tmp) {
		if (pos == skb) {
			__skb_unlink(pos, &tid->retry_queue);
			return;
		}
	}
}

/*
 * Vendor _release_frames(): pop the head of the window while it is DONE or
 * DROPPED, moving those skbs to the caller's release list.
 */
static void ssv6xxx_ng_ampdu_release_frames(struct ssv6xxx_ng_dev *d,
					    struct ssv6xxx_ng_ampdu_tid *tid,
					    struct sk_buff_head *release)
{
	u16 head = tid->ssv_baw_head;

	if (head >= SSV6XXX_NG_SN_MAX) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u bad window head %u\n",
			tid->tidno, head);
		return;
	}

	do {
		struct sk_buff **skb = &INDEX_PKT_BY_SSN(tid, head);
		struct ssv6xxx_ng_skb_info *info;

		if (!*skb) {
			head = SSV6XXX_NG_ILLEGAL_SN;
			break;
		}

		info = ssv6xxx_ng_skb_info(*skb);
		if (info->ampdu_tx_status != SSV6XXX_NG_AMPDU_ST_DONE &&
		    info->ampdu_tx_status != SSV6XXX_NG_AMPDU_ST_DROPPED)
			break;

		__skb_queue_tail(release, *skb);
		ssv6xxx_ng_ampdu_retry_unlink(tid, *skb);
		*skb = NULL;
		INC_PKT_SN(head);
		tid->aggr_pkt_num--;
		if (info->ampdu_tx_status == SSV6XXX_NG_AMPDU_ST_DROPPED)
			tid->mib_discard_counter++;
	} while (1);

	tid->ssv_baw_head = head;
}

/*
 * Vendor _mark_skb_retry(): RETRY until SSV_AMPDU_retry_counter_max, then
 * DROPPED. The retry bit is set on the first retry only.
 */
static int ssv6xxx_ng_ampdu_mark_retry(struct ssv6xxx_ng_skb_info *info,
				       struct sk_buff *skb)
{
	if (info->mpdu_retry_counter < SSV6XXX_NG_AMPDU_RETRY_MAX) {
		if (info->mpdu_retry_counter == 0) {
			struct ieee80211_hdr *hdr = ssv6xxx_ng_ampdu_mpdu_hdr(skb);

			hdr->frame_control |=
				cpu_to_le16(IEEE80211_FCTL_RETRY);
		}
		info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_RETRY;
		info->mpdu_retry_counter++;
		return 1;
	}

	info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_DROPPED;
	return 0;
}

/*
 * True when @skb is already linked in the TID's retry queue.
 *
 * collect_retry() copies frames there without removing them from the BA
 * window, so a frame that send_retry() left queued (aggregate full, no
 * memory, no tailroom) is still in both. Tailing it again on a later round
 * would link the same skb twice and cycle the queue - skb_queue_len() and
 * skb_dequeue() then never terminate, under the queue lock. Skipping the
 * already-linked frames keeps the single-link invariant; send_retry() picks
 * them up from the queue on its next round.
 */
static bool ssv6xxx_ng_ampdu_retry_linked(struct ssv6xxx_ng_ampdu_tid *tid,
					  struct sk_buff *skb)
{
	struct sk_buff *pos;

	skb_queue_walk(&tid->retry_queue, pos) {
		if (pos == skb)
			return true;
	}

	return false;
}

/* Vendor _collect_retry_frames(): move every RETRY MPDU to the retry queue. */
static int ssv6xxx_ng_ampdu_collect_retry(struct ssv6xxx_ng_ampdu_tid *tid)
{
	u16 ssn, head, end;
	int num_retry = 0;

	head = tid->ssv_baw_head;
	ssn = head;
	if (ssn == SSV6XXX_NG_ILLEGAL_SN)
		return 0;

	end = (u16)((head + SSV6XXX_NG_BA_WINDOW) % SSV6XXX_NG_SN_MAX);
	do {
		struct sk_buff *skb = INDEX_PKT_BY_SSN(tid, ssn);
		struct ssv6xxx_ng_skb_info *info;

		if (!skb)
			break;

		info = ssv6xxx_ng_skb_info(skb);
		/* Already queued by an earlier round: never re-link. */
		if (info->ampdu_tx_status == SSV6XXX_NG_AMPDU_ST_RETRY &&
		    !ssv6xxx_ng_ampdu_retry_linked(tid, skb)) {
			__skb_queue_tail(&tid->retry_queue, skb);
			tid->mib_retry_counter++;
			num_retry++;
		}
		INC_PKT_SN(ssn);
	} while (ssn != end);

	return num_retry;
}

/*
 * Fill the tx status rate chain with the ladder the firmware says it tried
 * (stashed by the NO-BA handler); false when there is no valid stash - the
 * caller falls back to one attempt at the rate the frame was queued with.
 */
static bool ssv6xxx_ng_ampdu_fill_tried_rates(struct sk_buff *skb);

/* Vendor _flush_release_queue(): report released MPDUs, no mutex held. */
static void ssv6xxx_ng_ampdu_flush_release(struct ssv6xxx_ng_dev *d,
					   struct sk_buff_head *release)
{
	struct sk_buff *skb;

	while ((skb = __skb_dequeue(release))) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
		struct ssv6xxx_ng_skb_info *skb_info = ssv6xxx_ng_skb_info(skb);
		bool done = skb_info->ampdu_tx_status == SSV6XXX_NG_AMPDU_ST_DONE;

		skb_pull(skb, SSV6XXX_NG_AMPDU_DELIM_LEN);
		ieee80211_tx_info_clear_status(info);
		/*
		 * clear_status() wipes only the rate counts (idx/flags survive):
		 * minstrel_ht_txstat_valid() treats count == 0 as invalid, so an
		 * empty count leaves the per-rate statistics empty and the rate
		 * controller stuck at the initial rate (measured on hardware:
		 * MCS 0 with -25 dBm).
		 *
		 * An acked MPDU reports one attempt at the rate it was queued
		 * with (the firmware's internal retries before the BlockAck are
		 * not visible per MPDU). A failed MPDU reports the ladder the
		 * firmware says it actually tried (perf-plan.md item 1.2, from
		 * the NO-BA event): minstrel_ht then charges the real attempts
		 * with no success, which is what moves the rate down.
		 */
		if (done) {
			info->status.rates[0].count = 1;
			info->flags |= IEEE80211_TX_STAT_ACK;
		} else if (!ssv6xxx_ng_ampdu_fill_tried_rates(skb)) {
			info->status.rates[0].count = 1;
		}
		info->flags |= IEEE80211_TX_STAT_AMPDU;
		info->status.ampdu_len = 1;
		info->status.ampdu_ack_len = done ? 1 : 0;

		ieee80211_tx_status_ni(d->hw, skb);
	}
}

/*
 * Fill the tx status rate chain with the ladder the firmware says it tried
 * (stashed by the NO-BA handler); false when there is no valid stash - the
 * caller falls back to one attempt at the rate the frame was queued with.
 */
static bool ssv6xxx_ng_ampdu_fill_tried_rates(struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ssv6xxx_ng_skb_info *skb_info = ssv6xxx_ng_skb_info(skb);
	unsigned int i;

	if (!READ_ONCE(skb_info->tried_valid))
		return false;

	WRITE_ONCE(skb_info->tried_valid, false);

	for (i = 0; i < SSV62XX_TX_MAX_RATES; i++) {
		const struct ssv62xx_tx_rate *tr = &skb_info->tried[i];
		struct ieee80211_tx_rate *rate = &info->status.rates[i];
		u8 idx;
		u16 tx_flags;

		if (tr->data_rate < 0 || !tr->count)
			break;
		/*
		 * The tx status rate chain carries IEEE80211_TX_RC_* flags:
		 * the firmware rate index maps through the dedicated TX
		 * mapping - the RX_* mirror would encode HT as USE_RTS_CTS
		 * and drop MCS, and minstrel_ht would charge the attempt to
		 * the wrong (legacy) group.
		 */
		if (!ssv6xxx_ng_rate_hw_to_tx((u8)tr->data_rate, &idx,
					       &tx_flags))
			break;
		rate->idx = idx;
		rate->flags = tx_flags;
		rate->count = tr->count;
	}

	return !!info->status.rates[0].count;
}

/* ------------------------------------------------------------------------ */
/* Send                                                                     */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ssv6200_ampdu_add_txinfo_and_send_HCI(): the descriptor is built by
 * the shared TX path (so header parsing, queue mapping and duration
 * arithmetic cannot drift), then forced into the A-MPDU shape.
 */
static bool ssv6xxx_ng_ampdu_add_txinfo(struct ssv6xxx_ng_dev *d,
					struct sk_buff *ampdu)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
	struct ssv6200_tx_desc *tx_desc;

	/*
	 * A container without a station or without an MPDU has no header to
	 * parse and no WSID to program: refuse it instead of building a
	 * descriptor out of uninitialised bytes (the pre-allocated
	 * cur_ampdu_pkt starts exactly like that).
	 */
	if (hdr->sta_idx == SSV6XXX_NG_STA_IDX_NONE || !hdr->mpdu_num) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: refusing a container "
			"with sta_idx %u and %u MPDUs\n", hdr->sta_idx,
			hdr->mpdu_num);
		return false;
	}

	/*
	 * skb->head holds the aggregate header here, not a skb_info, and the
	 * 802.11 header sits behind the first MPDU's delimiter: this is the
	 * A-MPDU variant of the descriptor filler.
	 */
	skb_push(ampdu, d->sh.tx_desc_len);
	ssv6xxx_ng_tx_update_desc_ampdu(d, ampdu);

	tx_desc = ssv6xxx_ng_tx_desc(ampdu);
	tx_desc->tx_report = 1;
	tx_desc->aggregation = 1;
	/* No leading frame: AMPDU_HAS_LEADING_FRAME is not defined. */
	tx_desc->RSVD_1 = 1;
	tx_desc->ack_policy = 0x01;

	/*
	 * The vendor forces RTS/CTS on an A-MPDU only when mac80211 did not ask
	 * for protection AND the aggregate is worth it: rts_threshold off, or
	 * the frame longer than the threshold (ssv6xxx_update_txinfo()). The
	 * single-MPDU path never sends CTS-to-self either - fill_desc()
	 * upgrades IEEE80211_TX_RC_USE_CTS_PROTECT to RTS/CTS exactly like
	 * ssv6xxx_update_txinfo() does.
	 *
	 * Order matters: the protection flag must be set BEFORE the per-slot
	 * durations are computed (vendor: ssv6xxx_add_txinfo() fills the
	 * descriptor, ssv6xxx_update_txinfo() flips do_rts_cts and only then
	 * calls ssv6xxx_set_frame_duration(rc_params)), so the RTS/CTS exchange
	 * is part of rts_cts_nav / frame_consume_time.
	 */
	if (!tx_desc->do_rts_cts &&
	    (d->hw->wiphy->rts_threshold == (u32)-1 ||
	     (u32)(ampdu->len - d->sh.tx_desc_len) >
		     d->hw->wiphy->rts_threshold)) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(ampdu);

		info->control.rates[0].flags |= IEEE80211_TX_RC_USE_RTS_CTS;
		tx_desc->do_rts_cts = IEEE80211_TX_RC_USE_RTS_CTS;
	}

	/* Now the per-slot durations, with the protection taken into account. */
	ssv6xxx_ng_tx_desc_set_ampdu_rates(ampdu, tx_desc);

	return true;
}

/*
 * Drop a container that cannot be turned into a descriptor: detach whatever
 * MPDUs it holds (marked failed, they never reached the air) and free the
 * container. The caller delivers @release to mac80211 AFTER dropping
 * d->ampdu_mutex - ieee80211_tx_status*() is never called with it held.
 */
static void ssv6xxx_ng_ampdu_drop_container(struct sk_buff *ampdu,
					    struct sk_buff_head *release)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
	struct sk_buff *mpdu;

	while ((mpdu = __skb_dequeue(&hdr->mpdu_q))) {
		struct ssv6xxx_ng_skb_info *info = ssv6xxx_ng_skb_info(mpdu);

		info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_DROPPED;
		__skb_queue_tail(release, mpdu);
	}
	dev_kfree_skb_any(ampdu);
}

static void ssv6xxx_ng_ampdu_send(struct ssv6xxx_ng_dev *d,
				  struct sk_buff *ampdu, u32 flags)
{
	struct ssv6200_tx_desc *tx_desc = ssv6xxx_ng_tx_desc(ampdu);

	if (ssv6xxx_ng_hci_enqueue(d, ampdu, tx_desc->txq_idx, flags) < 0)
		ieee80211_free_txskb(d->hw, ampdu);
}

/* ------------------------------------------------------------------------ */
/* Aggregation                                                              */
/* ------------------------------------------------------------------------ */

/*
 * Vendor _queue_early_ampdu(): park the finished aggregate, count its MPDUs
 * against the AC and stop that queue at the upper watermark.
 */
static void ssv6xxx_ng_ampdu_queue_early(struct ssv6xxx_ng_dev *d,
					 struct ssv6xxx_ng_ampdu_tid *tid,
					 struct sk_buff *ampdu)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(ampdu);

	__skb_queue_tail(&tid->early_aggr_ampdu_q, ampdu);
	tid->early_aggr_skb_num += skb_queue_len(&hdr->mpdu_q);

	if (tid->early_aggr_skb_num >= SSV6XXX_NG_AMPDU_FC_UPPER)
		ssv6xxx_ng_tx_flow_control(d, d->tx.hw_txqid[tid->ac], true);
}

/*
 * Vendor _flush_early_ampdu_q(): send parked aggregates in order, but only
 * while the whole aggregate still fits in the BA window.
 */
static u32 ssv6xxx_ng_ampdu_flush_early(struct ssv6xxx_ng_dev *d,
					struct ssv6xxx_ng_ampdu_tid *tid)
{
	u32 flushed = 0;
	struct sk_buff_head *q = &tid->early_aggr_ampdu_q;

	while (skb_queue_len(q)) {
		struct sk_buff *head = skb_peek(q);
		struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(head);
		u32 aggr_num = skb_queue_len(&hdr->mpdu_q);

		if ((SSV6XXX_NG_BA_WINDOW - tid->aggr_pkt_num) < aggr_num) {
			SSV6XXX_NG_STAT_INC(d, ba_win_full);
			break;
		}

		if (!ssv6xxx_ng_ampdu_sync_window(d, tid, head, false)) {
			SSV6XXX_NG_STAT_INC(d, ba_win_blocked);
			break;
		}

		head = __skb_dequeue(q);
		tid->early_aggr_skb_num -= aggr_num;

		if (tid->early_aggr_skb_num <= SSV6XXX_NG_AMPDU_FC_LOWER)
			ssv6xxx_ng_tx_flow_control(d,
						   d->tx.hw_txqid[tid->ac],
						   false);

		/*
		 * One line per aggregate, i.e. per drain round under load:
		 * ratelimited, since the console printer cannot absorb a
		 * per-aggregate line rate and the printk blocks the drain
		 * that keeps the bus busy. The first aggregates of a burst
		 * still show the size and the window occupancy.
		 */
		dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: ampdu: tid %u sent "
				    "aggregate: %u MPDUs, %u bytes, ssn %u..%u, "
				    "window %u/%u\n",
				    tid->tidno, aggr_num, head->len, hdr->first_sn,
				    hdr->ssn[hdr->mpdu_num - 1], tid->aggr_pkt_num,
				    SSV6XXX_NG_BA_WINDOW);

		ssv6xxx_ng_ampdu_send(d, head, SSV6XXX_NG_HCI_TAIL_NO_FC);
		flushed++;
	}

	return flushed;
}

/*
 * Vendor _aggr_ampdu_tx_q(): fill cur_ampdu_pkt from the TID queue up to
 * MAX_AGGR_NUM MPDUs / max_size bytes, move it to the early queue when it is
 * full - or when it is the only thing in flight and the hardware queue is
 * empty (the vendor's "aggregate in time" rule) - and then try to send.
 */
static void ssv6xxx_ng_ampdu_aggr(struct ssv6xxx_ng_dev *d,
				  struct ssv6xxx_ng_ampdu_tid *tid,
				  struct sk_buff_head *release)
{
	struct sk_buff *ampdu = tid->cur_ampdu_pkt;

	while (skb_queue_len(&tid->ampdu_skb_tx_queue)) {
		struct ssv6xxx_ng_ampdu_hdr *hdr;
		struct sk_buff *mpdu;
		u32 aggr_len;
		bool full = false;

		if (!ampdu) {
			ampdu = ssv6xxx_ng_ampdu_alloc(d, tid, 0);
			if (!ampdu)
				break;
			tid->cur_ampdu_pkt = ampdu;
		}

		hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
		aggr_len = skb_queue_len(&hdr->mpdu_q);

		do {
			mpdu = skb_peek(&tid->ampdu_skb_tx_queue);
			if (!mpdu)
				break;
			if ((mpdu->len + hdr->size) > hdr->max_size) {
				full = true;
				break;
			}
			__skb_dequeue(&tid->ampdu_skb_tx_queue);
			if (!ssv6xxx_ng_ampdu_put_mpdu(d, ampdu, mpdu)) {
				/*
				 * Orphaned by the tailroom bail: already
				 * dequeued from the TID queue and delimited,
				 * so nobody else owns it - complete it as
				 * dropped instead of leaking it.
				 */
				ssv6xxx_ng_skb_info(mpdu)->ampdu_tx_status =
					SSV6XXX_NG_AMPDU_ST_DROPPED;
				tid->mib_discard_counter++;
				__skb_queue_tail(release, mpdu);
			}
		} while (++aggr_len < ssv6xxx_ng_max_aggr_num());

		if (full && !aggr_len) {
			/*
			 * The head MPDU does not fit even an empty container, so
			 * it can never be aggregated. Dequeue and drop it: leaving
			 * it there made the outer loop allocate and free a
			 * container for the same frame forever, on the ordered
			 * workqueue and holding ampdu_mutex - RX delivery and TX
			 * status would queue behind a silent livelock. (Today no
			 * MPDU can be that large: A-MSDU TX is not advertised. The
			 * guard is what keeps that assumption from being load-
			 * bearing.) The container stays allocated for the next one.
			 */
			mpdu = __skb_dequeue(&tid->ampdu_skb_tx_queue);
			if (!mpdu)
				break;
			dev_err_ratelimited(d->dev, "ssv6xxx_ng: ampdu: tid %u "
				"MPDU of %u bytes cannot fit an aggregate "
				"(%u max), dropped\n", tid->tidno, mpdu->len,
				hdr->max_size);
			ssv6xxx_ng_skb_info(mpdu)->ampdu_tx_status =
				SSV6XXX_NG_AMPDU_ST_DROPPED;
			tid->mib_discard_counter++;
			__skb_queue_tail(release, mpdu);
			continue;
		}

		if (full || aggr_len >= ssv6xxx_ng_max_aggr_num() ||
		    (aggr_len > 0 &&
		     skb_queue_len(&tid->early_aggr_ampdu_q) == 0 &&
		     tid->ssv_baw_head == SSV6XXX_NG_ILLEGAL_SN &&
		     ssv6xxx_ng_skb_q_empty(d, ampdu))) {
			if (!ssv6xxx_ng_ampdu_add_txinfo(d, ampdu))
				ssv6xxx_ng_ampdu_drop_container(ampdu,
								release);
			else
				ssv6xxx_ng_ampdu_queue_early(d, tid, ampdu);
			tid->cur_ampdu_pkt = ampdu = NULL;
		}

		ssv6xxx_ng_ampdu_flush_early(d, tid);
	}
}

/*
 * Vendor _aggr_retry_mpdu(), with one deviation: build one aggregate out of
 * the retry queue and dequeue the MPDUs the window head has already moved
 * past (DROPPED) instead of leaving them at the queue head.
 */
static struct sk_buff *
ssv6xxx_ng_ampdu_aggr_retry(struct ssv6xxx_ng_dev *d,
			    struct ssv6xxx_ng_ampdu_tid *tid,
			    struct sk_buff_head *retry_queue,
			    struct sk_buff_head *release,
			    u32 max_aggr_len)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr;
	struct sk_buff *ampdu, *mpdu;
	u16 head = tid->ssv_baw_head;
	u32 total = 0;
	u32 i;

	if (head == SSV6XXX_NG_ILLEGAL_SN || !skb_queue_len(retry_queue))
		return NULL;

	ampdu = ssv6xxx_ng_ampdu_alloc(d, tid, max_aggr_len);
	if (!ampdu)
		return NULL;

	hdr = ssv6xxx_ng_ampdu_hdr(ampdu);

	for (i = 0; i < tid->agg_num_max; i++) {
		struct ieee80211_hdr *mpdu_hdr;
		u16 mpdu_sn, diff;
		u32 new_total;

		mpdu = skb_peek(retry_queue);
		if (!mpdu)
			break;

		mpdu_hdr = ssv6xxx_ng_ampdu_mpdu_hdr(mpdu);
		mpdu_sn = (u16)(le16_to_cpu(mpdu_hdr->seq_ctrl) >> 4);
		diff = ssv6xxx_ng_sn_diff(head, mpdu_sn);

		if (diff > 0 && diff <= tid->ssv_baw_size) {
			struct ssv6xxx_ng_skb_info *info;

			/*
			 * Deviation from the vendor (_aggr_retry_mpdu()): the
			 * vendor marks the frame DROPPED with skb_peek() and
			 * leaves it at the head of the retry queue. It is then
			 * stuck there forever - every later send_retry() stops
			 * on it, so retrying is dead for the TID - and once the
			 * window has released it, the queue head is a freed skb.
			 * Dequeue and complete it instead; the window slot, when
			 * it is still this frame's, goes with it (nothing else
			 * walks back past the head to complete it).
			 */
			mpdu = __skb_dequeue(retry_queue);
			info = ssv6xxx_ng_skb_info(mpdu);

			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u dropping "
				"ssn %u past head %u\n", tid->tidno, mpdu_sn,
				head);
			info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_DROPPED;
			tid->mib_discard_counter++;
			if (INDEX_PKT_BY_SSN(tid, mpdu_sn) == mpdu) {
				INDEX_PKT_BY_SSN(tid, mpdu_sn) = NULL;
				if (tid->aggr_pkt_num)
					tid->aggr_pkt_num--;
			}
			__skb_queue_tail(release, mpdu);
			continue;
		}

		new_total = total + mpdu->len;
		if (new_total > hdr->max_size)
			break;

		total = new_total;
		mpdu = __skb_dequeue(retry_queue);
		if (!ssv6xxx_ng_ampdu_put_mpdu(d, ampdu, mpdu)) {
			/*
			 * Orphaned by the tailroom bail: already dequeued
			 * from the retry queue and delimited, so nobody else
			 * owns it - complete it as dropped instead of leaking
			 * it (and undo the total, or the next frame would be
			 * measured against space it never took).
			 */
			total -= mpdu->len;
			ssv6xxx_ng_skb_info(mpdu)->ampdu_tx_status =
				SSV6XXX_NG_AMPDU_ST_DROPPED;
			tid->mib_discard_counter++;
			__skb_queue_tail(release, mpdu);
			continue;
		}
		tid->mib_retry_counter++;
	}

	tid->mib_aggr_retry_counter++;

	if (!hdr->mpdu_num) {
		dev_kfree_skb_any(ampdu);
		return NULL;
	}

	return ampdu;
}

/*
 * Vendor ssv6200_ampdu_send_retry(): re-send the retry queue as aggregates at
 * the head of the hardware queue. When the lowest rate cannot be aggregated
 * any more (ampdu_max_transmit_length[] == 0, i.e. minstrel dropped to a
 * legacy rate) the MPDUs go out unaggregated instead.
 */
static void ssv6xxx_ng_ampdu_send_retry(struct ssv6xxx_ng_dev *d,
					struct ssv6xxx_ng_ampdu_tid *tid,
					struct sk_buff_head *release)
{
	struct sk_buff *retry_skb;
	u16 lowest_rate;
	u32 max_aggr_len;

	if (!skb_queue_len(&tid->retry_queue))
		return;

	retry_skb = skb_peek(&tid->retry_queue);
	lowest_rate = ssv6xxx_ng_skb_info(retry_skb)->lowest_rate;
	max_aggr_len = ssv6xxx_ng_ampdu_max_tx_len((u8)lowest_rate);

	if (max_aggr_len) {
		u32 cur_max = ssv6xxx_ng_ampdu_max_container(d);

		if (max_aggr_len >= cur_max)
			max_aggr_len = cur_max;

		while (skb_queue_len(&tid->retry_queue)) {
			struct ssv6xxx_ng_skb_info *info;
			struct sk_buff *ampdu;

			retry_skb = skb_peek(&tid->retry_queue);
			if (!retry_skb)
				break;
			info = ssv6xxx_ng_skb_info(retry_skb);
			info->lowest_rate = lowest_rate;

			ampdu = ssv6xxx_ng_ampdu_aggr_retry(d, tid,
							    &tid->retry_queue,
							    release,
							    max_aggr_len);
			if (!ampdu) {
				dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u "
					"retry aggregation stopped\n",
					tid->tidno);
				return;
			}
			if (!ssv6xxx_ng_ampdu_add_txinfo(d, ampdu)) {
				ssv6xxx_ng_ampdu_drop_container(ampdu, release);
				return;
			}
			ssv6xxx_ng_ampdu_sync_window(d, tid, ampdu, true);
			ssv6xxx_ng_ampdu_send(d, ampdu,
					      SSV6XXX_NG_HCI_HEAD_NO_FC);
		}
		return;
	}

	/*
	 * Legacy rate: the firmware refuses aggregates for these MPDUs.
	 *
	 * The vendor re-sends them one at a time, which is not safe here:
	 * collect_retry() leaves the frame in the BA window (the vendor's
	 * _sync_ampdu_pkt_arr() re-installs it there), and a single MPDU
	 * completed through tx_status_done() is freed by mac80211 - the window
	 * slot would keep pointing at freed memory for the next ba_walk(),
	 * expire() or release_frames(). Handing these sequence numbers out
	 * outside the BlockAck agreement is also what flush_tid_detach()
	 * refuses to do: the peer has been told they belong to it.
	 *
	 * Drop them instead, exactly like an MPDU past the retry limit: the
	 * DROPPED status lets release_frames() retire them at the window head,
	 * which clears the slot and completes the skb through the one path
	 * that owns it. The branch is unreachable today (lowest_rate comes from
	 * an HT-only rate in tx_handler()), so nothing the driver would
	 * otherwise deliver is lost.
	 */
	while ((retry_skb = __skb_dequeue_tail(&tid->retry_queue)))
		ssv6xxx_ng_skb_info(retry_skb)->ampdu_tx_status =
			SSV6XXX_NG_AMPDU_ST_DROPPED;
}

/*
 * Vendor ssv6xxx_ampdu_sent(): every MPDU of an aggregate that reached SDIO
 * is SENT and carries the timestamp the BA timeout is measured from.
 */
void ssv6xxx_ng_ampdu_sent(struct ssv6xxx_ng_dev *d, struct sk_buff *ampdu)
{
	struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(ampdu);
	struct ssv6xxx_ng_ampdu_tid *tid = hdr->ampdu_tid;
	unsigned long now = jiffies;
	unsigned int i;

	if (!tid)
		return;

	mutex_lock(&d->ampdu_mutex);
	if (!ssv6xxx_ng_tid_operational(tid)) {
		/*
		 * The session stopped while the aggregate was on its way to
		 * the chip. tx_stop() already completed every MPDU it found in
		 * the window, the queues and the half-built containers - and
		 * this aggregate's MPDUs were installed in the window before it
		 * reached the SDIO write, so they are among them. Completing
		 * them again from hdr->mpdu_q would be a double free.
		 *
		 * Complete only what the window still owns: the pointer check
		 * against the window slot never dereferences an skb the window
		 * no longer holds (its memory may already be gone), and whatever
		 * it does still hold is completed exactly once and removed from
		 * the window. Normally the window is empty here and this is the
		 * vendor behaviour (ssv6xxx_ampdu_sent() just returns).
		 */
		struct sk_buff_head owned;
		struct sk_buff *mpdu;

		skb_queue_head_init(&owned);
		for (i = 0; i < hdr->mpdu_num; i++) {
			u16 ssn = hdr->ssn[i];
			struct sk_buff **slot = &INDEX_PKT_BY_SSN(tid, ssn);

			if (!*slot)
				continue;
			__skb_queue_tail(&owned, *slot);
			*slot = NULL;
			if (tid->aggr_pkt_num)
				tid->aggr_pkt_num--;
		}
		mutex_unlock(&d->ampdu_mutex);

		while ((mpdu = __skb_dequeue(&owned))) {
			skb_pull(mpdu, SSV6XXX_NG_AMPDU_DELIM_LEN);
			ieee80211_tx_info_clear_status(IEEE80211_SKB_CB(mpdu));
			/* Rate counts for the rate controller; see flush_release(). */
			IEEE80211_SKB_CB(mpdu)->status.rates[0].count = 1;
			/*
			 * Not delivered here: this runs from the HCI drain,
			 * which also serves the RX read stage (d->rx_wq) and
			 * may not call mac80211 - the frames join the singles
			 * on d->tx_status and ssv6xxx_ng_tx_done_work()
			 * delivers them on the ordered workqueue (it is queued
			 * by ssv6xxx_ng_tx_status_done() right after us).
			 */
			skb_queue_tail(&d->tx_status, mpdu);
		}
		return;
	}

	/*
	 * This runs from the HCI drain, i.e. on the frame that just reached
	 * SDIO. Trace it: "NO BA ... in state 1" means this never ran for that
	 * aggregate, which is a different bug from "the peer did not answer".
	 * One line per aggregate on the drain path, so ratelimited: the state
	 * itself is readable from the following BA / no-BA lines.
	 */
	dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: ampdu: tid %u mark %u MPDUs "
			    "SENT (ssn %u..%u)\n", tid->tidno, hdr->mpdu_num,
			    hdr->mpdu_num ? hdr->ssn[0] : 0,
			    hdr->mpdu_num ? hdr->ssn[hdr->mpdu_num - 1] : 0);

	for (i = 0; i < hdr->mpdu_num; i++) {
		u16 ssn = hdr->ssn[i];
		struct sk_buff *mpdu = INDEX_PKT_BY_SSN(tid, ssn);
		struct ssv6xxx_ng_skb_info *info;

		if (!mpdu) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u ssn %u is "
				"a NULL MPDU\n", tid->tidno, ssn);
			continue;
		}
		if (ssv6xxx_ng_ampdu_mpdu_ssn(mpdu) != ssn) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u ssn %u "
				"does not match MPDU %u\n", tid->tidno, ssn,
				ssv6xxx_ng_ampdu_mpdu_ssn(mpdu));
			continue;
		}
		info = ssv6xxx_ng_skb_info(mpdu);
		info->aggr_timestamp = now;
		info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_SENT;
	}
	mutex_unlock(&d->ampdu_mutex);
}

/* ------------------------------------------------------------------------ */
/* BA / NO-BA / timeout                                                     */
/* ------------------------------------------------------------------------ */

/*
 * Vendor _ba_map_walker(): walk the sequence numbers the firmware listed,
 * resolve each to a bitmap bit and mark the MPDU DONE (bit set) or RETRY.
 */
static u32 ssv6xxx_ng_ampdu_ba_walk(struct ssv6xxx_ng_dev *d,
				    struct ssv6xxx_ng_ampdu_tid *tid,
				    u32 start_ssn, u32 sn_bit_map[2],
				    struct ampdu_ba_notify_data *ba,
				    u32 *acked_num)
{
	u32 ssn = ba->seq_no[0];
	u32 word_idx = ~0u, bit_idx = ~0u;
	bool found = ssv6xxx_ng_ssn_to_bit_idx(start_ssn, ssn, &word_idx,
					      &bit_idx);
	bool first_found = found;
	u32 aggr_num = 0;
	u32 acked = 0;
	u32 retries = 0;
	u32 beyond_n = 0;
	bool beyond = false;
	int i = 0;

	while (i < SSV6XXX_NG_AGGR_NUM_MAX && ssn < SSV6XXX_NG_SN_MAX) {
		u32 cur_ssn;
		struct sk_buff *skb = INDEX_PKT_BY_SSN(tid, ssn);
		struct ssv6xxx_ng_skb_info *info;

		aggr_num++;
		if (!skb) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u BA lists "
				"ssn %u, window empty there\n", tid->tidno,
				ssn);
		} else if (ssv6xxx_ng_ampdu_mpdu_ssn(skb) != ssn) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u BA lists "
				"ssn %u, window holds %u\n", tid->tidno, ssn,
				ssv6xxx_ng_ampdu_mpdu_ssn(skb));
		} else {
			info = ssv6xxx_ng_skb_info(skb);
			if (found && (sn_bit_map[word_idx] & BIT(bit_idx))) {
				if (info->ampdu_tx_status !=
				    SSV6XXX_NG_AMPDU_ST_SENT)
					dev_dbg(d->dev, "ssv6xxx_ng: ampdu: "
						"tid %u BA acks MPDU in state "
						"%u\n", tid->tidno,
						info->ampdu_tx_status);
				info->ampdu_tx_status =
					SSV6XXX_NG_AMPDU_ST_DONE;
				acked++;
			} else {
				/*
				 * Counted locally and added once per BA: on
				 * 32-bit ARM an atomic64_t inc is a hashed
				 * spinlock with IRQs off, and this runs once
				 * per MPDU of the block ack (up to 24).
				 */
				retries++;
				if (beyond)
					beyond_n++;
				ssv6xxx_ng_ampdu_mark_retry(info, skb);
			}
		}

		cur_ssn = ssn;
		if (++i >= SSV6XXX_NG_AGGR_NUM_MAX)
			break;
		ssn = ba->seq_no[i];
		if (ssn >= SSV6XXX_NG_SN_MAX)
			break;

		beyond = false;
		if (first_found) {
			found = ssv6xxx_ng_inc_bit_idx(cur_ssn, ssn, &word_idx,
						       &bit_idx);
			/*
			 * Vendor "idx error 2" (_ba_map_walker()):
			 * inc_bit_idx() normalises with a single subtraction,
			 * so a distance >= 64 (an SSN outside the BA window)
			 * returns true with bit_idx >= 32 or word_idx == 2.
			 * Using either would read past sn_bit_map[2] or shift
			 * UB (on ARM: shift mod 32 -> wrong bit). The vendor
			 * invalidates `found` here; do the same.
			 */
			if (found && (word_idx >= 2 || bit_idx >= 32)) {
				dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: ampdu: "
					"tid %u BA idx out of range (%u -> %u): "
					"BA ssn %u, listed %u..%u (entry %d), "
					"window head %u, in flight %u\n",
					tid->tidno, cur_ssn, ssn, start_ssn,
					ba->seq_no[0], ba->seq_no[i - 1], i,
					tid->ssv_baw_head, tid->aggr_pkt_num);
				found = false;
				beyond = true;
			}
			if (!found)
				dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u "
					"BA out of order (%u -> %u)\n",
					tid->tidno, cur_ssn, ssn);
		} else {
			found = ssv6xxx_ng_ssn_to_bit_idx(start_ssn, ssn,
							  &word_idx, &bit_idx);
			first_found = found;
		}
	}

	if (acked_num)
		*acked_num = acked;

	SSV6XXX_NG_STAT_ADD(d, ba_retry, retries);
	SSV6XXX_NG_STAT_ADD(d, ba_beyond, beyond_n);

	return aggr_num;
}

/* Vendor _check_timeout(): expire SENT MPDUs at the window head. */
static u32 ssv6xxx_ng_ampdu_expire(struct ssv6xxx_ng_dev *d,
				   struct ssv6xxx_ng_ampdu_tid *tid)
{
	u16 ssn, head, end;
	u32 has_retry = 0;
	unsigned long now = jiffies;

	head = tid->ssv_baw_head;
	ssn = head;
	if (ssn == SSV6XXX_NG_ILLEGAL_SN)
		return 0;

	end = (u16)((head + SSV6XXX_NG_BA_WINDOW) % SSV6XXX_NG_SN_MAX);
	do {
		struct sk_buff *skb = INDEX_PKT_BY_SSN(tid, ssn);
		struct ssv6xxx_ng_skb_info *info;
		unsigned long timeout;

		if (!skb)
			break;

		info = ssv6xxx_ng_skb_info(skb);
		timeout = info->aggr_timestamp +
			  msecs_to_jiffies(SSV6XXX_NG_BA_WAIT_TIMEOUT_MS);

		/*
		 * A frame that is not SENT must NOT stop the walk. It used to
		 * `break` here, which is a livelock: a frame already marked
		 * RETRY (or re-sent and marked SENT again with a fresh
		 * timestamp) kept the whole window from ever expiring, so the
		 * MPDU stayed in RETRY forever while send_retry() re-queued it
		 * over and over - "mark 1 MPDUs SENT" repeating every 800 ms for
		 * the same SSN and the hardware counters frozen.
		 *
		 * Skip it and keep looking; only the head's own state gates
		 * releasing, and _release_frames() handles that.
		 */
		if (info->ampdu_tx_status != SSV6XXX_NG_AMPDU_ST_SENT ||
		    time_before(now, timeout)) {
			INC_PKT_SN(ssn);
			continue;
		}

		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u ssn %u timed out "
			"after %ums (retry %u)\n", tid->tidno, ssn,
			jiffies_to_msecs(now - info->aggr_timestamp),
			info->mpdu_retry_counter);
		has_retry += ssv6xxx_ng_ampdu_mark_retry(info, skb);
		INC_PKT_SN(ssn);
	} while (ssn != end);

	tid->timestamp = now;

	return has_retry;
}

/*
 * The vendor's post-BA sequence (_postprocess_BA()): collect the retries,
 * re-send them, push out early aggregates and report the released MPDUs.
 */
static void ssv6xxx_ng_ampdu_postprocess(struct ssv6xxx_ng_dev *d,
					 struct ssv6xxx_ng_ampdu_tid *tid,
					 bool timeout_check)
{
	struct sk_buff_head release;

	if (!ssv6xxx_ng_tid_operational(tid))
		return;

	skb_queue_head_init(&release);

	mutex_lock(&d->ampdu_mutex);

	/*
	 * Exactly ONE collect+send pass, as in the vendor: _check_timeout() and
	 * _process_rx_q()/_postprocess_BA() each call the pair once.
	 *
	 * Running it twice in the same round is a real bug: collect_retry()
	 * does not remove the MPDU from the BA window (the vendor leaves it
	 * there and _sync_ampdu_pkt_arr(retry = true) re-installs it), so a
	 * second pass picks the same skbs -- still marked RETRY -- out of the
	 * window again and puts them into a second aggregate carrying the same
	 * sequence numbers. The peer then loses the block-ack agreement: it
	 * drops the duplicates, no BlockAck comes back, the frames time out and
	 * the window ends up empty (head 65535).
	 */
	if (timeout_check)
		ssv6xxx_ng_ampdu_expire(d, tid);

	ssv6xxx_ng_ampdu_collect_retry(tid);
	ssv6xxx_ng_ampdu_send_retry(d, tid, &release);
	ssv6xxx_ng_ampdu_flush_early(d, tid);
	ssv6xxx_ng_ampdu_release_frames(d, tid, &release);

	mutex_unlock(&d->ampdu_mutex);

	ssv6xxx_ng_ampdu_flush_release(d, &release);
}

/*
 * Vendor ssv6200_ampdu_BA_handler(): the BlockAck the firmware hands up after
 * the hardware already used it. The BA frame sits at skb->data +
 * SSV6XXX_RX_DESC_LEN and the notification block (wsid, tried rates, per-MPDU
 * sequence numbers) trails the frame, still inside skb->len.
 */
void ssv6xxx_ng_ampdu_ba_handler(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	struct ssv6xxx_ng_ampdu_blockack *ba_frame;
	struct ampdu_ba_notify_data *notify;
	struct ssv6xxx_ng_ampdu_tid *tid;
	struct ssv6xxx_ng_sta *priv;
	u32 ssn, aggr_num, acked = 0;
	u32 sn_bit_map[2];
	u16 tid_ssn;
	u8 tid_no;

	if (skb->len < SSV6XXX_RX_DESC_LEN +
		       sizeof(struct ssv6xxx_ng_ampdu_blockack)) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: short BA (%u bytes)\n",
			skb->len);
		goto drop;
	}

	ba_frame = (struct ssv6xxx_ng_ampdu_blockack *)(skb->data +
						       SSV6XXX_RX_DESC_LEN);
	tid_ssn = le16_to_cpu(ba_frame->tid_frag_ssn);
	ssn = SSV6XXX_NG_BA_SSN(tid_ssn);
	tid_no = SSV6XXX_NG_BA_TID(tid_ssn);
	sn_bit_map[0] = le32_to_cpu(ba_frame->ba_sn_bit_map[0]);
	sn_bit_map[1] = le32_to_cpu(ba_frame->ba_sn_bit_map[1]);

	/* Match the transmitter address against the station slots. */
	priv = ssv6xxx_ng_find_sta(d, ba_frame->ta);
	if (!priv) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: BA from unconnected %pM\n",
			ba_frame->ta);
		goto drop;
	}
	if (tid_no >= SSV6XXX_NG_WMM_TID_NUM)
		goto drop;

	tid = &priv->ampdu_tid[tid_no];
	if (!ssv6xxx_ng_tid_operational(tid)) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: BA for stopped tid %u\n",
			tid_no);
		goto drop;
	}

	/*
	 * Vendor parity (AMPDU_BA_FRAME_LEN, and skb->len still includes the
	 * RX descriptor here): a frame of AMPDU_BA_FRAME_LEN bytes or less
	 * carries no notification block. A bare BA response (descriptor +
	 * 34-byte frame = 50 bytes) must be dropped, not parsed: the "notify"
	 * read below would then come from inside the frame itself (bitmap
	 * tail + FCS) and feed the window walk with garbage. skb->len > 68
	 * also guarantees the trailing block fits, so no second check is
	 * needed.
	 */
	if (skb->len <= SSV6XXX_NG_AMPDU_BA_FRAME_LEN) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: bare BA (%u bytes, no "
			"notification block)\n", skb->len);
		goto drop;
	}

	notify = (struct ampdu_ba_notify_data *)(skb->data + skb->len -
						 sizeof(*notify));

	mutex_lock(&d->ampdu_mutex);
	tid->mib_ba_counter++;
	aggr_num = ssv6xxx_ng_ampdu_ba_walk(d, tid, ssn, sn_bit_map, notify,
					    &acked);
	mutex_unlock(&d->ampdu_mutex);
	SSV6XXX_NG_STAT_ADD(d, ba_mpdus, aggr_num);
	SSV6XXX_NG_STAT_ADD(d, ba_acked, acked);

	/*
	 * One line per BlockAck received, i.e. per aggregate acknowledged on
	 * the TX path: ratelimited. ba_mpdus/ba_acked/ba_retry in debugfs
	 * carry the totals the log drops.
	 */
	dev_dbg_ratelimited(d->dev, "ssv6xxx_ng: ampdu: tid %u BA ssn %u: %u "
			    "MPDUs, %u acked\n", tid_no, ssn, aggr_num, acked);

	ssv6xxx_ng_ampdu_postprocess(d, tid, false);

drop:
	dev_kfree_skb_any(skb);
}

/*
 * BlockAckReq: the peer asks us for a BA the hardware generates on its own, so
 * only the retry bookkeeping is refreshed here. mac80211 still receives the
 * frame (rx.c passes it up) and releases the reorder buffer with it.
 */
void ssv6xxx_ng_ampdu_bar_handler(struct ssv6xxx_ng_dev *d,
				  struct sk_buff *skb)
{
	struct ssv6xxx_ng_ampdu_blockack *bar;
	struct ssv6xxx_ng_ampdu_tid *tid;
	struct ssv6xxx_ng_sta *priv;
	u16 tid_ssn;
	u8 tidno;

	if (skb->len < SSV6XXX_RX_DESC_LEN +
		       sizeof(struct ssv6xxx_ng_ampdu_blockack))
		return;

	bar = (struct ssv6xxx_ng_ampdu_blockack *)(skb->data +
						   SSV6XXX_RX_DESC_LEN);
	tid_ssn = le16_to_cpu(bar->tid_frag_ssn);

	/*
	 * The firmware appends the notification block to the frame; rx.c still
	 * has to hand the BAR to mac80211, so drop it here (the same rule and
	 * the same trim the vendor applies to BA responses).
	 */
	if (skb->len > SSV6XXX_NG_AMPDU_BA_FRAME_LEN)
		skb_trim(skb, skb->len - sizeof(struct ampdu_ba_notify_data));

	priv = ssv6xxx_ng_find_sta(d, bar->ta);
	if (!priv)
		return;

	tidno = SSV6XXX_NG_BA_TID(tid_ssn);
	if (tidno >= SSV6XXX_NG_WMM_TID_NUM)
		return;

	tid = &priv->ampdu_tid[tidno];

	dev_dbg(d->dev, "ssv6xxx_ng: ampdu: BAR %pM tid %u ssn %u (head %u, "
		"%u MPDUs in flight)\n", bar->ta, tidno,
		SSV6XXX_NG_BA_SSN(tid_ssn), tid->ssv_baw_head,
		tid->aggr_pkt_num);
}

/*
 * Vendor ssv6200_ampdu_no_BA_handler(): the firmware gave up waiting for a
 * BA and lists the sequence numbers it sent without one. Every SENT MPDU in
 * that list becomes RETRY (or DROPPED once the retry budget is spent).
 */
void ssv6xxx_ng_ampdu_no_ba_handler(struct ssv6xxx_ng_dev *d,
				    struct sk_buff *skb)
{
	struct cfg_host_event *host_event;
	struct ampdu_ba_notify_data *notify;
	struct ieee80211_hdr *hdr;
	struct ssv6xxx_ng_ampdu_tid *tid;
	struct ssv6xxx_ng_sta *priv;
	u16 tidno, aggr_num = 0;
	u16 asked_rate = 0xffff;
	int i;

	/*
	 * The header must be complete: frame_control *and* the 2-byte QoS
	 * control field that ieee80211_get_qos_ctl() reads below (a 24-byte
	 * 802.11 header ends right before it).
	 */
	if (skb->len < sizeof(*host_event) + sizeof(*notify) +
		       sizeof(*hdr) + 2) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: short NO BA event (%u)\n",
			skb->len);
		goto drop;
	}

	host_event = (struct cfg_host_event *)skb->data;
	notify = (struct ampdu_ba_notify_data *)&host_event->dat[0];
	hdr = (struct ieee80211_hdr *)(notify + 1);

	if (!ieee80211_is_data_qos(hdr->frame_control)) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: NO BA without QoS header\n");
		goto drop;
	}

	tidno = (u16)(*ieee80211_get_qos_ctl(hdr) & 0x000f);

	priv = ssv6xxx_ng_find_sta(d, hdr->addr1);
	if (!priv) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: NO BA to unconnected %pM\n",
			hdr->addr1);
		goto drop;
	}
	if (tidno >= SSV6XXX_NG_WMM_TID_NUM)
		goto drop;

	tid = &priv->ampdu_tid[tidno];
	if (!ssv6xxx_ng_tid_operational(tid))
		goto drop;

	mutex_lock(&d->ampdu_mutex);
	/*
	 * The rate the aggregate was queued with: read while the window is
	 * mutex-protected - the skb a window slot points at can be completed
	 * and freed by a concurrent ampdu_tx_stop() the moment the mutex is
	 * dropped, so nothing in the window may be dereferenced after it.
	 */
	{
		struct sk_buff *first = INDEX_PKT_BY_SSN(tid, notify->seq_no[0]);

		if (first && ssv6xxx_ng_ampdu_mpdu_ssn(first) ==
			     notify->seq_no[0])
			asked_rate = ssv6xxx_ng_skb_info(first)->lowest_rate;
	}
	for (i = 0; i < SSV6XXX_NG_AGGR_NUM_MAX; i++) {
		u32 ssn = notify->seq_no[i];
		struct sk_buff *mpdu;
		struct ssv6xxx_ng_skb_info *info;

		if (ssn >= SSV6XXX_NG_SN_MAX)
			break;
		aggr_num++;

		mpdu = INDEX_PKT_BY_SSN(tid, ssn);
		if (!mpdu || ssv6xxx_ng_ampdu_mpdu_ssn(mpdu) != ssn) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u NO BA lists "
				"unmatched ssn %u\n", tidno, ssn);
			continue;
		}

		info = ssv6xxx_ng_skb_info(mpdu);
		if (info->ampdu_tx_status == SSV6XXX_NG_AMPDU_ST_SENT) {
			/*
			 * Stash the ladder the firmware says it actually tried:
			 * when the retry budget exhausts this MPDU is DROPPED and
			 * released, and the tx status must charge the real attempts
			 * (perf-plan.md item 1.2), not one fake attempt.
			 */
			memcpy(info->tried, notify->tried_rates,
			       sizeof(info->tried));
			WRITE_ONCE(info->tried_valid, true);
			ssv6xxx_ng_ampdu_mark_retry(info, mpdu);
		} else
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u NO BA for "
				"ssn %u in state %u\n", tidno, ssn,
				info->ampdu_tx_status);
	}
	mutex_unlock(&d->ampdu_mutex);

	{
		/*
		 * What the firmware actually put on air without a BlockAck: the
		 * tried rates it used and the sequence numbers it listed. This is
		 * the only visibility into the on-air aggregate when neither a
		 * SOC_EVT_RC_AMPDU_REPORT nor an rx control frame arrives.
		 */
		char seq[SSV6XXX_NG_AGGR_NUM_MAX * 6 + 1];
		size_t off = 0;
		int k;

		seq[0] = 0;
		for (k = 0; k < SSV6XXX_NG_AGGR_NUM_MAX && off < sizeof(seq) - 8;
		     k++) {
			if (notify->seq_no[k] >= SSV6XXX_NG_SN_MAX)
				break;
			off += scnprintf(seq + off, sizeof(seq) - off, " %u",
					 notify->seq_no[k]);
		}

		{
			/*
			 * What we asked for vs what the firmware says it tried.
			 * They must match: this driver builds rc_params[] from the
			 * rate mac80211 picked (slot 0 == the same drate). A
			 * mismatch means the chip is retrying at rates of its own,
			 * which no host-side rate controller can account for - the
			 * only case in which the vendor rc_params machinery would
			 * buy something over minstrel_ht. (asked_rate was captured
			 * under the mutex above; the window must not be read
			 * unlocked.)
			 */
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u no BA for %u "
				"MPDUs: asked %u, firmware tried %d/%d/%d%s, "
				"seq:%s\n", tidno, aggr_num, asked_rate,
				notify->tried_rates[0].data_rate,
				notify->tried_rates[1].data_rate,
				notify->tried_rates[2].data_rate,
				(asked_rate != 0xffff &&
				 asked_rate !=
				 (u16)notify->tried_rates[0].data_rate) ?
				" (MISMATCH: chip retries on its own)" : "",
				seq);
		}
	}

	ssv6xxx_ng_ampdu_postprocess(d, tid, false);

drop:
	dev_kfree_skb_any(skb);
}

/* ------------------------------------------------------------------------ */
/* Delayed work: flush, timeout, report fallback                            */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ssv6xxx_ampdu_flush(): push a half-filled cur_ampdu_pkt into the
 * early queue and send what can be sent. The vendor does this from its tx_task
 * loop; here the delayed work does, so a partially filled aggregate does not
 * wait indefinitely for the next frame.
 */
u32 ssv6xxx_ng_ampdu_flush(struct ssv6xxx_ng_dev *d)
{
	u32 flushed = 0;
	struct sk_buff_head release;
	unsigned int s, t;

	skb_queue_head_init(&release);

	mutex_lock(&d->ampdu_mutex);

	for (s = 0; s < SSV_RC_MAX_STA; s++) {
		struct ssv6xxx_ng_sta *priv;

		if (!d->sta[s].valid)
			continue;
		priv = &d->sta[s];

		for (t = 0; t < SSV6XXX_NG_WMM_TID_NUM; t++) {
			struct ssv6xxx_ng_ampdu_tid *tid = &priv->ampdu_tid[t];

			if (!ssv6xxx_ng_tid_operational(tid))
				continue;

			if (!skb_queue_len(&tid->early_aggr_ampdu_q) &&
			    tid->cur_ampdu_pkt) {
				struct ssv6xxx_ng_ampdu_hdr *hdr =
					ssv6xxx_ng_ampdu_hdr(
						tid->cur_ampdu_pkt);

				if (skb_queue_len(&hdr->mpdu_q)) {
					struct sk_buff *ampdu =
						tid->cur_ampdu_pkt;

					tid->cur_ampdu_pkt = NULL;
					if (!ssv6xxx_ng_ampdu_add_txinfo(d,
									 ampdu))
						ssv6xxx_ng_ampdu_drop_container(
							ampdu, &release);
					else
						ssv6xxx_ng_ampdu_queue_early(
							d, tid, ampdu);
				}
			}

			if (skb_queue_len(&tid->early_aggr_ampdu_q))
				flushed += ssv6xxx_ng_ampdu_flush_early(d, tid);
		}
	}

	mutex_unlock(&d->ampdu_mutex);

	/* Outside the mutex: mac80211 must never be called with it held. */
	ssv6xxx_ng_ampdu_flush_release(d, &release);

	return flushed;
}

/*
 * Vendor ssv6xxx_ampdu_check_timeout(): expire SENT MPDUs at the window head,
 * collect the retries and re-send them. The single-MPDU report fallback this
 * delayed work used to carry is gone with the report FIFO (pruned, §5.7):
 * singles complete on their SDIO write, so there is nothing to fall back for.
 */
void ssv6xxx_ng_ampdu_check_timeout(struct ssv6xxx_ng_dev *d)
{
	struct sk_buff_head release;
	unsigned int s, t;

	skb_queue_head_init(&release);

	mutex_lock(&d->ampdu_mutex);

	for (s = 0; s < SSV_RC_MAX_STA; s++) {
		if (!d->sta[s].valid)
			continue;

		for (t = 0; t < SSV6XXX_NG_WMM_TID_NUM; t++) {
			struct ssv6xxx_ng_ampdu_tid *tid =
				&d->sta[s].ampdu_tid[t];

			if (!ssv6xxx_ng_tid_operational(tid))
				continue;

			if (ssv6xxx_ng_ampdu_expire(d, tid)) {
				ssv6xxx_ng_ampdu_collect_retry(tid);
				ssv6xxx_ng_ampdu_send_retry(d, tid, &release);
			}
		}
	}

	mutex_unlock(&d->ampdu_mutex);

	/* Outside the mutex: mac80211 must never be called with it held. */
	ssv6xxx_ng_ampdu_flush_release(d, &release);
}

static bool ssv6xxx_ng_ampdu_any_operational(struct ssv6xxx_ng_dev *d)
{
	unsigned int s, t;

	for (s = 0; s < SSV_RC_MAX_STA; s++) {
		if (!d->sta[s].valid)
			continue;
		for (t = 0; t < SSV6XXX_NG_WMM_TID_NUM; t++) {
			if (ssv6xxx_ng_tid_operational(&d->sta[s].ampdu_tid[t]))
				return true;
		}
	}

	return false;
}

/* Vendor ssv6200_ampdu_delayed_work_callback_func(). */
void ssv6xxx_ng_ampdu_work(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(to_delayed_work(work),
						struct ssv6xxx_ng_dev,
						ampdu_work);

	if (!d->started || !d->ampdu_started)
		return;

	ssv6xxx_ng_ampdu_flush(d);
	ssv6xxx_ng_ampdu_check_timeout(d);

	/* Flushed aggregates and re-sent retries enqueued above kicked their
	 * own drain (hci_enqueue() -> hci_kick_work). */

	if (d->ampdu_started && ssv6xxx_ng_ampdu_any_operational(d))
		mod_delayed_work(d->wq, &d->ampdu_work,
				 msecs_to_jiffies(
					SSV6XXX_NG_AMPDU_TIMER_PERIOD_MS));
	else
		d->ampdu_started = false;
}

/* Arm the delayed work: only from TX_OPERATIONAL / RX_START. */
void ssv6xxx_ng_ampdu_arm(struct ssv6xxx_ng_dev *d)
{
	if (!(d->sh.cfg.hw_caps & SSV6200_HW_CAP_AMPDU_TX) &&
	    !(d->sh.cfg.hw_caps & SSV6200_HW_CAP_AMPDU_RX))
		return;

	d->ampdu_started = true;
	mod_delayed_work(d->wq, &d->ampdu_work,
			 msecs_to_jiffies(SSV6XXX_NG_AMPDU_TIMER_PERIOD_MS));
}

void ssv6xxx_ng_ampdu_disarm(struct ssv6xxx_ng_dev *d)
{
	d->ampdu_started = false;
	cancel_delayed_work_sync(&d->ampdu_work);
}

/*
 * Vendor _flush_mpdu(): when a TID cannot be aggregated any more (minstrel
 * dropped to a legacy rate, or mac80211 handed down a non-contiguous
 * sequence number) everything the TID still holds - window, retry queue, early
 * queue and the half-built aggregate - is handed out as single MPDUs and the
 * window is emptied. Without it the window head would sit on a sequence number
 * that is never in the window, and only the 800 ms timeout would notice.
 *
 * Runs with no mutex held; it takes ampdu_mutex to detach the frames.
 */

/*
 * Detach what has not been aggregated yet - the early queue and the container
 * being filled - into @singles and reset the aggregation bookkeeping.
 * Caller holds d->ampdu_mutex.
 *
 * The BA window (aggr_pkts[]) is deliberately left alone: those MPDUs
 * are already on air inside an aggregate, they own the sequence numbers
 * the peer has been told about, and re-sending them as single MPDUs
 * outside the BlockAck agreement makes the peer drop or mis-sequence
 * everything after them. The vendor never touches the window here
 * either; it lets the BA (or the 800 ms timeout) retire those frames.
 */
static void ssv6xxx_ng_ampdu_flush_tid_detach(struct ssv6xxx_ng_dev *d,
					      struct ssv6xxx_ng_ampdu_tid *tid,
					      struct sk_buff_head *singles)
{
	struct sk_buff *skb;
	u32 count = 0;

	lockdep_assert_held(&d->ampdu_mutex);

	while ((skb = __skb_dequeue(&tid->early_aggr_ampdu_q))) {
		struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(skb);
		struct sk_buff *mpdu;

		while ((mpdu = __skb_dequeue(&hdr->mpdu_q))) {
			__skb_queue_tail(singles, mpdu);
			count++;
		}
		dev_kfree_skb_any(skb);
	}
	if (tid->cur_ampdu_pkt) {
		struct ssv6xxx_ng_ampdu_hdr *hdr =
			ssv6xxx_ng_ampdu_hdr(tid->cur_ampdu_pkt);
		struct sk_buff *mpdu;

		while ((mpdu = __skb_dequeue(&hdr->mpdu_q))) {
			__skb_queue_tail(singles, mpdu);
			count++;
		}
		dev_kfree_skb_any(tid->cur_ampdu_pkt);
		tid->cur_ampdu_pkt = NULL;
	}

	/*
	 * The next frame has to be re-sequenced against the window head, which
	 * has moved on: forget the last number seen rather than refuse every
	 * following frame as "non contiguous".
	 */
	tid->early_aggr_skb_num = 0;
	tid->last_seqno = 0xffffffffu;

	dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u flushed %u not-yet-"
		"aggregated MPDUs as singles\n", tid->tidno, count);
}

/*
 * Strip the delimiter from the flushed MPDUs and hand them out as single
 * MPDUs through the normal TX path. Runs with no mutex held.
 */
static void ssv6xxx_ng_ampdu_send_singles(struct ssv6xxx_ng_dev *d,
					  struct sk_buff_head *singles)
{
	struct sk_buff *skb;

	while ((skb = skb_dequeue(singles))) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
		struct ssv6xxx_ng_ampdu_delimiter *delim =
			(struct ssv6xxx_ng_ampdu_delimiter *)skb->data;
		u32 orig_len = SSV6XXX_NG_DELIM_LEN_FIELD(delim);
		u32 txqid;

		skb_pull(skb, SSV6XXX_NG_AMPDU_DELIM_LEN);
		if (orig_len > SSV6XXX_NG_AMPDU_FCS_LEN &&
		    orig_len - SSV6XXX_NG_AMPDU_FCS_LEN <= skb->len)
			skb_trim(skb, orig_len - SSV6XXX_NG_AMPDU_FCS_LEN);
		info->flags &= ~IEEE80211_TX_CTL_AMPDU;

		skb_push(skb, d->sh.tx_desc_len);
		txqid = ssv6xxx_ng_tx_update_desc(d, skb);
		if (ssv6xxx_ng_hci_enqueue(d, skb, txqid, 0) < 0)
			ieee80211_free_txskb(d->hw, skb);
	}
}

static void ssv6xxx_ng_ampdu_flush_tid_singles(struct ssv6xxx_ng_dev *d,
					       struct ssv6xxx_ng_ampdu_tid *tid)
{
	struct sk_buff_head singles;

	skb_queue_head_init(&singles);

	mutex_lock(&d->ampdu_mutex);
	ssv6xxx_ng_ampdu_flush_tid_detach(d, tid, &singles);
	mutex_unlock(&d->ampdu_mutex);

	ssv6xxx_ng_ampdu_send_singles(d, &singles);
}

/* ------------------------------------------------------------------------ */
/* TX entry point                                                           */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ssv6200_ampdu_tx_handler(). Returns 1 when the frame was taken over,
 * 0 when it must go out as a single MPDU instead (no station, no session,
 * legacy rate, non-contiguous sequence number) and -1 when the frame was
 * consumed by a failure (skb_padto() freed it).
 */
int ssv6xxx_ng_ampdu_tx_handler(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	struct ssv6xxx_ng_skb_info *skb_info = ssv6xxx_ng_skb_info(skb);
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_tx_rate *drate = &info->control.rates[0];
	struct ssv6xxx_ng_sta *priv;
	struct ssv6xxx_ng_ampdu_tid *tid;
	struct sk_buff_head release;
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	u8 tidno, fw_drate, fw_crate;

	/*
	 * The station is the d->sta[] slot captured at .tx() time, not the
	 * maybe-gone mac80211 station.
	 */
	if (skb_info->sta_idx >= SSV_RC_MAX_STA ||
	    !d->sta[skb_info->sta_idx].valid ||
	    !ieee80211_is_data_qos(hdr->frame_control))
		return 0;

	priv = &d->sta[skb_info->sta_idx];
	/*
	 * A TID is a 4-bit field (0..15) while the per-TID state has one entry
	 * per EDCA-mapped TID (0..7). mac80211 masks the field for the frames
	 * it builds itself, but a frame injected with a raw QoS control field
	 * keeps it verbatim, and indexing ampdu_tid[] with 8..15 would run into
	 * the rest of the station slot.
	 */
	tidno = (u8)(*ieee80211_get_qos_ctl(hdr) & 0x000f);
	if (tidno >= SSV6XXX_NG_WMM_TID_NUM) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u out of range\n",
			tidno);
		return 0;
	}
	tid = &priv->ampdu_tid[tidno];
	if (!ssv6xxx_ng_tid_operational(tid))
		return 0;

	/*
	 * mac80211 hands the TID down in sequence. A gap means something went
	 * out unaggregated in between, which would leave a hole in the BA
	 * window: flush the TID instead of putting a non-contiguous SSN on air
	 * (the vendor refuses the frame for the same reason).
	 *
	 * last_seqno belongs to the TID state tx_start() and flush_tid_detach()
	 * reset under d->ampdu_mutex, so compare and update it there: a lost
	 * update makes the next frame look non-contiguous and collapses the
	 * whole TID into single MPDUs.
	 */
	{
		u32 skb_seqno = le16_to_cpu(hdr->seq_ctrl) >> 4;
		u32 last;
		bool contiguous;

		mutex_lock(&d->ampdu_mutex);
		last = tid->last_seqno;
		contiguous = last == 0xffffffffu ||
			     skb_seqno == NEXT_PKT_SN(last);
		if (contiguous) {
			tid->last_seqno = skb_seqno;
			tid->mib_pass_counter++;
		}
		mutex_unlock(&d->ampdu_mutex);

		if (!contiguous) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u non "
				"contiguous seq %u after %u\n", tidno,
				skb_seqno, last);
			ssv6xxx_ng_ampdu_flush_tid_singles(d, tid);
			return 0;
		}
	}

	fw_drate = ssv6xxx_ng_rate_ht_to_hw(
		(u8)drate->idx,
		!!(drate->flags & IEEE80211_TX_RC_SHORT_GI));
	fw_crate = ssv6xxx_ng_tx_control_rate_hw(info);

	/*
	 * Only HT data rates can carry an A-MPDU: ampdu_max_transmit_length[]
	 * is 0 for every legacy index and the firmware would refuse the
	 * aggregate. The vendor refuses through ssv6xxx_get_real_index() and
	 * flushes the TID the same way.
	 */
	skb_info->lowest_rate = fw_drate;
	if (!(drate->flags & IEEE80211_TX_RC_MCS) ||
	    !ssv6xxx_ng_ampdu_max_tx_len(fw_drate)) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u rate %u is not "
			"aggregatable\n", tidno, fw_drate);
		ssv6xxx_ng_ampdu_flush_tid_singles(d, tid);
		return 0;
	}

	ssv6xxx_ng_ampdu_build_ladder(fw_drate, fw_crate, skb_info->rates);

	skb_info->mpdu_retry_counter = 0;
	skb_info->ampdu_tx_status = SSV6XXX_NG_AMPDU_ST_NON_AMPDU;
	skb_info->ampdu_tx_final_retry_count = 0;
	skb_info->aggr_timestamp = 0;

	if (!ssv6xxx_ng_ampdu_add_delimiter(skb)) {
		/* skb_padto() already freed the frame. */
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: delimiter failed\n");
		return -1;
	}

	skb_queue_head_init(&release);

	mutex_lock(&d->ampdu_mutex);
	if (!ssv6xxx_ng_tid_operational(tid)) {
		/*
		 * The session stopped while the frame was being prepared. The
		 * delimiter is already on the frame, so hand it back exactly
		 * as it arrived: tx_drain() would otherwise fill the
		 * descriptor from a header four bytes past the 802.11 one.
		 */
		mutex_unlock(&d->ampdu_mutex);
		ssv6xxx_ng_ampdu_strip_delimiter(skb);
		return 0;
	}
	tid->ac = (u16)skb_get_queue_mapping(skb);
	__skb_queue_tail(&tid->ampdu_skb_tx_queue, skb);
	tid->timestamp = jiffies;
	ssv6xxx_ng_ampdu_aggr(d, tid, &release);
	mutex_unlock(&d->ampdu_mutex);

	/* Outside the mutex: mac80211 must never be called with it held. */
	ssv6xxx_ng_ampdu_flush_release(d, &release);

	return 1;
}

/* ------------------------------------------------------------------------ */
/* Single-MPDU firmware report                                              */
/* ------------------------------------------------------------------------ */

/*
 * Vendor ssv6xxx_rc_hw_rate_update_check() throttle: one reported MPDU per
 * SSV6XXX_NG_RC_REPORT_INTERVAL_MS and station, hardware WSIDs only (the
 * vendor gate `tx_desc->wsid < SSV_RC_MAX_HARDWARE_SUPPORT` in
 * ssv6xxx_tx_rate_update(): only hardware WSIDs are reported by the
 * firmware).
 */
bool ssv6xxx_ng_tx_report_wanted(struct ssv6xxx_ng_dev *d, u8 sta_idx,
				 __le16 fc)
{
	struct ssv6xxx_ng_sta *priv;
	unsigned long period = msecs_to_jiffies(SSV6XXX_NG_RC_REPORT_INTERVAL_MS);

	/*
	 * Vendor gate, ssv6xxx_update_txinfo() (smac/dev.c:2194): the report
	 * flag exists for the rate controller, so only data frames are ever
	 * marked (the vendor's `is_data_qos(fc) || is_data(fc)` is just
	 * is_data()). Management frames (auth/assoc, the association traffic)
	 * are never reported by the firmware and marking them broke
	 * association.
	 */
	if (!ieee80211_is_data(fc))
		return false;

	if (sta_idx >= SSV_RC_MAX_STA || !d->sta[sta_idx].valid)
		return false;
	priv = &d->sta[sta_idx];

	if (priv->hw_wsid < 0 ||
	    priv->hw_wsid >= SSV6XXX_NG_TX_REPORT_HW_WSID_MAX)
		return false;

	if (time_after(jiffies, priv->last_report + period)) {
		priv->last_report = jiffies;
		return true;
	}

	return false;
}

/*
 * Vendor SOC_EVT_RC_MPDU_REPORT consumer, REDUCED to diagnostics (perf-plan.md
 * item 1, revised): the vendor feeds this event to its RC PID (ssv_rc.c, not
 * ported) and completes the frame itself on the SDIO write
 * (_process_tx_done(), smac/dev.c:2116) - nothing is ever parked. An earlier
 * revision completed the parked frame here, which made the skb owned by the
 * report FIFO and the hardware queue at once and crashed in skb_dequeue()
 * writing to offset 0x4 on the next report (freed-skb-on-FIFO, 2025-06).
 * The event now only logs the firmware's view of the last marked MPDU; the
 * honest per-single feedback for minstrel_ht is tracked in todo.md.
 */
void ssv6xxx_ng_rc_mpdu_report(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	struct cfg_host_event *host_event;
	struct firmware_rate_control_report_data *report;
	struct ssv6xxx_ng_sta *priv = NULL;
	unsigned int s;

	if (skb->len < sizeof(*host_event) + sizeof(*report)) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: short MPDU report (%u)\n",
			skb->len);
		goto out;
	}

	host_event = (struct cfg_host_event *)skb->data;
	report = (struct firmware_rate_control_report_data *)&host_event->dat[0];

	for (s = 0; s < SSV_RC_MAX_STA; s++) {
		if (d->sta[s].valid && d->sta[s].hw_wsid == report->wsid) {
			priv = &d->sta[s];
			break;
		}
	}

	if (!priv) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: report for wsid %u with no "
			"station\n", report->wsid);
		goto out;
	}

	/*
	 * The firmware's view of the last report interval - interval counters,
	 * not a single MPDU. Measured on hardware (2026-12, `ampdu=0` uplink):
	 * over 48 reports in 2.385 s, `ampdu_len` == `ampdu_ack_len` 24..55,
	 * `rates[0].count` 0..8 above them, one report every ~51 ms (the 40 ms
	 * marking throttle plus scheduling) = 1798 MPDUs, 754 frames/s, ~10
	 * Mbit/s at the 1662 B/frame the bus counters report for the same
	 * session. When the traffic stops the same fields collapse to the
	 * keepalive's 1-2 frames every 10 s.
	 *
	 * The vendor reads them as a per-MPDU sample and cannot arbitrate:
	 * `ssv_rc.c:774-786` takes `rates[0].count` as attempts and
	 * `ampdu_ack_len` as acked, `ssv_ht_rc.c:563-604` does `attempts +=
	 * count * ampdu_len` but first overwrites `report_data->ampdu_len = 1`
	 * (ssv_ht_rc.c:561) for a MPDU report. Under that arithmetic this
	 * capture would be 48 frames in 2.4 s, i.e. 0.27 Mbit/s - two orders
	 * of magnitude below what the bus measured. The firmware (V7.6.0,
	 * 2017-11-06, newer than the 12978 build the vendor targets) changed
	 * the semantics under the vendor's PID, which is one more reason this
	 * driver feeds minstrel_ht from its own tx status and keeps the report
	 * as diagnostics.
	 *
	 * `ack_signal` stays undecoded: no consumer in the tree reads it
	 * (`report_data->ack_signal` appears only in the struct, and the
	 * vendor's own tx_info->status.ack_signal is the hardcoded 100 at
	 * smac/dev.c:2139), and its bytes are no dBm under any encoding - `2c
	 * de` constant across sessions, third byte 0x24 under load and 0x06
	 * idle, last byte 0.
	 */
	dev_dbg(d->dev, "ssv6xxx_ng: ampdu: RC report wsid %u (%pM): %u MPDUs, "
		"%u acked, %u attempts at rate %d, ack_signal 0x%08x\n",
		report->wsid, priv->addr, report->ampdu_len,
		report->ampdu_ack_len, report->rates[0].count,
		report->rates[0].data_rate, (u32)report->ack_signal);

out:
	dev_kfree_skb_any(skb);
}

/* ------------------------------------------------------------------------ */
/* BA session (RX) and ampdu_action                                         */
/* ------------------------------------------------------------------------ */

/* Vendor ssv6200_hw_set_rx_ba_session(). */
static void ssv6xxx_ng_ampdu_set_rx_session(struct ssv6xxx_ng_dev *d, bool on,
					    const u8 *ta, u16 tid, u16 ssn)
{
	if (!on) {
		ssv6xxx_ng_write_reg(d, ADR_BA_CTRL, 0x0);
		return;
	}

	ssv6xxx_ng_write_reg(d, ADR_BA_TA_0,
			     (u32)ta[0] | ((u32)ta[1] << 8) |
			     ((u32)ta[2] << 16) | ((u32)ta[3] << 24));
	ssv6xxx_ng_write_reg(d, ADR_BA_TA_1, (u32)ta[4] | ((u32)ta[5] << 8));
	ssv6xxx_ng_write_reg(d, ADR_BA_TID, tid);
	ssv6xxx_ng_write_reg(d, ADR_BA_ST_SEQ, ssn);
	ssv6xxx_ng_write_reg(d, ADR_BA_SB0, 0);
	ssv6xxx_ng_write_reg(d, ADR_BA_SB1, 0);
	ssv6xxx_ng_write_reg(d, ADR_BA_CTRL, 0xb);

	dev_dbg(d->dev, "ssv6xxx_ng: ampdu: ADR_BA_CTRL = 0x%08x (TA %pM tid "
		"%u ssn %u)\n", 0xb, ta, tid, ssn);
}

/* Disable the hardware BA block (RX session teardown / device stop). */
void ssv6xxx_ng_ampdu_rx_ba_ctrl(struct ssv6xxx_ng_dev *d, bool on)
{
	if (!on)
		ssv6xxx_ng_ampdu_set_rx_session(d, false, NULL, 0, 0);
}

/* Vendor ssv6200_ampdu_hw_init(): let the hardware check the delimiter CRC. */
int ssv6xxx_ng_ampdu_hw_init(struct ssv6xxx_ng_dev *d)
{
	u32 val = 0;
	int ret;

	if (!(d->sh.cfg.hw_caps & SSV6200_HW_CAP_AMPDU_TX))
		return 0;

	ret = ssv6xxx_ng_read_reg(d, ADR_MTX_MISC_EN, &val);
	if (ret)
		return ret;

	val |= (u32)1 << MTX_AMPDU_CRC_AUTO_SFT;
	ret = ssv6xxx_ng_write_reg(d, ADR_MTX_MISC_EN, val);
	if (ret)
		return ret;

	val = 0;
	ret = ssv6xxx_ng_read_reg(d, ADR_MTX_MISC_EN, &val);
	if (ret)
		return ret;

	dev_dbg(d->dev, "ssv6xxx_ng: ampdu: ADR_MTX_MISC_EN = 0x%08x, "
		"delimiter CRC auto-check %s\n", val,
		(val & MTX_AMPDU_CRC_AUTO_MSK) ? "set" : "clear");

	if (!(val & MTX_AMPDU_CRC_AUTO_MSK)) {
		dev_err(d->dev, "ssv6xxx_ng: ampdu: delimiter CRC auto-check "
			"did not stick (0x%08x)\n", val);
		return -EIO;
	}

	return 0;
}

static void ssv6xxx_ng_ampdu_tx_start(struct ssv6xxx_ng_dev *d,
				      struct ssv6xxx_ng_ampdu_tid *tid)
{
	struct sk_buff_head singles;
	unsigned int i;

	skb_queue_head_init(&singles);

	/*
	 * mac80211 always stops a session before starting it again, but do not
	 * trust that: a restarted session must not leak a half-built aggregate
	 * or stale window entries.
	 *
	 * The whole re-initialisation is under d->ampdu_mutex: ampdu_action()
	 * runs in mac80211's context while ampdu_work and the TX drain may be
	 * walking the same TID's queues under the mutex right now - an
	 * unlocked skb_queue_head_init()/window reset raced exactly that
	 * window. (Today the state machine saves us: a START only arrives
	 * after a STOP; the mutex makes it true by construction.)
	 */
	mutex_lock(&d->ampdu_mutex);

	if (tid->state != SSV6XXX_NG_AMPDU_STATE_STOP)
		ssv6xxx_ng_ampdu_flush_tid_detach(d, tid, &singles);

	tid->ssv_baw_head = SSV6XXX_NG_ILLEGAL_SN;
	skb_queue_head_init(&tid->ampdu_skb_tx_queue);
	skb_queue_head_init(&tid->early_aggr_ampdu_q);
	tid->early_aggr_skb_num = 0;
	skb_queue_head_init(&tid->retry_queue);
	for (i = 0; i < SSV6XXX_NG_BA_WINDOW; i++)
		tid->aggr_pkts[i] = NULL;
	tid->aggr_pkt_num = 0;
	tid->cur_ampdu_pkt = ssv6xxx_ng_ampdu_alloc(d, tid, 0);
	tid->last_seqno = 0xffffffffu;
	tid->state = SSV6XXX_NG_AMPDU_STATE_START;

	mutex_unlock(&d->ampdu_mutex);

	/* Outside the mutex: hci_enqueue() kicks its own drain. */
	ssv6xxx_ng_ampdu_send_singles(d, &singles);
}

static void ssv6xxx_ng_ampdu_tx_operation(struct ssv6xxx_ng_dev *d,
					  struct ssv6xxx_ng_ampdu_tid *tid,
					  u16 buf_size)
{
	mutex_lock(&d->ampdu_mutex);
	tid->agg_num_max = ssv6xxx_ng_max_aggr_num();
	tid->ssv_baw_size = SSV6XXX_NG_BA_WINDOW;
	if (buf_size && buf_size < tid->ssv_baw_size)
		tid->ssv_baw_size = buf_size;
	tid->state = SSV6XXX_NG_AMPDU_STATE_OPERATION;
	mutex_unlock(&d->ampdu_mutex);
}

static void ssv6xxx_ng_ampdu_tx_stop(struct ssv6xxx_ng_dev *d,
				     struct ssv6xxx_ng_ampdu_tid *tid)
{
	struct sk_buff_head release;
	struct sk_buff *skb;
	unsigned int i;

	if (tid->state == SSV6XXX_NG_AMPDU_STATE_STOP)
		return;

	/*
	 * One summary line per session: this is what tells a working A-MPDU
	 * from a silently non-aggregating one, so it is emitted whenever the
	 * session had any traffic at all.
	 */
	if (tid->mib_mpdu_counter || tid->mib_ampdu_counter)
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u stop: %u MPDUs in "
			"%u aggregates, %u retries (%u aggregate retries), "
			"%u BA, %u dropped, in flight %u\n", tid->tidno,
			tid->mib_mpdu_counter, tid->mib_ampdu_counter,
			tid->mib_retry_counter, tid->mib_aggr_retry_counter,
			tid->mib_ba_counter, tid->mib_discard_counter,
			tid->aggr_pkt_num);

	skb_queue_head_init(&release);

	mutex_lock(&d->ampdu_mutex);
	/*
	 * Same invariant as ampdu_tx_start()/ampdu_tx_operation() (2025-12
	 * audit, B3): the state transition happens under d->ampdu_mutex, so a
	 * concurrent BA walk / ampdu_sent() / drain never observes a torn
	 * transition. The unlocked read above is only an early-out; re-checked
	 * here.
	 */
	if (tid->state == SSV6XXX_NG_AMPDU_STATE_STOP) {
		mutex_unlock(&d->ampdu_mutex);
		return;
	}
	tid->state = SSV6XXX_NG_AMPDU_STATE_STOP;

	/* Vendor _clear_mpdu_q(): pull the delimiter and complete the MPDU. */
	while ((skb = skb_dequeue(&tid->ampdu_skb_tx_queue))) {
		skb_pull(skb, SSV6XXX_NG_AMPDU_DELIM_LEN);
		__skb_queue_tail(&release, skb);
	}
	/*
	 * The retry queue holds frames that are still installed in the BA
	 * window: collect_retry() moves them there without removing them from
	 * the window (only a re-send through send_retry() dequeues them), so
	 * the window loop below would complete the same skb a second time.
	 * Unlink only; a frame the window no longer holds (a past-head frame
	 * the retry aggregation dequeued and released) is completed
	 * here.
	 */
	while ((skb = skb_dequeue(&tid->retry_queue))) {
		if (INDEX_PKT_BY_SSN(tid,
				     ssv6xxx_ng_ampdu_mpdu_ssn(skb)) == skb)
			continue;

		skb_pull(skb, SSV6XXX_NG_AMPDU_DELIM_LEN);
		__skb_queue_tail(&release, skb);
	}
	while ((skb = __skb_dequeue(&tid->early_aggr_ampdu_q))) {
		struct ssv6xxx_ng_ampdu_hdr *hdr = ssv6xxx_ng_ampdu_hdr(skb);
		struct sk_buff *mpdu;

		while ((mpdu = __skb_dequeue(&hdr->mpdu_q))) {
			skb_pull(mpdu, SSV6XXX_NG_AMPDU_DELIM_LEN);
			__skb_queue_tail(&release, mpdu);
		}
		dev_kfree_skb_any(skb);
	}
	if (tid->cur_ampdu_pkt) {
		struct ssv6xxx_ng_ampdu_hdr *hdr =
			ssv6xxx_ng_ampdu_hdr(tid->cur_ampdu_pkt);
		struct sk_buff *mpdu;

		while ((mpdu = __skb_dequeue(&hdr->mpdu_q))) {
			skb_pull(mpdu, SSV6XXX_NG_AMPDU_DELIM_LEN);
			__skb_queue_tail(&release, mpdu);
		}
		dev_kfree_skb_any(tid->cur_ampdu_pkt);
		tid->cur_ampdu_pkt = NULL;
	}
	/* Whatever is still parked in the window is completed as well. */
	for (i = 0; i < SSV6XXX_NG_BA_WINDOW; i++) {
		struct sk_buff *mpdu = tid->aggr_pkts[i];

		if (!mpdu)
			continue;
		tid->aggr_pkts[i] = NULL;
		skb_pull(mpdu, SSV6XXX_NG_AMPDU_DELIM_LEN);
		__skb_queue_tail(&release, mpdu);
	}
	tid->aggr_pkt_num = 0;
	tid->ssv_baw_head = SSV6XXX_NG_ILLEGAL_SN;
	tid->early_aggr_skb_num = 0;

	mutex_unlock(&d->ampdu_mutex);

	/*
	 * Complete on the ordered workqueue, not here: this runs in mac80211's
	 * context (ampdu_action / ->stop teardown) and mac80211 forbids
	 * concurrent delivery. The frames go to d->tx_done and
	 * ssv6xxx_ng_tx_done_work() reports them in the one delivery context.
	 */
	ssv6xxx_ng_tx_complete_defer(d, &release);

	ssv6xxx_ng_tx_flow_control(d, d->tx.hw_txqid[tid->ac], false);
}

/* Vendor ssv6200_ampdu_action(). */
int ssv6xxx_ng_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_ampdu_params *params)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ieee80211_sta *sta = params->sta;
	struct ssv6xxx_ng_ampdu_tid *tid;
	u32 caps = d->sh.cfg.hw_caps;

	if (!sta)
		return -EINVAL;

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START:
		if (!(caps & SSV6200_HW_CAP_AMPDU_RX))
			return -EOPNOTSUPP;
		if (d->rx_ba_sessions >= SSV6XXX_NG_RX_BA_MAX_SESSIONS) {
			if (d->rx_ba_sta && d->rx_ba_sta != sta)
				return -EBUSY;
			if (d->rx_ba_sta == sta) {
				d->rx_ba_sessions--;
				ssv6xxx_ng_ampdu_set_rx_session(d, false, NULL, 0,
								0);
			}
		}

		d->rx_ba_sessions++;
		d->rx_ba_sta = sta;
		d->rx_ba_tid = (u8)params->tid;
		d->rx_ba_ssn = params->ssn;
		memcpy(d->rx_ba_ra, sta->addr, ETH_ALEN);

		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: RX session %pM tid %u ssn "
			"%u buffer %u\n", sta->addr, params->tid, params->ssn,
			params->buf_size);

		ssv6xxx_ng_ampdu_set_rx_session(d, true, sta->addr, params->tid,
						params->ssn);
		/* mac80211 expects the window it may use back. */
		params->ssn = d->rx_ba_ssn;
		params->buf_size = SSV6XXX_NG_BA_WINDOW;
		ssv6xxx_ng_ampdu_arm(d);
		return 0;

	case IEEE80211_AMPDU_RX_STOP:
		if (!(caps & SSV6200_HW_CAP_AMPDU_RX))
			return -EOPNOTSUPP;
		/*
		 * The hardware BA block belongs to the peer it was programmed
		 * with: a stop for anyone else (stale session, peer re-added)
		 * must not tear it down or uncount the live one.
		 */
		if (d->rx_ba_sta && d->rx_ba_sta != sta) {
			dev_dbg(d->dev, "ssv6xxx_ng: ampdu: RX stop for a peer "
				"without the session\n");
			return 0;
		}
		if (d->rx_ba_sessions)
			d->rx_ba_sessions--;
		if (!d->rx_ba_sessions)
			d->rx_ba_sta = NULL;
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: RX session %pM tid %u "
			"stopped\n", sta->addr, params->tid);
		ssv6xxx_ng_ampdu_set_rx_session(d, false, NULL, 0, 0);
		return 0;

	case IEEE80211_AMPDU_TX_START:
		if (!(caps & SSV6200_HW_CAP_AMPDU_TX))
			return -EOPNOTSUPP;
		tid = ssv6xxx_ng_tid_of(d, sta, (u8)params->tid);
		if (!tid)
			return -EINVAL;
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u start for %pM\n",
			params->tid, sta->addr);
		ssv6xxx_ng_ampdu_tx_start(d, tid);
		/*
		 * START_IMMEDIATE instead of the vendor's
		 * ieee80211_start_tx_ba_cb_irqsafe(): same effect, no callback
		 * race.
		 */
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;

	case IEEE80211_AMPDU_TX_STOP_CONT:
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		if (!(caps & SSV6200_HW_CAP_AMPDU_TX))
			return -EOPNOTSUPP;
		tid = ssv6xxx_ng_tid_of(d, sta, (u8)params->tid);
		if (!tid)
			return -EINVAL;
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u stop for %pM "
			"(action %d)\n", params->tid, sta->addr,
			params->action);
		ssv6xxx_ng_ampdu_tx_stop(d, tid);
		if (params->action == IEEE80211_AMPDU_TX_STOP_CONT) {
			/*
			 * The only stop callback this kernel exports. The AGENTS.md
			 * rule against the _irqsafe variants is about their old
			 * tasklet deferral; in 7.3.4
			 * ieee80211_stop_tx_ba_cb_irqsafe() defers through
			 * wiphy_work_queue (net/mac80211/agg-tx.c) - no tasklet, so
			 * the "no tasklet" rule is honoured (documented in spec.md
			 * §7).
			 */
			ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr,
							params->tid);
		}
		return 0;

	case IEEE80211_AMPDU_TX_OPERATIONAL:
		if (!(caps & SSV6200_HW_CAP_AMPDU_TX))
			return -EOPNOTSUPP;
		tid = ssv6xxx_ng_tid_of(d, sta, (u8)params->tid);
		if (!tid)
			return -EINVAL;
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: tid %u operational for "
			"%pM, buffer %u\n", params->tid, sta->addr,
			params->buf_size);
		ssv6xxx_ng_ampdu_tx_operation(d, tid, params->buf_size);
		ssv6xxx_ng_ampdu_arm(d);
		return 0;

	default:
		return -EOPNOTSUPP;
	}
}

/* ------------------------------------------------------------------------ */
/* Station / device life cycle                                              */
/* ------------------------------------------------------------------------ */

/* Vendor ssv6200_ampdu_tx_add_sta(). */
void ssv6xxx_ng_ampdu_sta_init(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_sta *priv)
{
	/* Same invariant as ampdu_init()/sta_fini(): never leave a NULL list
	 * head behind, so skip the memset() and go through sta_fini(). */
	ssv6xxx_ng_ampdu_sta_fini(d, priv);
}

/*
 * Stop every TID of a station and complete whatever the aggregate side still
 * holds.
 *
 * The caller passes the *slot* (d->sta[idx]), never sta->drv_priv: a drv_priv
 * whose idx was zeroed (or that mac80211 is tearing down) would point at a slot
 * that was never primed, and the skb_queue loops below would walk NULL list
 * heads. The slot is re-validated here anyway, because this runs from the
 * cfg80211 wiphy work in the middle of a disassociation.
 */
void ssv6xxx_ng_ampdu_release_priv(struct ssv6xxx_ng_dev *d,
				   struct ssv6xxx_ng_sta *priv)
{
	unsigned int i;

	if (!priv)
		return;

	/* Only a slot of this device is a valid target. */
	if (priv < &d->sta[0] || priv > &d->sta[SSV_RC_MAX_STA - 1]) {
		dev_dbg(d->dev, "ssv6xxx_ng: ampdu: release of a foreign slot "
			"%p\n", priv);
		return;
	}

	for (i = 0; i < SSV6XXX_NG_WMM_TID_NUM; i++)
		ssv6xxx_ng_ampdu_tx_stop(d, &priv->ampdu_tid[i]);

	/*
	 * Last station gone: nothing left to flush, so stop the timer instead
	 * of letting it expire once more into an empty device.
	 */
	if (!ssv6xxx_ng_ampdu_any_operational(d))
		d->ampdu_started = false;
}

/*
 * Return a station slot to the "empty but usable" state: every queue is a
 * valid empty sk_buff_head, every TID is STOP, no animation points at a
 * station. The slots live in zeroed device memory, so a plain memset() would
 * leave NULL list heads behind that skb_dequeue() writes into - rx_work can
 * deliver an event for a wsid long after the station is gone.
 */
void ssv6xxx_ng_ampdu_sta_fini(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_sta *priv)
{
	unsigned int t;

	/*
	 * sta_remove() runs concurrently with the TX drain (d->tx_wq) and the
	 * RX delivery (ordered wq); the slot is still `valid` here, so a
	 * descriptor fill can read it while this runs. Take the mutex the TID
	 * re-initialisation paths hold - the callers (probe, sta_add on an
	 * invalid slot, sta_remove) are all sleepable and none holds it yet.
	 */
	mutex_lock(&d->ampdu_mutex);
	priv->last_report = 0;

	for (t = 0; t < SSV6XXX_NG_WMM_TID_NUM; t++) {
		struct ssv6xxx_ng_ampdu_tid *tid = &priv->ampdu_tid[t];

		tid->tidno = t;
		tid->ac = 0;
		tid->state = SSV6XXX_NG_AMPDU_STATE_STOP;
		tid->ssv_baw_head = SSV6XXX_NG_ILLEGAL_SN;
		tid->ssv_baw_size = SSV6XXX_NG_BA_WINDOW;
		tid->agg_num_max = ssv6xxx_ng_max_aggr_num();
		tid->last_seqno = 0xffffffffu;
		tid->timestamp = 0;
		skb_queue_head_init(&tid->ampdu_skb_tx_queue);
		skb_queue_head_init(&tid->retry_queue);
		skb_queue_head_init(&tid->early_aggr_ampdu_q);
	}
	mutex_unlock(&d->ampdu_mutex);
}

int ssv6xxx_ng_ampdu_init(struct ssv6xxx_ng_dev *d)
{
	unsigned int s;

	mutex_init(&d->ampdu_mutex);
	INIT_DELAYED_WORK(&d->ampdu_work, ssv6xxx_ng_ampdu_work);
	d->rx_ba_sessions = 0;
	d->rx_ba_sta = NULL;
	d->ampdu_started = false;

	/*
	 * Every slot's queues must be valid before any station occupies one:
	 * the device struct is zeroed by ieee80211_alloc_hw(), i.e. list heads
	 * would be all-NULL and the first skb_dequeue() would write to offset
	 * 0x4. rx_work (SOC_EVT_RC_MPDU_REPORT, SOC_EVT_NO_BA) and the delayed
	 * work reach them by slot index, not only through a live station.
	 */
	for (s = 0; s < SSV_RC_MAX_STA; s++) {
		d->sta[s].valid = false;
		d->sta[s].idx = (int)s;
		d->sta[s].hw_wsid = -1;
		d->sta[s].addr[0] = 0;
		d->sta[s].beacon_rssi = 0;
		ssv6xxx_ng_ampdu_sta_fini(d, &d->sta[s]);
	}

	return 0;
}

void ssv6xxx_ng_ampdu_deinit(struct ssv6xxx_ng_dev *d)
{
	ssv6xxx_ng_ampdu_disarm(d);
}
