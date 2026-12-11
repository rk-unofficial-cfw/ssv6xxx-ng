// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - HCI: five hardware TX queues, resource accounting, interrupts
 *
 * The chip has five TX queues (0..3 = EDCA BK/BE/VI/VO, 4 = management). Each
 * frame is only handed to SDIO while the firmware reports free pages, free TX
 * IDs and room in that queue, which it publishes in ADR_TX_ID_ALL_INFO
 * (queues 0..3) and ADR_TX_ID_ALL_INFO2 (queue 4).
 *
 * The low-threshold build of the vendor driver (CONFIG_SSV_TX_LOWTHRESHOLD) is
 * the only configuration the shipped cfg selects and is what is implemented
 * here: a single SSV6XXX_INT_RESOURCE_LOW interrupt wakes TX, instead of one
 * interrupt per queue.
 *
 * Source: reference/ssv6xxx/hci/ssv_hci.c.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/ktime.h>
#include <linux/skbuff.h>

#include "ssv6xxx_ng.h"
#include "debugfs.h"
#include "hci.h"

/* ------------------------------------------------------------------------ */
/* Interrupt mask bookkeeping                                               */
/* ------------------------------------------------------------------------ */

/* @mask counts enabled bits, as the vendor's ctrl_hci->int_mask does; the
 * complement (1 = masked in the Fn1 INT_MASK register) is applied exactly
 * once, by ssv6xxx_ng_irq_mask_to_reg(). */
static void ssv6xxx_ng_hci_irq_setmask(struct ssv6xxx_ng_dev *d, u32 mask)
{
	/* Every mask writer holds hci_mutex; see ssv6xxx_ng_irq_setmask_nolock(). */
	lockdep_assert_held(&d->hci_mutex);
	ssv6xxx_ng_irq_setmask_nolock(d, ssv6xxx_ng_irq_mask_to_reg(mask));
}

static void ssv6xxx_ng_hci_irq_register(struct ssv6xxx_ng_dev *d, u32 irq_mask)
{
	unsigned long flags;
	u32 regval;

	mutex_lock(&d->hci_mutex);
	spin_lock_irqsave(&d->int_lock, flags);
	d->int_mask |= irq_mask;
	regval = d->int_mask;
	spin_unlock_irqrestore(&d->int_lock, flags);
	smp_mb();
	ssv6xxx_ng_hci_irq_setmask(d, regval);
	mutex_unlock(&d->hci_mutex);
}

/* ------------------------------------------------------------------------ */
/* Queue plumbing                                                           */
/* ------------------------------------------------------------------------ */

int ssv6xxx_ng_hci_enqueue(struct ssv6xxx_ng_dev *d, struct sk_buff *skb,
			   int txqid, u32 tx_flags)
{
	struct ssv6xxx_ng_hw_txq *hw_txq;
	int qlen;

	if (txqid < 0 || txqid >= SSV6XXX_NG_HW_TXQ_NUM) {
		dev_err(d->dev, "ssv6xxx_ng: hci: bad queue %d\n", txqid);
		return -EINVAL;
	}

	hw_txq = &d->hw_txq[txqid];

	if (tx_flags & SSV6XXX_NG_HCI_FLAGS_ENQUEUE_HEAD)
		skb_queue_head(&hw_txq->qhead, skb);
	else
		skb_queue_tail(&hw_txq->qhead, skb);

	qlen = skb_queue_len(&hw_txq->qhead);

	if (!(tx_flags & SSV6XXX_NG_HCI_FLAGS_NO_FLOWCTRL) &&
	    qlen >= hw_txq->max_qsize)
		ssv6xxx_ng_tx_flow_control(d, hw_txq->txq_no, true);

	/*
	 * Kick the drain: hci_do_tx() arms RESOURCE_LOW itself when it leaves
	 * frames queued (so a resource-starved leftover is retried when the
	 * firmware asserts it) and then drains the queues. Every producer
	 * kicks — mac80211 frames via tx_drain, A-MPDU flushes and BA-walk
	 * retries alike — so the TX path never depends on RX activity and the
	 * firmware assert is needed only for frames left queued on exhausted
	 * resources. The drain runs on
	 * the dedicated TX workqueue (d->tx_wq): it is SDIO I/O only and must
	 * not wait behind a mac80211 delivery on the ordered queue
	 * (perf-plan.md item 2).
	 */
	queue_work(d->tx_wq, &d->hci_kick_work);

	return qlen;
}

void ssv6xxx_ng_hci_txq_flush(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw_txq *hw_txq;
	struct sk_buff *skb;
	int txqid;

	for (txqid = 0; txqid < SSV6XXX_NG_HW_TXQ_NUM; txqid++) {
		hw_txq = &d->hw_txq[txqid];
		while ((skb = skb_dequeue(&hw_txq->qhead)))
			ieee80211_free_txskb(d->hw, skb);
	}
}

/* ------------------------------------------------------------------------ */
/* Command path (host commands are not resource checked)                    */
/* ------------------------------------------------------------------------ */

int ssv6xxx_ng_hci_send_cmd(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	int ret = ssv6xxx_ng_bus_write_skb(d, skb);

	if (ret)
		dev_err(d->dev, "ssv6xxx_ng: hci: command send failed %d\n",
			ret);

	return ret;
}

/* ------------------------------------------------------------------------ */
/* Resource check + transmit                                                */
/* ------------------------------------------------------------------------ */

static int ssv6xxx_ng_hci_read_resource(struct ssv6xxx_ng_dev *d,
					struct ssv6xxx_ng_hw_txq *hw_txq,
					struct ssv6xxx_ng_hw_resource *res)
{
	int ret;

	if (hw_txq->txq_no == SSV6XXX_NG_HW_TXQ_NUM - 1) {
		struct ssv6xxx_ng_hci_txq_info2 info2;

		ret = ssv6xxx_ng_read_reg(d, ADR_TX_ID_ALL_INFO2,
					  (u32 *)&info2);
		if (ret)
			return ret;

		if (info2.tx_use_page > SSV6XXX_NG_PAGE_TX_THRESHOLD ||
		    info2.tx_use_id > ssv6xxx_ng_tx_id_threshold()) {
			/* Rate-limited: repeated once per drain round while the
			 * firmware stays over the threshold.
			 */
			dev_err_ratelimited(d->dev, "ssv6xxx_ng: hci: firmware "
					    "reports pages %u ids %u\n",
					    info2.tx_use_page, info2.tx_use_id);
			return -EIO;
		}

		res->free_tx_page = SSV6XXX_NG_PAGE_TX_THRESHOLD -
				    info2.tx_use_page;
		res->free_tx_id = ssv6xxx_ng_tx_id_threshold() -
				  info2.tx_use_id;
		res->max_tx_frame[SSV6XXX_NG_HW_TXQ_NUM - 1] =
			SSV6XXX_NG_ID_MANAGER_QUEUE - info2.txq4_size;
		return 0;
	}

	{
		struct ssv6xxx_ng_hci_txq_info info;

		ret = ssv6xxx_ng_read_reg(d, ADR_TX_ID_ALL_INFO,
					  (u32 *)&info);
		if (ret)
			return ret;

		if (info.tx_use_page > SSV6XXX_NG_PAGE_TX_THRESHOLD ||
		    info.tx_use_id > ssv6xxx_ng_tx_id_threshold()) {
			/* Rate-limited: as above, one per drain round. */
			dev_err_ratelimited(d->dev, "ssv6xxx_ng: hci: firmware "
					    "reports pages %u ids %u\n",
					    info.tx_use_page, info.tx_use_id);
			return -EIO;
		}

		res->free_tx_page = SSV6XXX_NG_PAGE_TX_THRESHOLD -
				    info.tx_use_page;
		res->free_tx_id = ssv6xxx_ng_tx_id_threshold() -
				  info.tx_use_id;
		res->max_tx_frame[0] = SSV6XXX_NG_ID_AC_BK_OUT_QUEUE -
				       info.txq0_size;
		res->max_tx_frame[1] = SSV6XXX_NG_ID_AC_BE_OUT_QUEUE -
				       info.txq1_size;
		res->max_tx_frame[2] = SSV6XXX_NG_ID_AC_VI_OUT_QUEUE -
				       info.txq2_size;
		res->max_tx_frame[3] = SSV6XXX_NG_ID_AC_VO_OUT_QUEUE -
				       info.txq3_size;
		return 0;
	}
}

/*
 * Hand out the frames of one hardware queue, appending what reached SDIO to
 * @done. The completions are NOT delivered here: the caller holds the SDIO host
 * for the whole drain round, and ssv6xxx_ng_tx_status_done() takes
 * d->ampdu_mutex (through ampdu_sent()) - which would put the host claim above
 * ampdu_mutex in the lock order and make the ISR thread and the RX stage wait
 * on it. The caller completes @done once the host is released.
 */
static int ssv6xxx_ng_hci_xmit(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_hw_txq *hw_txq, int max_count,
			       struct ssv6xxx_ng_hw_resource *res,
			       u32 *budget, struct sk_buff_head *done)
{
	struct sk_buff *skb;
	int tx_count = 0, ret, page_count;

	for (tx_count = 0; tx_count < max_count; tx_count++) {
		if (!d->hci_start)
			break;

		skb = skb_dequeue(&hw_txq->qhead);
		if (!skb)
			break;

		page_count = skb->len + SSV6XXX_NG_ALLOC_RSVD;
		if (page_count & SSV6XXX_NG_HW_MMU_PAGE_MASK)
			page_count = (page_count >>
				      SSV6XXX_NG_HW_MMU_PAGE_SHIFT) + 1;
		else
			page_count >>= SSV6XXX_NG_HW_MMU_PAGE_SHIFT;

		if (page_count > SSV6XXX_NG_PAGE_TX_THRESHOLD / 2)
			dev_dbg(d->dev, "ssv6xxx_ng: hci: frame of %u bytes "
				"needs %d pages (limit %d)\n",
				skb->len, page_count,
				SSV6XXX_NG_PAGE_TX_THRESHOLD / 2);

		if (res->free_tx_page < (u32)page_count ||
		    res->free_tx_id <= 0 ||
		    res->max_tx_frame[hw_txq->txq_no] <= 0 ||
		    *budget < (u32)page_count) {
			/*
			 * Why this round stops here, logged only once the drain
			 * is already making no progress: the budget limit is
			 * the normal pacing path (tx_burst_pages) and fires
			 * every round under load, while pages/IDs/queue space
			 * are the firmware holding resources. Without this the
			 * drain gives up silently and dmesg shows the effect
			 * (frames queued, none written) but not the cause.
			 */
			if (d->tx.stall_since)
				dev_dbg(d->dev, "ssv6xxx_ng: hci: q%d held "
					"back: %u bytes need %d pages, have "
					"pages %u ids %d qleft %d budget %u\n",
					hw_txq->txq_no, skb->len, page_count,
					res->free_tx_page, res->free_tx_id,
					res->max_tx_frame[hw_txq->txq_no],
					*budget);
			skb_queue_head(&hw_txq->qhead, skb);
			break;
		}

		res->free_tx_page -= page_count;
		res->free_tx_id--;
		res->max_tx_frame[hw_txq->txq_no]--;
		*budget -= page_count;

		ret = ssv6xxx_ng_bus_write_skb(d, skb);
		if (ret) {
			/*
			 * Rate-limited: this fires once per frame attempt, and a
			 * bus that stops taking frames fails every attempt. The
			 * count is not lost - bus_write() already bumped
			 * frame_err_tx - and the stall probe below still reports
			 * the aftermath unratelimited.
			 */
			dev_err_ratelimited(d->dev, "ssv6xxx_ng: hci: frame "
					    "send failed %d\n", ret);
			/*
			 * Give the pages, the ID and the queue slot back: the
			 * frame never left, so keeping them spent would starve
			 * the rest of the round and make a busy queue look
			 * stalled to the stall detector.
			 */
			res->free_tx_page += page_count;
			res->free_tx_id++;
			res->max_tx_frame[hw_txq->txq_no]++;
			*budget += page_count;
			skb_queue_head(&hw_txq->qhead, skb);
			break;
		}

		skb_queue_tail(done, skb);
		hw_txq->tx_pkt++;
		SSV6XXX_NG_STAT_INC(d, tx_frames);

		/*
		 * Resume from the flow-control state, not from a per-queue copy
		 * of the last enqueue's flags: hw_txq->tx_flags was overwritten
		 * by every enqueue (aggregates pass NO_FLOWCTRL, single MPDUs
		 * do not), so whether a stopped queue was resumed depended on
		 * who had enqueued last. tx_flow_control() is a no-op when the
		 * queue is running.
		 */
		if (skb_queue_len(&hw_txq->qhead) < hw_txq->resum_thres)
			ssv6xxx_ng_tx_flow_control(d, hw_txq->txq_no, false);
	}

	return tx_count;
}

/*
 * Stall probe: one sample per second while the drain makes no progress with
 * frames still queued, so a card that has gone silent is still diagnosed.
 *
 * The drain tail alone cannot do this: it runs only when something kicks it
 * (an enqueue or a RESOURCE_LOW assert), and the failure it is meant to report
 * is precisely the one where the firmware stops asserting. On hardware
 * (2026-12) the drain stopped with 18 MPDUs queued and 0 frames written, the
 * card sent no beacon and no BA for the next 800 ms, and tx_stalls stayed 0:
 * the one dump that would have told a page leak from an ID leak never fired.
 *
 * The sample carries both raw words and their decoded fields. Repetition is
 * the point - the open question from 2025-11 is whether the counters still
 * move while the card is otherwise dead - so the probe re-arms itself, but
 * only SSV6XXX_NG_STALL_PROBES times per stall.
 */
#define SSV6XXX_NG_STALL_PROBES		10

static void ssv6xxx_ng_hci_stall_probe(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(work, struct ssv6xxx_ng_dev,
						stall_probe.work);
	struct ssv6xxx_ng_hci_txq_info info;
	struct ssv6xxx_ng_hci_txq_info2 info2;
	unsigned int q, queued[SSV6XXX_NG_HW_TXQ_NUM];
	bool busy = false;

	memset(&info, 0, sizeof(info));
	memset(&info2, 0, sizeof(info2));

	mutex_lock(&d->tx.drain_mutex);

	for (q = 0; q < SSV6XXX_NG_HW_TXQ_NUM; q++) {
		queued[q] = skb_queue_len(&d->hw_txq[q].qhead);
		busy = busy || queued[q];
	}

	/*
	 * Progress since arming (or a teardown): nothing to report, and no
	 * re-arm. Not a watchdog - it never resets anything, it only samples.
	 */
	if (!busy || !d->hci_start || !d->tx.stall_since) {
		d->tx.stall_since = 0;
		d->tx.stall_reported = false;
		mutex_unlock(&d->tx.drain_mutex);
		return;
	}

	SSV6XXX_NG_STAT_INC(d, tx_stalls);
	d->stall_probes++;

	ssv6xxx_ng_read_reg(d, ADR_TX_ID_ALL_INFO, (u32 *)&info);
	ssv6xxx_ng_read_reg(d, ADR_TX_ID_ALL_INFO2, (u32 *)&info2);

	dev_err(d->dev, "ssv6xxx_ng: hci: TX stalled %ums (probe %u/%u): "
		"pages %u/%u ids %u/%u txq0..3 %u/%u/%u/%u txq4 %u "
		"(id threshold %u)\n",
		jiffies_to_msecs(jiffies - d->tx.stall_since),
		d->stall_probes, SSV6XXX_NG_STALL_PROBES,
		info.tx_use_page, info2.tx_use_page,
		info.tx_use_id, info2.tx_use_id,
		info.txq0_size, info.txq1_size, info.txq2_size,
		info.txq3_size, info2.txq4_size,
		ssv6xxx_ng_tx_id_threshold());
	dev_err(d->dev, "ssv6xxx_ng: hci: backlog %u/%u/%u/%u/%u frames, "
		"hci_start %u\n", queued[0], queued[1], queued[2], queued[3],
		queued[4], d->hci_start);

	if (d->stall_probes >= SSV6XXX_NG_STALL_PROBES) {
		/* Bounded: stop sampling this stall until the queues move. */
		d->tx.stall_since = 0;
		d->tx.stall_reported = true;
		mutex_unlock(&d->tx.drain_mutex);
		dev_err(d->dev, "ssv6xxx_ng: hci: stall persists after %u "
			"samples, no further probes until the queues move\n",
			d->stall_probes);
		return;
	}

	mutex_unlock(&d->tx.drain_mutex);

	queue_delayed_work(d->tx_wq, &d->stall_probe, HZ);
}

/*
 * TX kick: runs in process context on the dedicated TX workqueue (d->tx_wq),
 * from hci_kick_work — queued by every hci_enqueue() and by the SDIO ISR on a
 * RESOURCE_LOW assert. It performs no mac80211 delivery - single-MPDU
 * completions defer to tx_done_work on the ordered workqueue - which is what
 * allows it to run while the mac80211 delivery of a previous batch is still
 * in flight, and never behind it (perf-plan.md item 2).
 *
 * ADR_TX_ID_ALL_INFO carries the room of all four EDCA queues at once, so it
 * is read once per drain and the accounting is shared across queues 0..3:
 * hci_xmit() subtracts what it sends locally, so a queue later in the round
 * sees the pages and IDs the earlier ones consumed. Re-reading the register
 * per queue would return the same values anyway — the firmware updates it
 * only as it drains its own queues. The management queue has its own
 * register, ADR_TX_ID_ALL_INFO2, read once for it as well.
 */
static void ssv6xxx_ng_hci_do_tx(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw_resource res_edca, res_mgmt;
	bool have_edca = false, have_mgmt = false;
	struct sk_buff_head done;
	int q_num, tx_count = 0;
	u32 budget;
	bool busy = false;
	unsigned long flags;
	ktime_t round_start = ktime_get();

	skb_queue_head_init(&done);

	/* tx_work and rx_work can both get here; keep the order. */
	mutex_lock(&d->tx.drain_mutex);

	/*
	 * One host claim for the whole drain, instead of a claim/release
	 * pair per frame: under mixed traffic each pair was a potential
	 * handoff with the RX read stage or the SDIO IRQ thread. The
	 * callees (read_reg, bus_write) still claim - a nested claim on the
	 * already-held host is only a counter bump, so this changes nothing
	 * for them. The hold is bounded by the queued frames (a full drain
	 * of the 64-frame queues is a few ms at 50 MHz); the price is that
	 * an RX burst waits for the drain to finish instead of interleaving
	 * frame by frame.
	 */
	sdio_claim_host(d->func);

	/*
	 * Per-round page budget: at most one max-size aggregate (64 pages of
	 * the 126-page pool) per drain round. A burst of 2-3 such aggregates
	 * handed back-to-back is what preceded the firmware wedge of 2025-11
	 * (bidir: ISR storm on a latched RESOURCE_LOW, then the card stopped
	 * answering). The remainder of the queue waits for the next kick -
	 * with frames still queued the RESOURCE_LOW mask stays armed, so the
	 * firmware re-kicks the drain as it releases pages.
	 */
	budget = ssv6xxx_ng_tx_burst_pages();
	if (!budget)
		budget = UINT_MAX;

	for (q_num = SSV6XXX_NG_HW_TXQ_NUM - 1; q_num >= 0; q_num--) {
		struct ssv6xxx_ng_hw_txq *hw_txq = &d->hw_txq[q_num];
		struct ssv6xxx_ng_hw_resource *res;
		int max = skb_queue_len(&hw_txq->qhead);

		if (!max)
			continue;

		if (hw_txq->txq_no == SSV6XXX_NG_HW_TXQ_NUM - 1) {
			if (!have_mgmt) {
				if (ssv6xxx_ng_hci_read_resource(d, hw_txq,
								 &res_mgmt))
					continue;
				have_mgmt = true;
			}
			res = &res_mgmt;
		} else {
			if (!have_edca) {
				if (ssv6xxx_ng_hci_read_resource(d, hw_txq,
								 &res_edca))
					continue;
				have_edca = true;
				/*
				 * What the aggregation sizes its containers on
				 * (ampdu.c, ssv6xxx_ng_ampdu_max_container()):
				 * this is the firmware's free page count for
				 * the EDCA queues, before this round spends
				 * any of it. A-MPDU data traffic uses EDCA
				 * only, so the management read below does not
				 * update it.
				 */
				WRITE_ONCE(d->sh.tx_page_free,
					   res_edca.free_tx_page);
			}
			res = &res_edca;
		}

		tx_count += ssv6xxx_ng_hci_xmit(d, hw_txq, max, res, &budget,
					       &done);
	}

	sdio_release_host(d->func);

	/*
	 * Completions now, with the host released: tx_status_done() takes
	 * d->ampdu_mutex to mark an aggregate SENT, and doing that inside the
	 * claim put the host above ampdu_mutex for the ISR thread and the RX
	 * stage to queue behind.
	 */
	if (!skb_queue_empty(&done))
		ssv6xxx_ng_tx_status_done(d, &done);

	mutex_lock(&d->hci_mutex);
	spin_lock_irqsave(&d->int_lock, flags);
	for (q_num = SSV6XXX_NG_HW_TXQ_NUM - 1; q_num >= 0; q_num--) {
		if (skb_queue_len(&d->hw_txq[q_num].qhead) > 0) {
			busy = true;
			break;
		}
	}
	/*
	 * One mask decision per round, not two. hci_work() used to re-arm
	 * RESOURCE_LOW before the drain and this tail masks it off when nothing
	 * is left, i.e. two cached CMD52 writes (plus two hci_mutex
	 * acquisitions) per TX kick. The bit only has to be armed while frames
	 * are still queued - then the firmware asserts it as it frees pages -
	 * and the arming done here is equally valid: a frame enqueued after
	 * this check queues its own hci_kick_work.
	 */
	if (busy) {
		u32 regval;

		d->int_mask |= SSV6XXX_NG_INT_RESOURCE_LOW;
		regval = d->int_mask;
		spin_unlock_irqrestore(&d->int_lock, flags);
		/*
		 * ssv6xxx_ng_irq_setmask_nolock() skips the write when the
		 * register already holds it, so a drain that left frames
		 * queued behind an armed bit costs nothing.
		 */
		ssv6xxx_ng_hci_irq_setmask(d, regval);
	} else {
		u32 regval;

		d->int_mask &= ~(SSV6XXX_NG_INT_RESOURCE_LOW |
				 SSV6XXX_NG_INT_TX);
		regval = d->int_mask;
		spin_unlock_irqrestore(&d->int_lock, flags);
		ssv6xxx_ng_hci_irq_setmask(d, regval);
	}
	mutex_unlock(&d->hci_mutex);

	/*
	 * Round cost, from entry to the mask decision: what one TX kick pays
	 * on the bus before it lets go, including the resource readout (four
	 * requests) it always pays at the head. hci_round_ns / hci_rounds is
	 * the round and hci_rounds / tx_frames the number of kicks a frame
	 * costs under a given workload - the two numbers an amortised
	 * resource readout (T1) has to move.
	 */
	SSV6XXX_NG_STAT_INC(d, hci_rounds);
	SSV6XXX_NG_STAT_ADD(d, hci_round_ns,
			    ktime_to_ns(ktime_sub(ktime_get(), round_start)));

	/*
	 * Stall bookkeeping (fields are drain_mutex-serialised): a non-empty
	 * queue and a round that wrote nothing means the firmware is holding
	 * pages/IDs without releasing them. The dump itself comes from the
	 * stall probe one second later - it has to, because the state that
	 * needs reporting is exactly the one where nothing kicks this tail
	 * again (see ssv6xxx_ng_hci_stall_probe()).
	 *
	 * Arming is once per stall: the probe owns stall_since until progress
	 * clears it, and stall_reported keeps a stall it gave up on from being
	 * re-armed forever.
	 */
	if (busy && !tx_count) {
		if (!d->tx.stall_since && !d->tx.stall_reported) {
			d->tx.stall_since = jiffies;
			d->stall_probes = 0;
			queue_delayed_work(d->tx_wq, &d->stall_probe, HZ);
		}
	} else {
		d->tx.stall_since = 0;
		d->tx.stall_reported = false;
		cancel_delayed_work(&d->stall_probe);
	}

	mutex_unlock(&d->tx.drain_mutex);

	/*
	 * One line per drain round, and rounds run back to back while a
	 * stream is offered (hci_rounds counts them). Ratelimited so the
	 * trace costs a jiffies compare per round instead of one printk:
	 * the console printer cannot keep up with a per-round line rate.
	 */
	if (tx_count)
		dev_dbg_ratelimited(d->dev,
				    "ssv6xxx_ng: hci: %d frames handed to sdio\n",
				    tx_count);
}

/*
 * TX kick from hci_enqueue() (every producer) and from the SDIO ISR on a
 * RESOURCE_LOW assert: drain, and let do_tx() leave the resource-low bit armed
 * exactly while frames are still queued. Arming here as well cost a second
 * cached CMD52 write plus a second hci_mutex acquisition per kick; the
 * firmware's assert is latched in INT_STATUS, so arming after the drain that
 * ran out of resources is not too late.
 */
void ssv6xxx_ng_hci_work(struct ssv6xxx_ng_dev *d)
{
	if (!d->hci_start)
		return;

	ssv6xxx_ng_hci_do_tx(d);
}

/* ------------------------------------------------------------------------ */
/* Start / stop                                                             */
/* ------------------------------------------------------------------------ */

int ssv6xxx_ng_hci_start(struct ssv6xxx_ng_dev *d)
{
	int ret;

	/*
	 * The firmware was just downloaded (->start): the Fn1 registers may
	 * have been reset with it, so the mask cache cannot be trusted.
	 */
	d->int_mask_written_valid = false;

	/* Nothing may be delivered before the handler exists. */
	ret = ssv6xxx_ng_irq_claim(d);
	if (ret)
		return ret;

	d->int_mask = SSV6XXX_NG_INT_RX | SSV6XXX_NG_INT_RESOURCE_LOW;
	d->hci_start = true;

	/*
	 * The firmware was just re-downloaded: it holds no frame, so the whole
	 * page pool is free until the first drain says otherwise. Without this
	 * an ifup would inherit the previous session's last reading and build
	 * undersized aggregates until a drain round refreshed it.
	 */
	WRITE_ONCE(d->sh.tx_page_free, SSV6XXX_NG_PAGE_TX_THRESHOLD);

	ssv6xxx_ng_hci_irq_register(d, SSV6XXX_NG_INT_RESOURCE_LOW);

	dev_dbg(d->dev, "ssv6xxx_ng: sdio init: HCI started, mask 0x%08x\n",
		d->int_mask);

	/* Kick the firmware so it starts polling its queues. */
	ssv6xxx_ng_irq_trigger(d);

	return 0;
}

void ssv6xxx_ng_hci_stop(struct ssv6xxx_ng_dev *d)
{
	unsigned long flags;

	if (!d->hci_start)
		return;

	/*
	 * Quiesce the drain before touching the mask, not after: a kick that
	 * is already running re-arms RESOURCE_LOW in its tail (do_tx() writes
	 * the mask when it leaves frames queued), so masking first would be
	 * undone by it and the register would end up with sources enabled in a
	 * card the driver believes fully masked. With hci_start clear the work
	 * returns immediately, so a kick re-queued by an ISR that is still
	 * installed (the IRQ is released below) is harmless.
	 */
	d->hci_start = false;
	cancel_work_sync(&d->hci_kick_work);
	/*
	 * The probe reads registers, so it must be gone before the SDIO
	 * teardown; it exits on hci_start alone, but a sample already inside
	 * read_reg() has to finish, hence the sync.
	 */
	cancel_delayed_work_sync(&d->stall_probe);
	d->tx.stall_since = 0;
	d->tx.stall_reported = false;

	/*
	 * Every other reader and writer of int_mask holds int_lock; the
	 * remaining writers are gone, so the store and the mask write below
	 * cannot be undone.
	 */
	spin_lock_irqsave(&d->int_lock, flags);
	d->int_mask = 0;
	spin_unlock_irqrestore(&d->int_lock, flags);

	/*
	 * int_mask counts enabled bits, so 0 means "nothing enabled" and the
	 * register takes the complement (0xff). Writing the complement of
	 * 0xffffffff would truncate to 0x00 and enable all interrupts instead.
	 */
	mutex_lock(&d->hci_mutex);
	ssv6xxx_ng_hci_irq_setmask(d, 0);
	mutex_unlock(&d->hci_mutex);

	/* Masked first, so the handler cannot run again. */
	ssv6xxx_ng_irq_release(d);

	dev_dbg(d->dev, "ssv6xxx_ng: sdio init: HCI stopped\n");
}

/*
 * TX drain kicked by hci_enqueue() (every producer) and by the SDIO ISR on a
 * RESOURCE_LOW assert: the vendor runs _do_tx() inline in the ISR thread
 * (ssv6xxx_hci_isr, the shipped build has
 * no ENABLE_WAKE_IO_ISR_WHEN_HCI_ENQUEUE so the firmware assert is the only
 * TX kick), here the same drain runs on the ordered wq instead of doing SDIO
 * I/O in the ISR thread. do_tx() masks RESOURCE_LOW off when the queues are
 * empty, which is what stops a latched assert from re-firing DAT1 forever.
 */
static void ssv6xxx_ng_hci_kick_work(struct work_struct *work)
{
	struct ssv6xxx_ng_dev *d = container_of(work, struct ssv6xxx_ng_dev,
						hci_kick_work);

	ssv6xxx_ng_hci_work(d);
}

int ssv6xxx_ng_hci_alloc(struct ssv6xxx_ng_dev *d)
{
	unsigned int i;

	INIT_WORK(&d->hci_kick_work, ssv6xxx_ng_hci_kick_work);
	INIT_DELAYED_WORK(&d->stall_probe, ssv6xxx_ng_hci_stall_probe);

	for (i = 0; i < SSV6XXX_NG_HW_TXQ_NUM; i++) {
		struct ssv6xxx_ng_hw_txq *q = &d->hw_txq[i];

		memset(q, 0, sizeof(*q));
		skb_queue_head_init(&q->qhead);
		q->txq_no = i;
		q->max_qsize = SSV6XXX_NG_HW_TXQ_MAX_SIZE;
		q->resum_thres = SSV6XXX_NG_HW_TXQ_RESUME_THRES;
	}

	return 0;
}

void ssv6xxx_ng_hci_free(struct ssv6xxx_ng_dev *d)
{
	ssv6xxx_ng_hci_stop(d);
	ssv6xxx_ng_hci_txq_flush(d);
}
