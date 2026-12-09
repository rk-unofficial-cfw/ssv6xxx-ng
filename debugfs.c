// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - data-path counters in debugfs
 *
 * One read-only file under the wiphy's debugfs directory, removed explicitly in
 * ssv6xxx_ng_mac80211_unregister() (not left to the wiphy teardown): SDIO
 * accesses and bytes, frames, BA outcomes and the time each driver work item has
 * been busy. Used to measure before and after a data path change.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/debugfs.h>
#include <linux/seq_file.h>

#include "ssv6xxx_ng.h"
#include "debugfs.h"

static int ssv6xxx_ng_stats_show(struct seq_file *m, void *unused)
{
	struct ssv6xxx_ng_dev *d = m->private;
	struct ssv6xxx_ng_stats *s = &d->stats;

	seq_printf(m, "cmd52 %lld\n", atomic64_read(&s->cmd52));
	seq_printf(m, "cmd53_reg %lld\n", atomic64_read(&s->cmd53_reg));
	seq_printf(m, "cmd53_tx %lld\n", atomic64_read(&s->cmd53_tx));
	seq_printf(m, "cmd53_rx %lld\n", atomic64_read(&s->cmd53_rx));
	seq_printf(m, "bytes_tx %lld\n", atomic64_read(&s->bytes_tx));
	seq_printf(m, "bytes_rx %lld\n", atomic64_read(&s->bytes_rx));
	seq_printf(m, "tx_frames %lld\n", atomic64_read(&s->tx_frames));
	seq_printf(m, "rx_frames %lld\n", atomic64_read(&s->rx_frames));
	seq_printf(m, "rx_hw_dec %lld\n", atomic64_read(&s->rx_hw_dec));
	seq_printf(m, "rx_hw_dec_snap %lld\n", atomic64_read(&s->rx_hw_dec_snap));
	seq_printf(m, "rx_hw_dec_amsdu %lld\n", atomic64_read(&s->rx_hw_dec_amsdu));
	seq_printf(m, "rx_hw_dec_opaque %lld\n", atomic64_read(&s->rx_hw_dec_opaque));
	seq_printf(m, "rx_hw_dec_short %lld\n", atomic64_read(&s->rx_hw_dec_short));
	seq_printf(m, "rx_hw_dec_group %lld\n", atomic64_read(&s->rx_hw_dec_group));
	seq_printf(m, "rx_hw_dec_group_snap %lld\n",
		   atomic64_read(&s->rx_hw_dec_group_snap));
	seq_printf(m, "rx_hw_dec_gated %lld\n", atomic64_read(&s->rx_hw_dec_gated));
	seq_printf(m, "rx_hw_dec_gated_sta %lld\n",
		   atomic64_read(&s->rx_hw_dec_gated_sta));
	seq_printf(m, "rx_hw_dec_gated_other %lld\n",
		   atomic64_read(&s->rx_hw_dec_gated_other));
	seq_printf(m, "rx_prot_sw %lld\n", atomic64_read(&s->rx_prot_sw));
	seq_printf(m, "rx_no_sta %lld\n", atomic64_read(&s->rx_no_sta));
	seq_printf(m, "ba_mpdus %lld\n", atomic64_read(&s->ba_mpdus));
	seq_printf(m, "ba_acked %lld\n", atomic64_read(&s->ba_acked));
	seq_printf(m, "ba_retry %lld\n", atomic64_read(&s->ba_retry));
	seq_printf(m, "ba_beyond %lld\n", atomic64_read(&s->ba_beyond));
	seq_printf(m, "rx_poll_staged %lld\n", atomic64_read(&s->rx_poll_staged));
	seq_printf(m, "rx_gap_fast %lld\n", atomic64_read(&s->rx_gap_fast));
	seq_printf(m, "rx_gap_slow %lld\n", atomic64_read(&s->rx_gap_slow));
	seq_printf(m, "rx_gap_doze %lld\n", atomic64_read(&s->rx_gap_doze));
	seq_printf(m, "rx_poll_kicked %lld\n", atomic64_read(&s->rx_poll_kicked));
	seq_printf(m, "rx_wq_lat_n %lld\n", atomic64_read(&s->rx_wq_lat_n));
	seq_printf(m, "rx_wq_lat_ns %lld\n", atomic64_read(&s->rx_wq_lat_ns));
	seq_printf(m, "rx_wq_lat_gt5ms %lld\n", atomic64_read(&s->rx_wq_lat_gt5ms));
	seq_printf(m, "rx_wq_lat_max_ns %lld\n", atomic64_read(&s->rx_wq_lat_max_ns));
	seq_printf(m, "ba_win_full %lld\n", atomic64_read(&s->ba_win_full));
	seq_printf(m, "ba_win_blocked %lld\n", atomic64_read(&s->ba_win_blocked));
	seq_printf(m, "fc_stops %lld\n", atomic64_read(&s->fc_stops));
	seq_printf(m, "fc_stopped_ns %lld\n", atomic64_read(&s->fc_stopped_ns));
	seq_printf(m, "txq_full_stops %lld\n", atomic64_read(&s->txq_full_stops));
	seq_printf(m, "tx_stalls %lld\n", atomic64_read(&s->tx_stalls));
	seq_printf(m, "mask_lost %lld\n", atomic64_read(&s->mask_lost));
	seq_printf(m, "rx_work_ns %lld\n", atomic64_read(&s->rx_work_ns));
	seq_printf(m, "rx_deliver_ns %lld\n", atomic64_read(&s->rx_deliver_ns));
	seq_printf(m, "tx_work_ns %lld\n", atomic64_read(&s->tx_work_ns));
	seq_printf(m, "reg_err %lld\n", atomic64_read(&s->reg_err));
	seq_printf(m, "byte_err %lld\n", atomic64_read(&s->byte_err));
	seq_printf(m, "sram_err %lld\n", atomic64_read(&s->sram_err));
	seq_printf(m, "frame_err_tx %lld\n", atomic64_read(&s->frame_err_tx));
	seq_printf(m, "frame_err_rx %lld\n", atomic64_read(&s->frame_err_rx));
	seq_printf(m, "bus_err_streak %d\n", atomic_read(&d->bus_err_streak));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ssv6xxx_ng_stats);

void ssv6xxx_ng_debugfs_init(struct ssv6xxx_ng_dev *d)
{
	if (!d->hw->wiphy->debugfsdir)
		return;

	d->stats_dentry =
		debugfs_create_file("stats", 0444,
				    d->hw->wiphy->debugfsdir, d,
				    &ssv6xxx_ng_stats_fops);
}

/*
 * Must run before the private data goes away. debugfs_remove() also waits for
 * readers that are inside the seq_file callbacks, so no new read can start
 * afterwards; a file descriptor opened *before* the removal and read *after*
 * it still reaches ssv6xxx_ng_stats_show() with a stale ->private (debugfs does
 * not null it out on removal). Closing that window needs a refcounted seq_file
 * owned by the driver, which is out of scope: the file is a bring-up aid, and
 * removing the module with a stats file held open is a self-inflicted race.
 */
void ssv6xxx_ng_debugfs_exit(struct ssv6xxx_ng_dev *d)
{
	debugfs_remove(d->stats_dentry);
	d->stats_dentry = NULL;
}
