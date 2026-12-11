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
	seq_printf(m, "cmd53_sram %lld\n", atomic64_read(&s->cmd53_sram));
	seq_printf(m, "cmd53_tx %lld\n", atomic64_read(&s->cmd53_tx));
	seq_printf(m, "cmd53_rx %lld\n", atomic64_read(&s->cmd53_rx));
	/*
	 * The five counters above are per request, so their sum is the number
	 * of mmc requests the driver issued - the quantity /proc/interrupts
	 * counts and the one the per-frame cost is made of. Derived here
	 * rather than counted, so it cannot drift out of step with them.
	 */
	seq_printf(m, "sdio_req %lld\n",
		   atomic64_read(&s->cmd52) + atomic64_read(&s->cmd53_reg) +
		   atomic64_read(&s->cmd53_sram) + atomic64_read(&s->cmd53_tx) +
		   atomic64_read(&s->cmd53_rx));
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
	seq_printf(m, "rx_work_ns %lld\n", atomic64_read(&s->rx_work_ns));
	seq_printf(m, "rx_deliver_ns %lld\n", atomic64_read(&s->rx_deliver_ns));
	seq_printf(m, "tx_work_ns %lld\n", atomic64_read(&s->tx_work_ns));
	seq_printf(m, "hci_rounds %lld\n", atomic64_read(&s->hci_rounds));
	seq_printf(m, "hci_round_ns %lld\n", atomic64_read(&s->hci_round_ns));
	seq_printf(m, "isr_calls %lld\n", atomic64_read(&s->isr_calls));
	seq_printf(m, "isr_rx %lld\n", atomic64_read(&s->isr_rx));
	seq_printf(m, "isr_resource_low %lld\n",
		   atomic64_read(&s->isr_resource_low));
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
 * Explicit for legibility, not for safety: wiphy_unregister() would remove this
 * file through debugfs_remove_recursive() on the wiphy directory anyway, still
 * before ieee80211_free_hw(). debugfs itself keeps the read path safe for as
 * long as an fd exists: debugfs_create_file() installs a proxy that holds the
 * debugfs_file_get() reference and fops_get()s the module (fs/debugfs/file.c),
 * every read calls debugfs_file_get() before the fops and returns -EIO on an
 * unlinked dentry, and debugfs_remove() waits for the readers already inside.
 * ->private is left dangling but unreachable, here because this file goes
 * through debugfs_create_file() and not the _unsafe() variant.
 */
void ssv6xxx_ng_debugfs_exit(struct ssv6xxx_ng_dev *d)
{
	debugfs_remove(d->stats_dentry);
	d->stats_dentry = NULL;
}
