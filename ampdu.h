/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - A-MPDU TX aggregation and RX block-ack session
 *
 * The prototypes live in ssv6xxx_ng.h (the structures are part of the device
 * and station layouts); this header exists so ampdu.c can be included on its
 * own and documents what the file implements.
 *
 * Ported from reference/ssv6xxx/smac/ampdu.c, with these substitutions:
 *   - the vendor tx_task/rx_task kthreads and its delayed_work callback are one
 *     per-device delayed_work (ssv6xxx_ng_ampdu_work) re-armed every
 *     SSV6XXX_NG_AMPDU_TIMER_PERIOD_MS while any TID is operational;
 *   - the vendor's per-TID list (sc->tx.ampdu_tx_que) is gone: the windows are
 *     walked through the station slots of the device;
 *   - the rate-control PID is not ported, so SOC_EVT_RC_AMPDU_REPORT stays a
 *     log line and SOC_EVT_RC_MPDU_REPORT is diagnostic-only (the marked frame
 *     completes on its SDIO write, nothing is parked);
 *   - no tasklet, no kthread, no encryption queue.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_AMPDU_H_
#define _SSV6XXX_NG_AMPDU_H_

#include "ssv6xxx_ng.h"

#endif /* _SSV6XXX_NG_AMPDU_H_ */
