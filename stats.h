/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef SSV6XXX_NG_STATS_H
#define SSV6XXX_NG_STATS_H

struct ssv6xxx_ng_dev;

#define SSV6XXX_NG_STAT_ADD(d, f, n)	atomic64_add((n), &(d)->stats.f)
#define SSV6XXX_NG_STAT_INC(d, f)	atomic64_inc(&(d)->stats.f)

void ssv6xxx_ng_stats_init(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_stats_exit(struct ssv6xxx_ng_dev *d);

#endif
