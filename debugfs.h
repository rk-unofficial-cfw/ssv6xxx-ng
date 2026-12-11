/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * ssv6xxx-ng - debugfs counters and the per-device stat helpers
 *
 * Copyright (c) 2026 ilmich
 */

#ifndef SSV6XXX_NG_DEBUGFS_H
#define SSV6XXX_NG_DEBUGFS_H

struct ssv6xxx_ng_dev;

#define SSV6XXX_NG_STAT_ADD(d, f, n)	atomic64_add((n), &(d)->stats.f)
#define SSV6XXX_NG_STAT_INC(d, f)	atomic64_inc(&(d)->stats.f)

/*
 * Bus error accounting. Every failed SDIO transfer bumps the counter of its
 * class and the consecutive-error streak; every successful one clears the
 * streak. Both halves matter: the counter says whether the bus is marginal
 * (rare, isolated) or dead (a stream), the streak is what an escalation
 * threshold has to be built on. Called only from the failure/success branches
 * of the transfer helpers in sdio.c, so the happy path pays one branch on a
 * cache-hot field.
 */
#define SSV6XXX_NG_BUS_ERR(d, f)					\
	do {								\
		SSV6XXX_NG_STAT_INC(d, f);				\
		atomic_inc(&(d)->bus_err_streak);			\
	} while (0)

#define SSV6XXX_NG_BUS_OK(d)						\
	do {								\
		if (atomic_read(&(d)->bus_err_streak))			\
			atomic_set(&(d)->bus_err_streak, 0);		\
	} while (0)

/*
 * The debugfs export is built only when the kernel has CONFIG_DEBUG_FS: without
 * it debugfs_create_file() is a stub returning ERR_PTR(-ENODEV) and the whole
 * debugfs.o would be dead code (unused show attribute, unused fops).
 */
#ifdef CONFIG_DEBUG_FS
void ssv6xxx_ng_debugfs_init(struct ssv6xxx_ng_dev *d);
void ssv6xxx_ng_debugfs_exit(struct ssv6xxx_ng_dev *d);
#else
static inline void ssv6xxx_ng_debugfs_init(struct ssv6xxx_ng_dev *d) { }
static inline void ssv6xxx_ng_debugfs_exit(struct ssv6xxx_ng_dev *d) { }
#endif

#endif
