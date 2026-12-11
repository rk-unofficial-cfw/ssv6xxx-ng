// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - per-revision capabilities (SSV6051Q P1/P2, Z, P)
 *
 * The revision picks the RF patch values, the PHY info table and (for Z/P) the
 * channel-dependent IPD rows. That selection happens exactly once, in probe,
 * and the result is a data-only ops structure: shared code never tests the chip
 * identity.
 *
 * Copyright (c) 2026 ilmich
 */

#ifndef _SSV6XXX_NG_OPS_H_
#define _SSV6XXX_NG_OPS_H_

#include "ssv6xxx_ng.h"

/*
 * Resolve the ops for a raw efuse chip identity word. Returns NULL for an
 * identity this driver does not know, which aborts probe.
 */
const struct ssv6xxx_ng_ops *ssv6xxx_ng_ops_by_identity(u32 chip_identity);

#endif /* _SSV6XXX_NG_OPS_H_ */
