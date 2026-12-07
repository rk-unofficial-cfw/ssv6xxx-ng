// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - per-revision capabilities (SSV6051Q P1/P2, Z, P)
 *
 * The vendor picks the RF patch values, the PHY info table and (for Z/P) the
 * channel-dependent IPD rows with a switch on the efuse chip identity inside
 * init_hw() (reference/ssv6xxx/smac/init.c). Here that switch happens exactly
 * once, in probe, and the result is a data-only ops structure: shared code
 * never tests the chip identity.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_OPS_H_
#define _SSV6XXX_NG_OPS_H_

#include "ssv6xxx_ng.h"

/*
 * Resolve the ops for a raw efuse chip identity word. Returns NULL for an
 * identity this driver does not know, which aborts probe (the vendor instead
 * prints "Call Help" and sleeps forever).
 */
const struct ssv6xxx_ng_ops *ssv6xxx_ng_ops_by_identity(u32 chip_identity);

#endif /* _SSV6XXX_NG_OPS_H_ */
