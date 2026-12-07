// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - hardware bring-up
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_INIT_H_
#define _SSV6XXX_NG_INIT_H_

#include "ssv6xxx_ng.h"

/* Register write followed by a read-back comparison, as SMAC_REG_CONFIRM. */
static inline int ssv6xxx_ng_confirm_reg(struct ssv6xxx_ng_dev *d, u32 addr,
					 u32 expect)
{
	u32 val = 0;
	int ret;

	ret = ssv6xxx_ng_read_reg(d, addr, &val);
	if (ret)
		return ret;

	if (val != expect) {
		dev_err(d->dev, "ssv6xxx_ng: regs map: 0x%08x reads 0x%08x, "
			"expected 0x%08x\n", addr, val, expect);
		return -EIO;
	}

	return 0;
}

#endif /* _SSV6XXX_NG_INIT_H_ */
