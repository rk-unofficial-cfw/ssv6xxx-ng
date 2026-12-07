// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - chip identity and efuse decoding
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#ifndef _SSV6XXX_NG_EFUSE_H_
#define _SSV6XXX_NG_EFUSE_H_

#include "ssv6xxx_ng.h"

int ssv6xxx_ng_read_chip_tag(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_read_chip_info(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_efuse_read(struct ssv6xxx_ng_dev *d);
int ssv6xxx_ng_efuse_select_mac(struct ssv6xxx_ng_dev *d);

#endif /* _SSV6XXX_NG_EFUSE_H_ */
