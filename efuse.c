// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - chip identity and efuse
 *
 * Chip identity: the four CHIP_ID registers give a 16-character ASCII factory
 * tag, read in reverse order and byte-swapped per word. The efuse then holds
 * the revision word that selects the PHY/RF tables plus the MAC address and
 * the per-part calibration values.
 *
 * Source: reference/ssv6xxx/smac/init.c (CHIP ID / CHIP TAG block) and
 * reference/ssv6xxx/smac/efuse.c (read_efuse, parser_efuse,
 * efuse_read_all_map). The map decoder is unit tested in util.c.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/etherdevice.h>

#include "ssv6xxx_ng.h"
#include "efuse.h"

/* Vendor efuse register map (reference smac/efuse.h). */
#define SSV_EFUSE_ID_READ_SWITCH	0xC2000128
#define SSV_EFUSE_ID_RAW_DATA_BASE	0xC200014C
#define SSV_EFUSE_READ_SWITCH		0xC200012C
#define SSV_EFUSE_RAW_DATA_BASE		0xC2000150
#define SSV_EFUSE_ACCESS_ENABLE		0xC0000328
#define SSV_EFUSE_ACCESS_ENABLE_VAL	0x11
#define SSV_EFUSE_ACCESS_RESTORE	0x1800000a

/* EFUSE_HWSET_MAX_SIZE (256 - 32) / 8. */
#define SSV_EFUSE_MAP_LEN		((256 - 32) / 8)

/* LBYTESWAP/LONGSWAP of the vendor init. */
#define LBYTESWAP(a) ((((a) & 0x00ff00ff) << 8) | \
		      (((a) & 0xff00ff00) >> 8))
#define LONGSWAP(a) ((u32)((LBYTESWAP(a) << 16) | (LBYTESWAP(a) >> 16)))

/* 64-bit IC lot/timestamp register pair, logged only. */
int ssv6xxx_ng_read_chip_tag(struct ssv6xxx_ng_dev *d)
{
	u32 tag0 = 0, tag1 = 0;
	int ret;

	ret = ssv6xxx_ng_read_reg(d, ADR_IC_TIME_TAG_0, &tag0);
	if (ret)
		return ret;
	ret = ssv6xxx_ng_read_reg(d, ADR_IC_TIME_TAG_1, &tag1);
	if (ret)
		return ret;

	d->sh.chip_tag = ((u64)tag1 << 32) | tag0;
	return 0;
}

int ssv6xxx_ng_read_chip_info(struct ssv6xxx_ng_dev *d)
{
	u32 word, swapped;
	int ret;

	/*
	 * The CHIP_ID registers hold ASCII, read in reverse order and
	 * byte-swapped per word; memcpy the (native-endian) swapped word so
	 * no unaligned store touches the char array.
	 */
	ret = ssv6xxx_ng_read_reg(d, ADR_CHIP_ID_3, &word);
	if (ret)
		return ret;
	swapped = LONGSWAP(word);
	memcpy(&d->sh.chip_id[0], &swapped, sizeof(swapped));
	ret = ssv6xxx_ng_read_reg(d, ADR_CHIP_ID_2, &word);
	if (ret)
		return ret;
	swapped = LONGSWAP(word);
	memcpy(&d->sh.chip_id[4], &swapped, sizeof(swapped));
	ret = ssv6xxx_ng_read_reg(d, ADR_CHIP_ID_1, &word);
	if (ret)
		return ret;
	swapped = LONGSWAP(word);
	memcpy(&d->sh.chip_id[8], &swapped, sizeof(swapped));
	ret = ssv6xxx_ng_read_reg(d, ADR_CHIP_ID_0, &word);
	if (ret)
		return ret;
	swapped = LONGSWAP(word);
	memcpy(&d->sh.chip_id[12], &swapped, sizeof(swapped));
	d->sh.chip_id[16] = '\0';

	ret = ssv6xxx_ng_read_chip_tag(d);
	if (ret)
		return ret;

	dev_dbg(d->dev, "ssv6xxx_ng: regs map: chip id '%s', tag 0x%016llx\n",
		d->sh.chip_id, (unsigned long long)d->sh.chip_tag);

	return 0;
}

/*
 * Read and decode the efuse map. The vendor first touches the access-enable
 * register, reads the ID word (which carries the chip identity) and only then
 * walks the section map.
 */
int ssv6xxx_ng_efuse_read(struct ssv6xxx_ng_dev *d)
{
	u8 map[SSV_EFUSE_MAP_LEN] = { };
	struct ssv6xxx_ng_efuse efuse;
	u16 content_len;
	u32 id0, word;
	u32 i;
	int ret;

	ret = ssv6xxx_ng_write_reg(d, SSV_EFUSE_ACCESS_ENABLE,
				   SSV_EFUSE_ACCESS_ENABLE_VAL);
	if (ret)
		return ret;

	ret = ssv6xxx_ng_write_reg(d, SSV_EFUSE_ID_READ_SWITCH, 0x1);
	if (ret)
		goto restore;

	ret = ssv6xxx_ng_read_reg(d, SSV_EFUSE_ID_RAW_DATA_BASE, &id0);
	if (ret)
		goto restore;

	d->sh.cfg.chip_identity = id0;

	ret = ssv6xxx_ng_write_reg(d, SSV_EFUSE_READ_SWITCH, 0x1);
	if (ret)
		goto restore;

	ret = ssv6xxx_ng_read_reg(d, SSV_EFUSE_RAW_DATA_BASE, &word);
	if (ret)
		goto restore;

	if ((word & 0xff) == 0x00) {
		/*
		 * The vendor blank-detects on the FIRST BYTE only (a nonzero
		 * upper byte with a zero first byte would be a programmed map
		 * whose walk fails cleanly below, not a blank efuse).
		 */
		dev_dbg(d->dev, "ssv6xxx_ng: efuse: blank map\n");
		/* Blank efuse: nothing to decode, no MAC. */
		ret = 0;
		goto restore;
	}

	for (i = 0; i < SSV_EFUSE_MAP_LEN / 4; i++) {
		ret = ssv6xxx_ng_write_reg(d, SSV_EFUSE_READ_SWITCH + i * 4,
					   0x1);
		if (ret)
			goto restore;
		ret = ssv6xxx_ng_read_reg(d, SSV_EFUSE_RAW_DATA_BASE + i * 4,
					  &word);
		if (ret)
			goto restore;
		memcpy(&map[i * 4], &word, sizeof(word));
	}

	print_hex_dump(KERN_DEBUG, "ssv6xxx_ng: efuse: ", DUMP_PREFIX_OFFSET,
		       16, 1, map, sizeof(map), true);

	content_len = ssv6xxx_ng_parse_efuse(map, sizeof(map), &efuse);
	if (content_len) {
		d->sh.cfg.crystal_frequency_offset = efuse.crystal_freq_offset;
		d->sh.cfg.tx_power_index_1 = efuse.tx_power_index_1;
		d->sh.cfg.tx_power_index_2 = efuse.tx_power_index_2;
		if (efuse.mac_valid && is_valid_ether_addr(efuse.mac))
			memcpy(d->sh.cfg.maddr[0], efuse.mac, ETH_ALEN);
	}

	dev_dbg(d->dev,
		"ssv6xxx_ng: efuse: identity 0x%08x r_cal 0x%02x sar 0x%02x "
		"xtal_off 0x%02x txp1 0x%02x txp2 0x%02x mac %pM\n",
		d->sh.cfg.chip_identity, efuse.r_calibration, efuse.sar,
		efuse.crystal_freq_offset, efuse.tx_power_index_1,
		efuse.tx_power_index_2, efuse.mac);

	/* Bring the efuse block back to its idle state. */
	ret = ssv6xxx_ng_write_reg(d, SSV_EFUSE_ACCESS_ENABLE,
				   SSV_EFUSE_ACCESS_RESTORE);
	return ret;

restore:
	ssv6xxx_ng_write_reg(d, SSV_EFUSE_ACCESS_ENABLE,
			     SSV_EFUSE_ACCESS_RESTORE);
	return ret;
}

/*
 * MAC policy, in the order the plan fixes it: the `mac` module parameter, the
 * efuse, then the vendor default 00:33:33:33:33:33. The secondary address is
 * always derived with addr_increase_copy().
 */
int ssv6xxx_ng_efuse_select_mac(struct ssv6xxx_ng_dev *d)
{
	const u8 *param_mac = ssv6xxx_ng_param_mac();
	static const u8 pseudo_mac[ETH_ALEN] = {
		0x00, 0x33, 0x33, 0x33, 0x33, 0x33
	};

	if (param_mac && is_valid_ether_addr(param_mac)) {
		dev_dbg(d->dev, "ssv6xxx_ng: mac: from module parameter\n");
		memcpy(d->sh.cfg.maddr[0], param_mac, ETH_ALEN);
	} else if (is_valid_ether_addr(d->sh.cfg.maddr[0])) {
		dev_dbg(d->dev, "ssv6xxx_ng: mac: from efuse\n");
	} else {
		dev_dbg(d->dev, "ssv6xxx_ng: mac: vendor default %pM\n",
			pseudo_mac);
		memcpy(d->sh.cfg.maddr[0], pseudo_mac, ETH_ALEN);
	}

	ssv6xxx_ng_addr_increase_copy(d->sh.cfg.maddr[1], d->sh.cfg.maddr[0]);

	memcpy(d->mac, d->sh.cfg.maddr[0], ETH_ALEN);

	return 0;
}
