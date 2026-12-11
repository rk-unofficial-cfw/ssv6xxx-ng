// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - firmware download and self-check
 *
 * Ported from reference/ssv6xxx/hwif/sdio/sdio.c
 * (ssv6xxx_sdio_load_firmware_request). The sequence, the two block sizes and
 * the checksum are load bearing and must stay identical:
 *
 *   request_firmware() -> one kmalloc'd 32 KiB bounce buffer ->
 *   ADR_BRG_SW_RST=0 -> ADR_BOOT=1 -> clock-enable bit 2 ->
 *   write 32 KiB blocks to SRAM (tail padded with 0xA5) ->
 *   ADR_TX_SEG = block_count << 16 -> ADR_BRG_SW_RST=1 -> msleep(50) ->
 *   read back, mask 0x00FF0000, compare -> write ~checksum -> 3 attempts.
 *
 * request_firmware() hands back a vmalloc() buffer, so every transfer goes
 * through d->fw_buf (kmalloc): sdio_memcpy_toio() would otherwise split the
 * buffer into one SG entry per page and hand unrelated physical pages to the
 * host controller.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/firmware.h>

#include "ssv6xxx_ng.h"
#include "firmware.h"

/*
 * The image dump is gated by dynamic debug, like every other dump: it goes
 * through print_hex_dump_debug() (dynamic_hex_dump()), not print_hex_dump(),
 * because the latter writes to the ring buffer unconditionally and shows up in
 * dmesg with dynamic debug off. @tag is a runtime pointer here, so the dynamic
 * debug descriptor is the generic "hexdump" one; the printed prefix and the
 * per-module `+p` filter are unaffected.
 */
static void ssv6xxx_ng_fw_dump(const char *tag, const u8 *data, size_t len)
{
	const size_t keep = 64;
	u8 buf[128];

	if (len <= 2 * keep) {
		print_hex_dump_debug(tag, DUMP_PREFIX_OFFSET, 16, 1, data, len,
				     true);
		return;
	}

	memcpy(buf, data, keep);
	memcpy(buf + keep, data + len - keep, keep);
	print_hex_dump_debug(tag, DUMP_PREFIX_OFFSET, 16, 1, buf, sizeof(buf),
			     true);
	pr_debug("ssv6xxx_ng: firmware: %zu bytes, first/last 64 shown\n",
		 len);
}

int ssv6xxx_ng_fw_download(struct ssv6xxx_ng_dev *d)
{
	const struct firmware *fw = NULL;
	struct ssv6xxx_ng_fw_ident ident;
	u8 *bounce = d->fw_buf;
	const char *name = ssv6xxx_ng_firmware_name();
	u32 checksum, block_count, tail_len;
	size_t size, done, res;
	size_t i;
	int attempt, ret;

	if (!bounce)
		return -ENOMEM;

	ret = request_firmware(&fw, name, d->dev);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: firmware: request of '%s' "
			"failed %d\n", name, ret);
		return ret;
	}

	size = fw->size;
	dev_dbg(d->dev, "ssv6xxx_ng: firmware: '%s' is %zu bytes\n", name,
		size);

	if (!size || (size % 4)) {
		dev_err(d->dev, "ssv6xxx_ng: firmware: '%s' has invalid size "
			"%zu\n", name, size);
		ret = -EINVAL;
		goto out;
	}

	ssv6xxx_ng_fw_dump("ssv6xxx_ng: firmware: image: ", fw->data, size);

	/*
	 * How the image identifies itself ("V7.6.0", "Nov  6 2017 09:17:27").
	 * Cosmetic: the gate that decides whether ->start proceeds is the
	 * numeric ADR_TX_SEG compare in fw_check_version(), as in the vendor,
	 * which never reads a build string at all.
	 */
	if (!ssv6xxx_ng_fw_ident(fw->data, size, &ident))
		dev_dbg(d->dev, "ssv6xxx_ng: firmware: no identification "
			"strings in '%s'\n", name);

	checksum = ssv6xxx_ng_fw_checksum(fw->data, size);
	block_count = ssv6xxx_ng_fw_block_count(size);
	tail_len = ssv6xxx_ng_fw_tail_len(size);

	dev_dbg(d->dev,
		"ssv6xxx_ng: firmware: checksum 0x%04x, %u blocks, tail %u "
		"bytes\n", checksum, block_count, tail_len);

	for (attempt = 0; attempt < SSV6XXX_NG_FW_ATTEMPTS; attempt++) {
		u32 clk_en = 0;
		u32 readback, size_written;

		/* A retry starts from a clean failure state. */
		ret = 0;

		/* 1. Hold the chip in reset, then ask it to boot. */
		ret = ssv6xxx_ng_write_reg(d, ADR_BRG_SW_RST, 0x0);
		if (ret)
			goto out;
		ret = ssv6xxx_ng_write_reg(d, ADR_BOOT, 0x01);
		if (ret)
			goto out;
		ret = ssv6xxx_ng_read_reg(d, ADR_PLATFORM_CLOCK_ENABLE,
					  &clk_en);
		if (ret)
			goto out;
		ret = ssv6xxx_ng_write_reg(d, ADR_PLATFORM_CLOCK_ENABLE,
					   clk_en | (1 << 2));
		if (ret)
			goto out;

		/* 2. Write the image, 32 KiB per SRAM transfer. */
		dev_dbg(d->dev, "ssv6xxx_ng: firmware: writing %zu bytes "
			"(attempt %d)\n", size, attempt + 1);

		done = size / SSV6XXX_NG_FW_BLOCK_SIZE;
		res = size % SSV6XXX_NG_FW_BLOCK_SIZE;
		size_written = (u32)done * SSV6XXX_NG_FW_BLOCK_SIZE;

		for (i = 0; i < done; i++) {
			memcpy(bounce, fw->data + i * SSV6XXX_NG_FW_BLOCK_SIZE,
			       SSV6XXX_NG_FW_BLOCK_SIZE);
			ret = ssv6xxx_ng_write_sram(
				d, i * SSV6XXX_NG_FW_BLOCK_SIZE, bounce,
				SSV6XXX_NG_FW_BLOCK_SIZE);
			if (ret)
				goto attempt_failed;
		}

		if (res) {
			memset(bounce, SSV6XXX_NG_FW_TAIL_PAD,
			       SSV6XXX_NG_FW_BLOCK_SIZE);
			memcpy(bounce, fw->data + size_written, res);
			ret = ssv6xxx_ng_write_sram(d, size_written, bounce,
						    tail_len);
			if (ret)
				goto attempt_failed;
		}

		/* 3. Publish the block count and release the reset. */
		ret = ssv6xxx_ng_write_reg(d, ADR_TX_SEG,
					   block_count << 16);
		if (ret)
			goto attempt_failed;

		/*
		 * The vendor reads the register straight back and prints both values
		 * (hwif/sdio/sdio.c: "(block_count << 16) = %x,reg =%x"): without it
		 * a download that never reached the chip is indistinguishable from a
		 * firmware that overwrote the register afterwards.
		 */
		ret = ssv6xxx_ng_read_reg(d, ADR_TX_SEG, &readback);
		if (ret)
			goto attempt_failed;
		dev_dbg(d->dev, "ssv6xxx_ng: firmware: TX_SEG write 0x%08x, "
			"read back 0x%08x\n", block_count << 16, readback);

		ret = ssv6xxx_ng_write_reg(d, ADR_BRG_SW_RST, 0x1);
		if (ret)
			goto attempt_failed;

		dev_dbg(d->dev, "ssv6xxx_ng: firmware: '%s' loaded, waiting "
			"for the self-check\n", name);
		msleep(50);

		/* 4. Compare checksums. */
		ret = ssv6xxx_ng_read_reg(d, ADR_TX_SEG, &readback);
		if (ret)
			goto attempt_failed;

		dev_dbg(d->dev, "ssv6xxx_ng: firmware: self-check read 0x%08x, "
			"status 0x%04x, image 0x%04x\n", readback,
			readback & SSV6XXX_NG_FW_STATUS_MASK, checksum);

		readback &= SSV6XXX_NG_FW_STATUS_MASK;
		if (readback == checksum) {
			ret = ssv6xxx_ng_write_reg(d, ADR_TX_SEG,
						   ~checksum &
						   SSV6XXX_NG_FW_STATUS_MASK);
			if (ret)
				goto out;
			/*
			 * The firmware is still booting: it publishes its version
			 * in ADR_TX_SEG only once it runs, and fw_check_version()
			 * reads it next. The vendor has no version gate, so it has
			 * no equivalent sleep - this 50 ms (the one the removed
			 * trailing msleep() used to spend here by accident) is what
			 * the gate needs. Without it ADR_TX_SEG still holds the
			 * checksum complement and the version check fails.
			 */
			msleep(50);

			/*
			 * The one info-level line of the download: what was
			 * loaded, its self-check and the identification the
			 * image carries. The per-attempt detail above and the
			 * register traffic stay at debug level.
			 */
			if (ident.date[0])
				dev_info(d->dev, "ssv6xxx_ng: firmware: '%s' "
					 "%s built %s %s, %zu bytes, "
					 "checksum 0x%04x\n", name,
					 ident.version, ident.date, ident.time,
					 size, checksum);
			else if (ident.version[0])
				dev_info(d->dev, "ssv6xxx_ng: firmware: '%s' "
					 "%s, %zu bytes, checksum 0x%04x\n",
					 name, ident.version, size, checksum);
			else
				dev_info(d->dev, "ssv6xxx_ng: firmware: '%s' "
					 "%zu bytes, checksum 0x%04x\n", name,
					 size, checksum);

			ret = 0;
			goto out;
		}

		dev_err(d->dev,
			"ssv6xxx_ng: firmware: self-check failed, chip 0x%04x "
			"!= image 0x%04x (attempt %d)\n",
			readback, checksum, attempt + 1);
		ret = -EIO;

attempt_failed:
		/*
		 * Keep the real error (-ETIMEDOUT, -ENOMEM, ...): every goto here
		 * already carries one, and the checksum-mismatch path above set
		 * -EIO itself. Overwriting it here lost the actual cause in the
		 * final log.
		 */
		dev_dbg(d->dev, "ssv6xxx_ng: firmware: attempt %d failed "
			"(%d), retrying\n", attempt + 1, ret);
	}

	dev_err(d->dev, "ssv6xxx_ng: firmware: giving up after %d attempts\n",
		SSV6XXX_NG_FW_ATTEMPTS);

out:
	/*
	 * The vendor's only msleep(50) sits between the reset release and the
	 * self-check read (once per attempt, above); it returns immediately
	 * after the checksum complement is written, and so does this path.
	 */
	release_firmware(fw);
	return ret;
}

/*
 * The firmware publishes its version in ADR_TX_SEG once it runs.
 *
 * Unlike the vendor, which only prints the mismatch and carries on with a
 * half-booted firmware, a wrong version is fatal here: the register layout the
 * rest of the driver programs is the one the image expects.
 */
int ssv6xxx_ng_fw_check_version(struct ssv6xxx_ng_dev *d)
{
	u32 regval = 0;
	int ret;

	ret = ssv6xxx_ng_read_reg(d, ADR_TX_SEG, &regval);
	if (ret)
		return ret;

	d->fw_version = regval;

	if (regval != SSV6XXX_NG_FW_VERSION) {
		dev_err(d->dev, "ssv6xxx_ng: firmware: version %u does not "
			"match %u\n", regval, SSV6XXX_NG_FW_VERSION);
		return -EPROTO;
	}

	dev_dbg(d->dev, "ssv6xxx_ng: firmware: version %u\n", regval);
	return 0;
}
