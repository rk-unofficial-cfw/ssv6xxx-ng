// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - SDIO transport and card life cycle
 *
 * Probe/remove, the two I/O windows, register/SRAM/frame transfers, the SDIO
 * interrupt and the bus clock. Everything above this file talks to the chip
 * through these calls only, so the vendor's hwif/hci ops indirection is gone.
 *
 * Protocol (reference/ssv6xxx/hwif/sdio/sdio.c):
 *   - the data and register windows are read from function registers
 *     0x00..0x02 and 0x70..0x72 at probe;
 *   - register read  = CMD53 write the address to the register window, then
 *                      CMD53 read 4 bytes back;
 *   - register write = one CMD53 of 8 bytes (address, value), little endian;
 *   - SRAM write     = latch the target address in ADR_SRAM_WRITE_ADDR, raise
 *                      REG_Fn1_STATUS, CMD53 the payload to the data window,
 *                      drop REG_Fn1_STATUS;
 *   - a frame is a length-prefixed CMD53 of sdio_align_size() bytes, its
 *     length and its ready gate coming from one read of
 *     ADR_SYSTEM_INFORMATION_REG (bits 0-15 length, bit 16 gate). The same
 *     values are single bytes at Fn1 0x10/0x11 and 0x08, which is how the
 *     vendor reads them; a single CMD53 over that span is impossible on this
 *     chip (-110 in every form) and three CMD52s cost one request more than
 *     the register read.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/skbuff.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include <linux/mmc/sdio.h>
#include <linux/mmc/sdio_func.h>
#include <linux/mmc/sdio_ids.h>
#include <linux/firmware.h>

#include "ssv6xxx_ng.h"
#include "debugfs.h"
#include "ops.h"
#include "phy_tables.h"
#include "efuse.h"
#include "sdio.h"

/* ------------------------------------------------------------------------ */
/* Byte access to function registers (CCCR / FBR space)                     */
/* ------------------------------------------------------------------------ */

/*
 * The byte primitive: one CMD52, counted here so that no path can emit an
 * uncounted one. Callers that already hold the host use these directly (the
 * RX snapshot, the SRAM write sequence); the two claiming accessors below are
 * wrappers around them. Counting at this level is not cosmetic: the RX
 * snapshot used to call sdio_readb() itself, so every drain of every frame
 * looked three requests cheaper than it was, and the requests-per-frame
 * arithmetic built on it was wrong (spec.md §5.1).
 */
static u8 ssv6xxx_ng_sdio_readb_nc(struct ssv6xxx_ng_dev *d, u8 reg, int *err)
{
	SSV6XXX_NG_STAT_INC(d, cmd52);
	return sdio_readb(d->func, reg, err);
}

static void ssv6xxx_ng_sdio_writeb_nc(struct ssv6xxx_ng_dev *d, u8 reg, u8 val,
				      int *err)
{
	SSV6XXX_NG_STAT_INC(d, cmd52);
	sdio_writeb(d->func, val, reg, err);
}

/* ------------------------------------------------------------------------ */
/* Register access                                                          */
/* ------------------------------------------------------------------------ */

/* One register-write payload: the little-endian address then the value. */
static void ssv6xxx_ng_reg_encode(u8 *buf, u32 addr, u32 val)
{
	buf[0] = (addr >> 0) & 0xff;
	buf[1] = (addr >> 8) & 0xff;
	buf[2] = (addr >> 16) & 0xff;
	buf[3] = (addr >> 24) & 0xff;
	buf[4] = (val >> 0) & 0xff;
	buf[5] = (val >> 8) & 0xff;
	buf[6] = (val >> 16) & 0xff;
	buf[7] = (val >> 24) & 0xff;
}

int ssv6xxx_ng_read_reg(struct ssv6xxx_ng_dev *d, u32 addr, u32 *val)
{
	struct sdio_func *func = d->func;
	u8 *buf = d->io_buf;
	int ret;

	if (!val)
		return -EINVAL;

	ssv6xxx_ng_reg_encode(buf, addr, 0);

	/*
	 * Two CMD53s, and the counter is per request: the address goes out,
	 * then the value comes back. It used to be incremented once per
	 * read_reg(), which made every reader of /stats undercount the bus
	 * by exactly the number of register reads (spec.md §5.1).
	 */
	SSV6XXX_NG_STAT_ADD(d, cmd53_reg, 2);
	sdio_claim_host(func);
	ret = sdio_memcpy_toio(func, d->reg_io_port, buf, 4);
	if (ret) {
		sdio_release_host(func);
		dev_err_ratelimited(d->dev, "reg read 0x%08x: address write "
				    "failed %d\n", addr, ret);
		SSV6XXX_NG_BUS_ERR(d, reg_err);
		*val = 0xffffffff;
		return ret;
	}

	ret = sdio_memcpy_fromio(func, buf, d->reg_io_port, 4);
	sdio_release_host(func);
	if (ret) {
		dev_err_ratelimited(d->dev, "reg read 0x%08x: data read "
				    "failed %d\n", addr, ret);
		SSV6XXX_NG_BUS_ERR(d, reg_err);
		*val = 0xffffffff;
		return ret;
	}

	*val = (u32)buf[0] | ((u32)buf[1] << 8) | ((u32)buf[2] << 16) |
	       ((u32)buf[3] << 24);

	SSV6XXX_NG_BUS_OK(d);
	/*
	 * Per-access trace, gated by the `regs_trace` parameter as well as by
	 * dynamic debug: this helper is on the frame path whenever the address
	 * is ADR_SYSTEM_INFORMATION_REG, which the RX drain reads once per
	 * received frame plus once per pass (spec.md §5.1, §8.3).
	 */
	if (ssv6xxx_ng_regs_trace())
		dev_dbg(d->dev, "reg read 0x%08x = 0x%08x (4)\n", addr, *val);

	return 0;
}

int ssv6xxx_ng_write_reg(struct ssv6xxx_ng_dev *d, u32 addr, u32 val)
{
	struct sdio_func *func = d->func;
	u8 *buf = d->io_buf;
	int ret;

	ssv6xxx_ng_reg_encode(buf, addr, val);

	SSV6XXX_NG_STAT_INC(d, cmd53_reg);
	sdio_claim_host(func);
	ret = sdio_memcpy_toio(func, d->reg_io_port, buf, 8);
	sdio_release_host(func);

	if (ret) {
		dev_err_ratelimited(d->dev, "reg write 0x%08x = 0x%08x (8) "
				    "failed %d\n", addr, val, ret);
		SSV6XXX_NG_BUS_ERR(d, reg_err);
		return ret;
	}

	SSV6XXX_NG_BUS_OK(d);
	if (ssv6xxx_ng_regs_trace())
		dev_dbg(d->dev, "reg write 0x%08x = 0x%08x (8)\n", addr, val);

	return 0;
}

/*
 * Zero a 4-byte aligned run of register-space words under ONE host claim.
 *
 * Same CMD53 per word as write_reg() - same order, same encoding - but a
 * single claim/release instead of one per word: init_mac() zeroes the 560-byte
 * security block of each of the eight WSIDs (8 x 140 words), and an outermost
 * claim is not free (pm_runtime_get_sync() on the 0->1 transition,
 * pm_runtime_put_autosuspend() on the way back). Since init_mac() runs on every
 * ->start, that was 1120 round trips per ifup; now it is eight.
 *
 * Logging follows the register-access rule: one line per block at debug level
 * (a per-word line would be 1120 lines), the failing address at error level.
 */
int ssv6xxx_ng_write_zero_block(struct ssv6xxx_ng_dev *d, u32 addr, u32 size)
{
	struct sdio_func *func = d->func;
	u8 *buf = d->io_buf;
	u32 off;
	int ret = 0;

	if (size % 4) {
		dev_err(d->dev, "zero block 0x%08x: %u is not a multiple of 4\n",
			addr, size);
		return -EINVAL;
	}

	sdio_claim_host(func);
	for (off = 0; off < size; off += 4) {
		ssv6xxx_ng_reg_encode(buf, addr + off, 0);
		SSV6XXX_NG_STAT_INC(d, cmd53_reg);
		ret = sdio_memcpy_toio(func, d->reg_io_port, buf, 8);
		if (ret)
			break;
	}
	sdio_release_host(func);

	if (ret) {
		dev_err_ratelimited(d->dev, "zero block 0x%08x (%u bytes): word "
				    "0x%08x failed %d\n", addr, size, addr + off,
				    ret);
		SSV6XXX_NG_BUS_ERR(d, reg_err);
		return ret;
	}

	SSV6XXX_NG_BUS_OK(d);
	dev_dbg(d->dev, "zero block 0x%08x (%u bytes, %u words)\n", addr, size,
		size / 4);

	return 0;
}

int ssv6xxx_ng_reg_set_bits(struct ssv6xxx_ng_dev *d, u32 addr, u32 set,
			    u32 clr)
{
	u32 val;
	int ret;

	ret = ssv6xxx_ng_read_reg(d, addr, &val);
	if (ret)
		return ret;

	val &= ~clr;
	val |= set;

	return ssv6xxx_ng_write_reg(d, addr, val);
}

int ssv6xxx_ng_write_sram(struct ssv6xxx_ng_dev *d, u32 addr, const u8 *data,
			  u32 size)
{
	struct sdio_func *func = d->func;
	int ret;

	ret = ssv6xxx_ng_write_reg(d, SSV6XXX_NG_SRAM_WRITE_ADDR, addr);
	if (ret)
		return ret;

	sdio_claim_host(func);

	ssv6xxx_ng_sdio_writeb_nc(d, SSV6XXX_NG_REG_FN1_STATUS, 0x2, &ret);
	if (ret) {
		dev_err(d->dev, "sram 0x%08x: status raise failed %d\n",
			addr, ret);
		SSV6XXX_NG_BUS_ERR(d, byte_err);
		goto out;
	}

	SSV6XXX_NG_STAT_INC(d, cmd53_sram);
	ret = sdio_memcpy_toio(func, d->data_io_port, (void *)data, size);
	if (ret) {
		int drop_err = 0;

		dev_err(d->dev, "sram 0x%08x: write of %u bytes failed %d\n",
			addr, size, ret);
		SSV6XXX_NG_BUS_ERR(d, sram_err);
		/*
		 * Drop REG_Fn1_STATUS before leaving: it was raised above and
		 * the next SRAM write (firmware download retry) must not start
		 * with it already asserted. Best effort - the payload error is
		 * what the caller has to see.
		 */
		ssv6xxx_ng_sdio_writeb_nc(d, SSV6XXX_NG_REG_FN1_STATUS, 0,
					  &drop_err);
		if (drop_err) {
			dev_err(d->dev, "sram 0x%08x: status drop after "
				"failure failed %d\n", addr, drop_err);
			SSV6XXX_NG_BUS_ERR(d, byte_err);
		}
		goto out;
	}

	ssv6xxx_ng_sdio_writeb_nc(d, SSV6XXX_NG_REG_FN1_STATUS, 0, &ret);
	if (ret) {
		dev_err(d->dev, "sram 0x%08x: status drop failed %d\n",
			addr, ret);
		SSV6XXX_NG_BUS_ERR(d, byte_err);
	} else {
		SSV6XXX_NG_BUS_OK(d);
		dev_dbg(d->dev, "sram write 0x%08x (%u bytes)\n", addr, size);
	}

out:
	sdio_release_host(func);
	return ret;
}

/* ------------------------------------------------------------------------ */
/* Byte access: claiming wrappers (CCCR / FBR space)                        */
/* ------------------------------------------------------------------------ */

static int ssv6xxx_ng_sdio_readb(struct ssv6xxx_ng_dev *d, u8 reg, u8 *val)
{
	struct sdio_func *func = d->func;
	int ret;
	u8 v;

	sdio_claim_host(func);
	v = ssv6xxx_ng_sdio_readb_nc(d, reg, &ret);
	sdio_release_host(func);

	if (ret) {
		dev_err_ratelimited(d->dev, "byte read 0x%02x failed %d\n",
				    reg, ret);
		SSV6XXX_NG_BUS_ERR(d, byte_err);
		return ret;
	}

	SSV6XXX_NG_BUS_OK(d);

	if (val)
		*val = v;

	return 0;
}

static int ssv6xxx_ng_sdio_writeb(struct ssv6xxx_ng_dev *d, u8 reg, u8 val)
{
	struct sdio_func *func = d->func;
	int ret;

	sdio_claim_host(func);
	ssv6xxx_ng_sdio_writeb_nc(d, reg, val, &ret);
	sdio_release_host(func);

	if (ret) {
		dev_err_ratelimited(d->dev, "byte write 0x%02x = 0x%02x "
				    "failed %d\n", reg, val, ret);
		SSV6XXX_NG_BUS_ERR(d, byte_err);
		return ret;
	}

	SSV6XXX_NG_BUS_OK(d);

	return 0;
}

/* ------------------------------------------------------------------------ */
/* Frame transfer                                                           */
/* ------------------------------------------------------------------------ */

/*
 * Send one HCI frame. `buf` must be physically contiguous: callers pass
 * skb->data (kmalloc backed) or the kmalloc'd bounce buffer, never a vmalloc
 * address - sdio_memcpy_toio() walks the buffer page by page. May be called
 * with the host already claimed (the TX drain holds it across the whole
 * drain): a nested sdio_claim_host() is only a counter bump.
 *
 * The transfer moves sdio_align_size(len) bytes, so a buffer that does not back
 * that length is read past its end: callers with an skb go through
 * ssv6xxx_ng_bus_write_skb(), which zero-pads it.
 *
 * -EILSEQ/-ETIMEDOUT are retried once, as the vendor does.
 */
int ssv6xxx_ng_bus_write(struct ssv6xxx_ng_dev *d, const void *buf, size_t len)
{
	struct sdio_func *func = d->func;
	int writesize, ret, retries = 0;

	sdio_claim_host(func);
	writesize = sdio_align_size(func, len);
	do {
		/*
		 * Counted per attempt, not per call: a retry is a second
		 * request on the bus and a second write of the same bytes,
		 * so both counters describe bus load only if they move with
		 * the loop.
		 */
		SSV6XXX_NG_STAT_INC(d, cmd53_tx);
		SSV6XXX_NG_STAT_ADD(d, bytes_tx, writesize);
		ret = sdio_memcpy_toio(func, d->data_io_port, (void *)buf,
				       writesize);
		if (ret == -EILSEQ || ret == -ETIMEDOUT) {
			retries++;
			dev_dbg(d->dev, "frame write of %u bytes: retry %d\n",
				(unsigned int)writesize, retries);
			continue;
		}
		break;
	} while (retries < 2);
	sdio_release_host(func);

	if (ret) {
		dev_err_ratelimited(d->dev, "frame write of %u bytes failed "
				    "%d\n", (unsigned int)writesize, ret);
		SSV6XXX_NG_BUS_ERR(d, frame_err_tx);
		return ret;
	}

	SSV6XXX_NG_BUS_OK(d);

	return 0;
}

/*
 * Send one HCI frame held in an skb, keeping the SDIO transfer inside the
 * buffer: sdio_memcpy_toio() moves sdio_align_size(len) bytes, so a frame whose
 * length is not a block multiple makes the DMA read up to one block past
 * skb->data. The card takes the frame length from the descriptor and discards
 * the pad, so it is zeroed here and trimmed back afterwards.
 *
 * The vendor transfers the same aligned size straight from the caller's buffer
 * (hwif/sdio/sdio.c:727-758) and only bounces when the pointer is not 4-byte
 * aligned, so the over-read is inherited rather than new; padding removes it
 * where the skb still has tailroom and leaves the same bounded read (inside the
 * skb's own slab) when it has not.
 */
int ssv6xxx_ng_bus_write_skb(struct ssv6xxx_ng_dev *d, struct sk_buff *skb)
{
	unsigned int len = skb->len;
	unsigned int pad = sdio_align_size(d->func, len) - len;
	int ret;

	if (pad && skb_tailroom(skb) >= pad)
		skb_put_zero(skb, pad);
	else
		pad = 0;

	ret = ssv6xxx_ng_bus_write(d, skb->data, len);

	if (pad)
		skb_trim(skb, len);

	return ret;
}

/*
 * One snapshot of the RX drain inputs: the staged length and the RX gate, from
 * one 32-bit read of ADR_SYSTEM_INFORMATION_REG through the register window
 * (bits 0-15 length, bit 16 gate). Two requests - the address write and the data
 * read - under one host claim, which the caller (the RX drain, holding the host
 * for its whole batch) makes a counter bump.
 *
 * The two alternatives were measured and closed (spec.md §5.1):
 *
 *  - three CMD52s - INT_STATUS at 0x08 plus the two CARD_PKT_LEN bytes at
 *    0x10/0x11, which is what the vendor reads - is what this replaced: 3 of the
 *    4.4 bus requests a received frame cost, ~105 us of its ~218 us;
 *  - one CMD53 over the same span (10 bytes, since the length sits 8 past the
 *    status) times out (-110) in every form - incrementing, fixed address, 10
 *    bytes, 2 bytes, a single byte - so the Fn1 byte registers answer no
 *    IO_RW_EXTENDED at all.
 *
 * The register fields, by contrast, are defined by the vendor's generated headers
 * (GET_RX_PACKET_LENGTH2, RX_INT1) and read by no vendor code, which is why they
 * were compared against the byte reads on every snapshot of a measured session
 * before this became the only path: 54132 snapshots, zero disagreements, exactly
 * one per frame plus one per drain run.
 */

int ssv6xxx_ng_rx_peek_status(struct ssv6xxx_ng_dev *d, u8 *status, u16 *len)
{
	u32 val = 0;
	int ret;

	*status = 0;
	*len = 0;

	ret = ssv6xxx_ng_read_reg(d, ADR_SYSTEM_INFORMATION_REG, &val);
	if (ret)
		return ret;

	*len = val & SSV6XXX_NG_SYSINFO_RX_LEN_MASK;
	if (val & SSV6XXX_NG_SYSINFO_RX_INT)
		*status = SSV6XXX_NG_INT_RX;

	return 0;
}

/*
 * Read one pending frame from the data window, consuming it: one CMD53 of
 * `readsize` (block-aligned) bytes into `buf`, which must be physically
 * contiguous (callers pass skb->data or a kmalloc'd buffer, never vmalloc).
 *
 * readsize is an unsigned int, not a u16: sdio_align_size() rounds up to the
 * block size, and a staged length near 64 KiB aligns to 65536, which truncated
 * to 0 in a u16 - the transfer then moved nothing, the frame stayed staged and
 * CARD_PKT_LEN never cleared (a wedged RX path). Every caller rejects a size
 * above SSV6XXX_NG_MAX_FRAME_SIZE before getting here.
 */
int ssv6xxx_ng_bus_read_frame(struct ssv6xxx_ng_dev *d, void *buf,
			      unsigned int readsize)
{
	struct sdio_func *func = d->func;
	int ret;

	SSV6XXX_NG_STAT_INC(d, cmd53_rx);
	SSV6XXX_NG_STAT_ADD(d, bytes_rx, readsize);
	sdio_claim_host(func);
	ret = sdio_memcpy_fromio(func, buf, d->data_io_port, readsize);
	sdio_release_host(func);

	if (ret) {
		dev_dbg(d->dev, "frame read of %u bytes failed %d\n",
			readsize, ret);
		SSV6XXX_NG_BUS_ERR(d, frame_err_rx);
		return ret;
	}

	SSV6XXX_NG_BUS_OK(d);

	return 0;
}

/*
 * Consume a staged frame the driver cannot parse (larger than the RX buffer,
 * e.g. an oversized A-MSDU): the card keeps the frame staged until it has
 * been read in full - refusing it would wedge the whole RX path on this one
 * packet forever. The frame is read in one transfer of the usual shape into
 * a scratch buffer and dropped. The scratch buffer is allocated with the
 * host released: GFP_KERNEL may sleep and a claimed host would stall the
 * SDIO IRQ thread (the frame stays staged meanwhile, nothing is lost).
 */
int ssv6xxx_ng_bus_read_discard(struct ssv6xxx_ng_dev *d, unsigned int readsize)
{
	void *scratch;
	int ret;

	scratch = kmalloc(readsize, GFP_KERNEL);
	if (!scratch)
		return -ENOMEM;

	ret = ssv6xxx_ng_bus_read_frame(d, scratch, readsize);
	kfree(scratch);

	return ret;
}

/* ------------------------------------------------------------------------ */
/* Interrupt                                                                */
/* ------------------------------------------------------------------------ */

/*
 * Mask writer core. @mask is a raw Fn1 register value (1 = masked); the
 * HCI-level enabled-bits bookkeeping applies ssv6xxx_ng_irq_mask_to_reg()
 * before calling this. The caller serialises mask writers with
 * d->hci_mutex: the HCI drain is reached both from the ordered workqueue
 * and from the RX read stage (d->rx_wq), so the cache check/write/update
 * must not interleave - an interleaved pair could leave the cache
 * describing a register value a later writer already replaced, and a
 * then-idempotent mask change would be skipped with the wrong mask left
 * programmed.
 */
int ssv6xxx_ng_irq_setmask_nolock(struct ssv6xxx_ng_dev *d, u8 mask)
{
	int ret;

	/*
	 * The register holds the value that was written last: hci_work()
	 * flips RESOURCE_LOW on and off once per TX kick, which on an idle
	 * bus would otherwise cost two CMD52 writes every 10 ms.
	 */
	if (d->int_mask_written_valid && d->int_mask_written == mask)
		return 0;

	ret = ssv6xxx_ng_sdio_writeb(d, SSV6XXX_NG_REG_INT_MASK, mask);
	if (!ret) {
		d->int_mask_written = mask;
		d->int_mask_written_valid = true;
	}
	return ret;
}

int ssv6xxx_ng_irq_getstatus(struct ssv6xxx_ng_dev *d, u8 *status)
{
	return ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_INT_STATUS, status);
}

int ssv6xxx_ng_irq_trigger(struct ssv6xxx_ng_dev *d)
{
	return ssv6xxx_ng_sdio_writeb(d, SSV6XXX_NG_REG_INT_TRIGGER, 0x2);
}

/*
 * SDIO IRQ handler: runs in the mmc IRQ thread with the host already
 * claimed, so SDIO I/O may sleep here (the vendor ISR reads status and
 * drains both sources inline in the same thread). Read the status once and
 * route the enabled sources: an INT_RX assert queues the RX read stage, a
 * RESOURCE_LOW assert kicks the HCI TX drain (which masks the bit off when
 * the queues are empty - without that routing a latched RESOURCE_LOW keeps
 * DAT1 asserted and the ISR re-fires forever doing nothing).
 * Actual SDIO reads/writes and every mac80211 call stay on the workqueues.
 *
 * The three counters are the measurement of that re-firing: isr_calls is one
 * per status read here, isr_rx/isr_resource_low one per source seen asserted.
 * isr_calls / rx_frames is what a per-frame assert looks like (and anything
 * above it is the handler re-entering on a source nobody has masked yet,
 * each entry costing one CMD52 and a queue_work()).
 */
static void ssv6xxx_ng_sdio_isr(struct sdio_func *func)
{
	struct ssv6xxx_ng_dev *d = sdio_get_drvdata(func);
	u8 status = 0;
	int ret;

	if (!d || !d->started || !d->wq)
		return;

	SSV6XXX_NG_STAT_INC(d, isr_calls);
	ret = ssv6xxx_ng_irq_getstatus(d, &status);
	if (ret) {
		dev_err_ratelimited(&func->dev, "ssv6xxx_ng: sdio: isr: status "
			"read failed %d\n", ret);
		return;
	}

	dev_dbg_ratelimited(&func->dev, "ssv6xxx_ng: sdio: isr status 0x%02x\n",
			    status);

	if (status & SSV6XXX_NG_INT_RX) {
		SSV6XXX_NG_STAT_INC(d, isr_rx);
		ssv6xxx_ng_rx_queue(d);
	}
	if (status & SSV6XXX_NG_INT_RESOURCE_LOW) {
		SSV6XXX_NG_STAT_INC(d, isr_resource_low);
		queue_work(d->tx_wq, &d->hci_kick_work);
	}
}

int ssv6xxx_ng_irq_claim(struct ssv6xxx_ng_dev *d)
{
	struct sdio_func *func = d->func;
	int ret;

	if (d->irq_claimed)
		return 0;

	sdio_claim_host(func);
	ret = sdio_claim_irq(func, ssv6xxx_ng_sdio_isr);
	sdio_release_host(func);

	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: sdio init: sdio_claim_irq "
			"failed %d\n", ret);
		return ret;
	}

	d->irq_claimed = true;
	dev_dbg(d->dev, "ssv6xxx_ng: sdio init: irq claimed\n");

	return 0;
}

void ssv6xxx_ng_irq_release(struct ssv6xxx_ng_dev *d)
{
	struct sdio_func *func = d->func;
	int ret;

	if (!d->irq_claimed)
		return;

	sdio_claim_host(func);
	ret = sdio_release_irq(func);
	sdio_release_host(func);

	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: sdio init: sdio_release_irq "
			"failed %d\n", ret);
		return;
	}

	d->irq_claimed = false;
	dev_dbg(d->dev, "ssv6xxx_ng: sdio init: irq released\n");
}

/*
 * Vendor ssv6xxx_do_sdio_wakeup(): pulse REG_PMU_WAKEUP (0x01, 10 ms, 0x00).
 * Takes the func, not the device: probe calls it before the device exists,
 * which is why these two CMD52s stay outside the cmd52 counter - the /stats
 * request arithmetic describes the running interface, not probe.
 */
static int ssv6xxx_ng_sdio_pmu_wakeup(struct sdio_func *func)
{
	int err = 0;

	sdio_claim_host(func);
	sdio_writeb(func, 0x01, SSV6XXX_NG_REG_PMU_WAKEUP, &err);
	msleep(10);
	sdio_writeb(func, 0x00, SSV6XXX_NG_REG_PMU_WAKEUP, &err);
	sdio_release_host(func);

	return err;
}

/*
 * Vendor ssv6xxx_sdio_trigger_pmu() (hwif/sdio/sdio.c:1336): route all three RX
 * flows to the trash can, so the firmware neither transmits nor hands the host
 * anything, then send SSV6XXX_HOST_CMD_PS with dummy = 0 (the
 * non-SSV_WAKEUP_HOST branch is the one the vendor build compiles - no config
 * defines it).
 *
 * Two callers, which differ only in what follows it: interface_reset() (the
 * firmware is wedged and gets a PMU pulse next) and system suspend (the host is
 * going away, so the card is put in power save first). Callers serialise it
 * against the two SDIO stages, drain_mutex then rx_mutex, as interface_reset()
 * does: the PS command must not land between two frames of a TX drain - which
 * holds the host for its whole round - nor in the middle of an RX batch.
 */
static int ssv6xxx_ng_sdio_trigger_pmu(struct ssv6xxx_ng_dev *d)
{
	struct cfg_host_cmd *host_cmd = &d->reset_cmd;

	ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_MNG,
			     M_ENG_MACRX | (M_ENG_TRASH_CAN << 4));
	ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_DATA,
			     M_ENG_MACRX | (M_ENG_TRASH_CAN << 4));
	ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_CTRL,
			     M_ENG_MACRX | (M_ENG_TRASH_CAN << 4));

	/*
	 * The command lives in the device struct, not on the stack: bus_write()
	 * hands the buffer to the DMA and a stack object is not guaranteed to
	 * be physically contiguous (CONFIG_VMAP_STACK).
	 */
	memset(host_cmd, 0, sizeof(*host_cmd));
	host_cmd->c_type = HOST_CMD;
	host_cmd->h_cmd = (u8)SSV6XXX_HOST_CMD_PS;
	host_cmd->len = sizeof(*host_cmd);

	return ssv6xxx_ng_bus_write(d, host_cmd, sizeof(*host_cmd));
}

/*
 * Vendor `interface_reset` (ssv6xxx_sdio_reset(), hwif/sdio/sdio.c:1386):
 * ported verbatim. Two steps, in this order:
 *
 *  1. ssv6xxx_sdio_trigger_pmu(): route all three RX flows to the trash can
 *     (the wedged firmware must process nothing while it is being reset) and
 *     send SSV6XXX_HOST_CMD_PS with dummy = 0;
 *  2. ssv6xxx_do_sdio_wakeup(): the PMU pulse, 0x01 - 10 ms - 0x00.
 *
 * The earlier revision did only step 2: a deviation from the vendor exactly
 * on the recovery path, and the firmware came back in a state that wedged
 * again within seconds (churn, 2025-06). The RX flow programming is restored
 * by init_mac(), which ->start() re-runs on every start (vendor
 * ssv6200_start()).
 */
void ssv6xxx_ng_interface_reset(struct ssv6xxx_ng_dev *d)
{
	int err;

	/*
	 * Serialise the sequence against the two SDIO stages. It is reachable
	 * on a live device (set_channel()'s stuck channel-14 lock, init.c), and
	 * the PS command and the PMU pulse must not land between two frames of
	 * a TX drain - which holds the host for its whole round - nor in the
	 * middle of an RX batch. drain_mutex before rx_mutex: no path takes
	 * them in the other order, and neither is taken while holding the
	 * other.
	 */
	mutex_lock(&d->tx.drain_mutex);
	mutex_lock(&d->rx_mutex);

	/*
	 * The firmware is about to be woken; whatever it does to the Fn1
	 * registers, the mask cache must not assume the register survived.
	 * Under hci_mutex, like every other accessor of it: a concurrent
	 * irq_setmask_nolock() would otherwise skip its write against a cache
	 * this store had already invalidated.
	 */
	mutex_lock(&d->hci_mutex);
	d->int_mask_written_valid = false;
	mutex_unlock(&d->hci_mutex);

	/* Step 1: the RX flows to the trash can, then the PS command. */
	err = ssv6xxx_ng_sdio_trigger_pmu(d);
	if (err)
		dev_err(d->dev, "ssv6xxx_ng: reset: PS command failed %d\n",
			err);

	/* Step 2: the PMU pulse. */
	err = ssv6xxx_ng_sdio_pmu_wakeup(d->func);
	if (err)
		dev_err(d->dev, "ssv6xxx_ng: reset: PMU wakeup failed %d\n",
			err);
	else
		dev_dbg(d->dev, "ssv6xxx_ng: reset: PMU wakeup sent\n");

	mutex_unlock(&d->rx_mutex);
	mutex_unlock(&d->tx.drain_mutex);
}

/* ------------------------------------------------------------------------ */
/* Bus clock                                                                */
/* ------------------------------------------------------------------------ */

/*
 * The driver never sets the SDIO bus clock. The vendor pokes host->ios.clock
 * and calls host->ops->set_ios() directly to run at 25 MHz during the firmware
 * download and 50 MHz afterwards; that bypasses the mmc core's ios
 * bookkeeping (bus timing, drive strength, re-tuning, the host's own clock
 * limits), so the clock belongs to the SDIO stack - DT `max-frequency` and the
 * mmc host configuration - and is only read back here for the log.
 */
u32 ssv6xxx_ng_bus_clock(struct ssv6xxx_ng_dev *d)
{
	return d->func->card->host->ios.clock;
}

/* ------------------------------------------------------------------------ */
/* Probe / remove                                                           */
/* ------------------------------------------------------------------------ */



static int ssv6xxx_ng_read_ports(struct ssv6xxx_ng_dev *d)
{
	u32 data_port = 0, reg_port = 0;
	int ret;
	u8 b;

	ret = ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_DATA_IO_PORT_0, &b);
	if (ret)
		return ret;
	data_port |= (u32)b << 0;
	ret = ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_DATA_IO_PORT_1, &b);
	if (ret)
		return ret;
	data_port |= (u32)b << 8;
	ret = ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_DATA_IO_PORT_2, &b);
	if (ret)
		return ret;
	data_port |= (u32)b << 16;

	ret = ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_REG_IO_PORT_0, &b);
	if (ret)
		return ret;
	reg_port |= (u32)b << 0;
	ret = ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_REG_IO_PORT_1, &b);
	if (ret)
		return ret;
	reg_port |= (u32)b << 8;
	ret = ssv6xxx_ng_sdio_readb(d, SSV6XXX_NG_REG_REG_IO_PORT_2, &b);
	if (ret)
		return ret;
	reg_port |= (u32)b << 16;

	if (!data_port || !reg_port) {
		dev_err(d->dev,
			"I/O windows not set: data 0x%x reg 0x%x\n",
			data_port, reg_port);
		return -ENODEV;
	}

	d->data_io_port = data_port;
	d->reg_io_port = reg_port;

	dev_dbg(d->dev, "sdio init: data I/O port 0x%x, reg I/O port 0x%x\n",
		data_port, reg_port);

	return 0;
}

static void ssv6xxx_ng_free_buffers(struct ssv6xxx_ng_dev *d)
{
	ssv6xxx_ng_tables_free(d);
	kfree(d->rx_buf);
	kfree(d->fw_buf);
	d->rx_buf = NULL;
	d->fw_buf = NULL;
}

static int ssv6xxx_ng_alloc_buffers(struct ssv6xxx_ng_dev *d)
{
	int ret;

	d->fw_buf = kmalloc(SSV6XXX_NG_FW_BLOCK_SIZE, GFP_KERNEL);
	if (!d->fw_buf)
		return -ENOMEM;

	d->rx_buf = kmalloc(SSV6XXX_NG_MAX_FRAME_SIZE, GFP_KERNEL);
	if (!d->rx_buf) {
		kfree(d->fw_buf);
		d->fw_buf = NULL;
		return -ENOMEM;
	}

	/* The per-device table copies, before init_hw() patches them. */
	ret = ssv6xxx_ng_tables_alloc(d);
	if (ret) {
		ssv6xxx_ng_free_buffers(d);
		return ret;
	}

	return 0;
}

static int ssv6xxx_ng_probe(struct sdio_func *func,
			    const struct sdio_device_id *id)
{
	struct ssv6xxx_ng_dev *d;
	struct ieee80211_hw *hw;
	unsigned int crystal;
	u32 tx_power;
	int ret;

	dev_dbg(&func->dev, "ssv6xxx_ng: probe: vendor 0x%04x device 0x%04x "
		"function %u\n", func->vendor, func->device, func->num);

	if (func->num != SSV6XXX_NG_SDIO_FUNC_NUM) {
		dev_dbg(&func->dev, "ssv6xxx_ng: probe: function %u not ours\n",
			func->num);
		return -ENODEV;
	}

	hw = ieee80211_alloc_hw(sizeof(struct ssv6xxx_ng_dev),
				&ssv6xxx_ng_ops_template);
	if (!hw)
		return -ENOMEM;

	d = hw->priv;
	d->hw = hw;
	d->dev = &func->dev;
	d->func = func;
	d->hw_chan = -1;
	mutex_init(&d->lock);
	mutex_init(&d->mem_mutex);
	mutex_init(&d->rx_mutex);
	mutex_init(&d->hci_mutex);
	spin_lock_init(&d->int_lock);
	/*
	 * Device-lifetime, not tx_alloc()'s: interface_reset() takes
	 * drain_mutex and rx_mutex and is reachable from set_channel(), which
	 * init_hw() calls during probe, before tx_alloc() runs.
	 */
	mutex_init(&d->tx.drain_mutex);
	mutex_init(&d->tx.queue_mutex);
	spin_lock_init(&d->tx.fc_lock);
	d->int_mask_written_valid = false;
	skb_queue_head_init(&d->tx_pending);

	SET_IEEE80211_DEV(hw, &func->dev);
	sdio_set_drvdata(func, d);

	func->card->quirks |= MMC_QUIRK_LENIENT_FN0;
	func->card->quirks |= MMC_QUIRK_BLKSZ_FOR_BYTE_MODE;

	/*
	 * Vendor probe: ssv6xxx_do_sdio_wakeup(), after the quirks and before
	 * ssv6xxx_sdio_power_on() enables the function. Unconditional here:
	 * the vendor compiles that call only under CONFIG_PM because its PM
	 * block happens to live there, but the pulse is a chip wakeup on
	 * REG_PMU_WAKEUP and interface_reset() sends the same one regardless
	 * of the kernel configuration (ssv6xxx_ng_sdio_reset(), below).
	 */
	ret = ssv6xxx_ng_sdio_pmu_wakeup(func);
	if (ret)
		dev_warn(d->dev, "ssv6xxx_ng: probe: PMU wakeup failed %d\n",
			 ret);
	else
		dev_dbg(d->dev, "ssv6xxx_ng: probe: PMU wakeup sent\n");

	sdio_claim_host(func);
	ret = sdio_enable_func(func);
	sdio_release_host(func);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: sdio_enable_func "
			"failed %d\n", ret);
		goto err_free_hw;
	}

	/*
	 * One request per transfer, the invariant the per-request counters are
	 * read with (§5.1): nothing this driver moves exceeds the 511-block
	 * cap of IO_RW_EXTENDED, so sdio_io_rw_ext_helper() never splits a
	 * call into two requests and a counter increment is one request.
	 */
	BUILD_BUG_ON(SSV6XXX_NG_FW_BLOCK_SIZE / SSV6XXX_NG_DEF_BLOCK_SIZE > 511);
	BUILD_BUG_ON(SSV6XXX_NG_MAX_FRAME_SIZE / SSV6XXX_NG_DEF_BLOCK_SIZE > 511);

	sdio_claim_host(func);
	ret = sdio_set_block_size(func, SSV6XXX_NG_DEF_BLOCK_SIZE);
	sdio_release_host(func);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: sdio init: block size %u "
			"failed %d\n", SSV6XXX_NG_DEF_BLOCK_SIZE, ret);
		goto err_disable;
	}

	ret = ssv6xxx_ng_read_ports(d);
	if (ret)
		goto err_disable;

	/* Output timing and Fn1 status, exactly as the vendor sets them. */
	ret = ssv6xxx_ng_sdio_writeb(d, SSV6XXX_NG_REG_OUTPUT_TIMING,
				     SSV6XXX_NG_DEF_OUTPUT_TIMING);
	if (ret)
		dev_warn(d->dev, "ssv6xxx_ng: sdio init: output timing "
			 "write failed %d\n", ret);

	ret = ssv6xxx_ng_sdio_writeb(d, SSV6XXX_NG_REG_FN1_STATUS, 0);
	if (ret)
		dev_warn(d->dev, "ssv6xxx_ng: sdio init: Fn1 status clear "
			 "failed %d\n", ret);

	/*
	 * No interrupt-mask write here: the vendor writes raw 0xff (all
	 * sources masked) at the same point, but nothing can assert before
	 * ->start anyway - the chip is held in reset during the firmware
	 * download and sdio_claim_irq() only happens in hci_start(), which
	 * programs the real mask (0x7e) right after the claim. The register
	 * keeps its reset default until then; a source latched in that window
	 * is routed by the ISR like any other. Writing the enabled mask 0xff
	 * here would clear the register instead (1 = masked) and enable every
	 * source - the opposite of the vendor's intent.
	 */
	ret = ssv6xxx_ng_alloc_buffers(d);
	if (ret)
		goto err_disable;

	ret = ssv6xxx_ng_read_chip_info(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: chip identity read "
			"failed %d\n", ret);
		goto err_buffers;
	}

	ret = ssv6xxx_ng_efuse_read(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: efuse read failed %d\n",
			ret);
		goto err_buffers;
	}

	d->ops = ssv6xxx_ng_ops_by_identity(d->sh.cfg.chip_identity);
	if (!d->ops) {
		dev_err(d->dev, "ssv6xxx_ng: probe: unsupported chip "
			"identity 0x%08x\n", d->sh.cfg.chip_identity);
		ret = -ENODEV;
		goto err_buffers;
	}

	dev_dbg(d->dev, "ssv6xxx_ng: probe: %s (identity 0x%08x)\n",
		d->ops->name, d->sh.cfg.chip_identity);

	/*
	 * Identity summary, at info level: chip, factory tag, revision and what
	 * the efuse was programmed with. It is the only place these reach
	 * dmesg without dynamic debug, so a support report identifies the part
	 * from the log alone (spec.md §8).
	 *
	 * The efuse line reads cfg.maddr[0] before select_mac(): at this point
	 * that is still exactly what the efuse holds, and the line after it
	 * names the address the interface will actually use and its source.
	 */
	dev_info(d->dev, "ssv6xxx_ng: chip: %s (identity 0x%08x), id '%s', "
		 "tag 0x%016llx\n", d->ops->name, d->sh.cfg.chip_identity,
		 d->sh.chip_id, (unsigned long long)d->sh.chip_tag);
	dev_info(d->dev, "ssv6xxx_ng: efuse: mac %pM, r_cal 0x%02x sar 0x%02x "
		 "xtal_off 0x%02x txp1 0x%02x txp2 0x%02x\n",
		 d->sh.cfg.maddr[0], (u8)d->sh.cfg.r_calbration_result,
		 (u8)d->sh.cfg.sar_result,
		 (u8)d->sh.cfg.crystal_frequency_offset,
		 (u8)d->sh.cfg.tx_power_index_1,
		 (u8)d->sh.cfg.tx_power_index_2);

	ret = ssv6xxx_ng_efuse_select_mac(d);
	if (ret)
		goto err_buffers;

	/*
	 * The static config the radio bring-up reads back, then the radio
	 * itself: the vendor runs ssv6xxx_init_hw() in ssv6xxx_init_device()
	 * before ieee80211_register_hw(), so the PHY, the RF table and the
	 * default channel are up while the interface still does not exist.
	 */
	ssv6xxx_ng_config_init(d);

	ret = ssv6xxx_ng_init_hw(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: PHY init failed %d\n", ret);
		goto err_buffers;
	}

	/*
	 * PHY summary at info level, from what init_hw() actually programmed:
	 * crystal and regulator are the config the tables were patched with,
	 * TX gain is the ADR_TX_GAIN_FACTOR value that ended up in the image
	 * (revision default plus the module parameters), split into the four
	 * TX_SCALE fields the RF block reads. The per-band offset the efuse
	 * adds on top of this is applied per channel, in set_channel().
	 */
	switch (d->sh.cfg.crystal_type) {
	case SSV6XXX_IQK_CFG_XTAL_26M:
		crystal = 26;
		break;
	case SSV6XXX_IQK_CFG_XTAL_40M:
		crystal = 40;
		break;
	default:
		crystal = 24;
		break;
	}

	tx_power = d->sh.tx_power_setting;
	dev_info(d->dev, "ssv6xxx_ng: phy: crystal %u MHz, declared EIRP %u dBm, "
		 "%s regulator, TX gain gn/b %u/%u%s, TX_SCALE 11b 0x%02x "
		 "11b_0d5 0x%02x 11g 0x%02x 11g_0d5 0x%02x, default channel %u\n",
		 crystal, ssv6xxx_ng_tx_max_eirp_dbm(),
		 d->sh.cfg.volt_regulator == SSV6XXX_VOLT_DCDC_CONVERT ?
		 "DCDC" : "LDO",
		 d->sh.cfg.wifi_tx_gain_level_gn,
		 d->sh.cfg.wifi_tx_gain_level_b,
		 (d->sh.cfg.wifi_tx_gain_level_gn ||
		  d->sh.cfg.wifi_tx_gain_level_b) ? "" : " (chip default)",
		 tx_power & 0xff, (tx_power >> 8) & 0xff,
		 (tx_power >> 16) & 0xff, (tx_power >> 24) & 0xff,
		 d->sh.cfg.def_chan);

	/*
	 * init_mac() also runs here, so the MAC soft reset, the WSID packet
	 * buffers, the PHY info tables and the decision table are programmed
	 * before the interface exists; ->start() re-runs it on every start, as
	 * the vendor's ssv6200_start() does, and releases this set first.
	 */
	ret = ssv6xxx_ng_init_mac(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: MAC init failed %d\n", ret);
		goto err_mac;
	}

	/*
	 * Three workqueues: the ordered one carries every mac80211 delivery
	 * (RX delivery, TX status, ampdu timer) one item at a time, which is
	 * what serialises the delivery; the RX read stage and the HCI TX drain
	 * run on their own unbound workqueues (max_active = 1) so the SDIO I/O
	 * of either direction overlaps the delivery instead of alternating
	 * behind it on the ordered queue, and the two bus directions do not
	 * wait behind each other's mac80211 work (perf-plan.md items 2/4).
	 */
	d->wq = alloc_ordered_workqueue(SSV6XXX_NG_DRV_NAME, 0);
	if (!d->wq) {
		ret = -ENOMEM;
		goto err_mac80211;
	}

	/*
	 * The RX read stage runs at high priority: measured 2026-12-11 on
	 * hardware, `rx_work` waits 927 us on average between `queue_work()`
	 * and its first SDIO read (`rx_wq_lat_ns / rx_wq_lat_n`) - 1.93 s of a
	 * 10 s run spent not reading a card that has frames staged. The queue
	 * is dedicated and single-threaded, so that wait is worker wake-up
	 * latency, exactly what the higher nice cuts (mt76 instead runs a
	 * low-priority RT kthread for the same reason). Not applied to the TX
	 * drain: its rounds are mostly the firmware's resource doorbell and
	 * their 1.4 ms is spent waiting for the RX claim, which a higher
	 * priority would only invert into RX waiting for TX.
	 */
	d->rx_wq = alloc_workqueue(SSV6XXX_NG_DRV_NAME "-rx",
				   WQ_UNBOUND | WQ_HIGHPRI, 1);
	if (!d->rx_wq) {
		ret = -ENOMEM;
		goto err_wq;
	}

	d->tx_wq = alloc_workqueue(SSV6XXX_NG_DRV_NAME "-tx", WQ_UNBOUND, 1);
	if (!d->tx_wq) {
		ret = -ENOMEM;
		goto err_txwq;
	}

	ret = ssv6xxx_ng_hci_alloc(d);
	if (ret)
		goto err_txwq;

	ret = ssv6xxx_ng_tx_alloc(d);
	if (ret)
		goto err_hci;

	ret = ssv6xxx_ng_rx_alloc(d);
	if (ret)
		goto err_tx;

	ret = ssv6xxx_ng_ampdu_init(d);
	if (ret)
		goto err_rx;

	/*
	 * Registration last: ieee80211_register_hw() is what publishes the
	 * netdev, so until it returns nothing in userspace can raise the
	 * interface. Registering earlier (as this did, right after init_hw())
	 * left a window in which an `ip link set up` reached ->start/->tx on a
	 * device whose workqueues, TX/RX state and AC mapping were still being
	 * prepared: queue_work() on a NULL d->wq, and descriptors filled from an
	 * all-zero hw_txqid[].
	 */
	ret = ssv6xxx_ng_mac80211_alloc(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: probe: mac80211 alloc "
			"failed %d\n", ret);
		goto err_ampdu;
	}

	/*
	 * The radio, the MAC and mac80211 are up; only the firmware download is
	 * left, and that waits for ->start.
	 */
	dev_dbg(d->dev, "ssv6xxx_ng: probe: ready, MAC %pM\n", d->mac);

	return 0;

err_ampdu:
	ssv6xxx_ng_ampdu_deinit(d);
err_rx:
	ssv6xxx_ng_rx_free(d);
err_tx:
	ssv6xxx_ng_tx_free(d);
err_hci:
	ssv6xxx_ng_hci_free(d);
err_txwq:
	if (d->tx_wq) {
		destroy_workqueue(d->tx_wq);
		d->tx_wq = NULL;
	}
err_wq:
	if (d->rx_wq) {
		destroy_workqueue(d->rx_wq);
		d->rx_wq = NULL;
	}
	destroy_workqueue(d->wq);
	d->wq = NULL;
err_mac:
	ssv6xxx_ng_deinit_mac(d);
err_mac80211:
	/*
	 * The buffers and mac80211 must be released while d is still valid:
	 * ieee80211_free_hw() takes the private area (this struct) with it.
	 */
	ssv6xxx_ng_free_buffers(d);
	ssv6xxx_ng_mac80211_free(d);
	d = NULL;
err_buffers:
	if (d)
		ssv6xxx_ng_free_buffers(d);
err_disable:
	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);
	sdio_set_drvdata(func, NULL);
	if (d)
		ieee80211_free_hw(hw);
	return ret;

err_free_hw:
	ieee80211_free_hw(hw);
	return ret;
}

static void ssv6xxx_ng_remove(struct sdio_func *func)
{
	struct ssv6xxx_ng_dev *d = sdio_get_drvdata(func);

	if (!d)
		return;

	dev_dbg(&func->dev, "ssv6xxx_ng: remove: start\n");

	d->started = false;

	/*
	 * Order matters: unregistering mac80211 calls ->stop(), which uses the
	 * whole TX stack, so tear down from the top. The device struct lives
	 * in the hw's private area, hence everything below that needs it runs
	 * before ieee80211_free_hw().
	 */
	ssv6xxx_ng_mac80211_unregister(d);

	ssv6xxx_ng_hci_stop(d);

	ssv6xxx_ng_ampdu_deinit(d);
	ssv6xxx_ng_rx_free(d);
	ssv6xxx_ng_tx_free(d);
	ssv6xxx_ng_hci_free(d);

	/* All work items were cancelled above; the queues go with them. */
	if (d->tx_wq) {
		destroy_workqueue(d->tx_wq);
		d->tx_wq = NULL;
	}
	destroy_workqueue(d->rx_wq);
	d->rx_wq = NULL;
	destroy_workqueue(d->wq);
	d->wq = NULL;

	/* The WSID packet buffers belong to the device, not to ->start. */
	ssv6xxx_ng_deinit_mac(d);

	/*
	 * No interrupt-mask write here: hci_stop() (via ->stop) already
	 * programmed 0xff (all sources masked) before releasing the IRQ, and
	 * a write of the enabled mask 0xff would clear the register instead
	 * (1 = masked) - the vendor's raw 0xff at the same point is the
	 * state hci_stop() has already left behind.
	 */
	ssv6xxx_ng_free_buffers(d);

	sdio_claim_host(func);
	sdio_disable_func(func);
	sdio_release_host(func);

	sdio_set_drvdata(func, NULL);

	ieee80211_free_hw(d->hw);

	dev_dbg(&func->dev, "ssv6xxx_ng: remove: done\n");
}

#ifdef CONFIG_PM
/*
 * System suspend/resume, vendor ssv6xxx_sdio_suspend()/resume()
 * (hwif/sdio/sdio.c:1367, :1459) reduced to what this driver needs.
 *
 * mac80211 hands the device over in a known state: with no WoWLAN support
 * (todo.md) cfg80211 leaves every interface and __ieee80211_suspend() calls
 * ->stop(), so by the time this runs the HCI is stopped, the SDIO IRQ is
 * released and every work item is cancelled - the bus is ours alone. On
 * resume ieee80211_reconfig() calls ->start() again, which re-runs init_mac()
 * and re-downloads the firmware, so nothing has to be rebuilt here.
 *
 * Two deliberate deviations, both about not failing the system suspend for a
 * reason that is not the chip's: the vendor pokes the SDIO clock down/up around
 * the suspend (host->ios.clock belongs to the mmc stack, see bus_clock()), and
 * it returns -EINVAL when the host does not advertise MMC_PM_KEEP_POWER - a
 * device-tree property (`keep-power-in-suspend`, drivers/mmc/core/host.c:374),
 * and a failed ->suspend aborts the whole system suspend. Here the capability
 * is reported and the suspend proceeds; the resume path then says what state
 * the chip is in.
 */
static int __maybe_unused ssv6xxx_ng_sdio_suspend(struct device *dev)
{
	struct sdio_func *func = dev_to_sdio_func(dev);
	struct ssv6xxx_ng_dev *d = sdio_get_drvdata(func);
	mmc_pm_flag_t caps;
	int ret;

	if (!d)
		return 0;

	caps = sdio_get_host_pm_caps(func);
	dev_dbg(d->dev, "ssv6xxx_ng: pm: suspend, host PM caps 0x%x\n", caps);

	/* Step 1: tell the firmware the host is going away. */
	mutex_lock(&d->tx.drain_mutex);
	mutex_lock(&d->rx_mutex);
	ret = ssv6xxx_ng_sdio_trigger_pmu(d);
	mutex_unlock(&d->rx_mutex);
	mutex_unlock(&d->tx.drain_mutex);
	if (ret)
		dev_err(d->dev, "ssv6xxx_ng: pm: suspend: PS command failed "
			"%d\n", ret);

	/*
	 * Step 2: keep the card powered. Without the capability the host cuts
	 * the card off and the chip loses the firmware it was running, so the
	 * ->start() that follows the resume rebuilds it from scratch. The
	 * mismatch is a device-tree one, and it is reported as such.
	 */
	d->pm_keep_power = !!(caps & MMC_PM_KEEP_POWER);
	if (!d->pm_keep_power) {
		dev_warn(d->dev, "ssv6xxx_ng: pm: host cannot keep the card "
			 "powered (no MMC_PM_KEEP_POWER, DT "
			 "keep-power-in-suspend); the chip is reset and "
			 "->start() re-initialises it on resume\n");
		return 0;
	}

	ret = sdio_set_host_pm_flags(func, MMC_PM_KEEP_POWER);
	if (ret) {
		d->pm_keep_power = false;
		dev_err(d->dev, "ssv6xxx_ng: pm: suspend: keep-power flag "
			"refused %d\n", ret);
		return 0;
	}

	dev_dbg(d->dev, "ssv6xxx_ng: pm: suspended, card powered\n");

	return 0;
}

/*
 * Vendor ssv6xxx_sdio_resume(): ssv6xxx_do_sdio_wakeup() and the clock back up.
 * The wakeup pulse is the whole job here - the HCI is not running (->stop took
 * it down) and the MAC state the firmware needs is rebuilt by the ->start() that
 * ieee80211_reconfig() runs right after this returns.
 */
static int __maybe_unused ssv6xxx_ng_sdio_resume(struct device *dev)
{
	struct sdio_func *func = dev_to_sdio_func(dev);
	struct ssv6xxx_ng_dev *d = sdio_get_drvdata(func);
	int ret;

	if (!d)
		return 0;

	if (!d->pm_keep_power)
		dev_warn(d->dev, "ssv6xxx_ng: pm: resuming after a power cut, "
			 "the firmware is gone and ->start() reloads it\n");

	mutex_lock(&d->tx.drain_mutex);
	mutex_lock(&d->rx_mutex);
	ret = ssv6xxx_ng_sdio_pmu_wakeup(func);
	mutex_unlock(&d->rx_mutex);
	mutex_unlock(&d->tx.drain_mutex);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: pm: resume: PMU wakeup failed "
			"%d\n", ret);
		/*
		 * Not a resume failure: the chip is either awake or the bus is
		 * gone, and ->start() is where a gone bus has to be reported.
		 */
		return 0;
	}

	dev_dbg(d->dev, "ssv6xxx_ng: pm: resumed, PMU wakeup sent\n");

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ssv6xxx_ng_pm_ops, ssv6xxx_ng_sdio_suspend,
				ssv6xxx_ng_sdio_resume);
#endif /* CONFIG_PM */

static const struct sdio_device_id ssv6xxx_ng_sdio_ids[] = {
	{ SDIO_DEVICE(SSV6XXX_NG_SDIO_VENDOR_ID, SSV6XXX_NG_SDIO_DEVICE_ID) },
	{ },
};
MODULE_DEVICE_TABLE(sdio, ssv6xxx_ng_sdio_ids);

static struct sdio_driver ssv6xxx_ng_sdio_driver = {
	.probe = ssv6xxx_ng_probe,
	.remove = ssv6xxx_ng_remove,
	.name = SSV6XXX_NG_DRV_NAME,
	.id_table = ssv6xxx_ng_sdio_ids,
#ifdef CONFIG_PM
	.drv = {
		.pm = &ssv6xxx_ng_pm_ops,
	},
#endif
};

int ssv6xxx_ng_sdio_register(void)
{
	return sdio_register_driver(&ssv6xxx_ng_sdio_driver);
}

void ssv6xxx_ng_sdio_unregister(void)
{
	sdio_unregister_driver(&ssv6xxx_ng_sdio_driver);
}
