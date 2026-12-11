// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - hardware bring-up: PHY/RF tables, MAC init, channel tuning
 *
 * The order below is the vendor's: ssv6xxx_init_hw() writes the RF table, the
 * PHY table and the pin/clock registers and tunes the default channel;
 * ssv6xxx_init_mac() resets the MAC, allocates the WSID packet buffers,
 * uploads the PHY info tables and the decision table, downloads the firmware
 * and checks its version. Deviating from that order is not cosmetic: the
 * firmware latches several of these registers at boot.
 *
 * Source: reference/ssv6xxx/smac/init.c.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/skbuff.h>
#include <linux/etherdevice.h>
#include <linux/unaligned.h>

#include "ssv6xxx_ng.h"
#include "init.h"
#include "phy_tables.h"
#include "sec.h"

#define SSV6XXX_NG_FAIL_MAX	100
#define SSV6XXX_NG_RETRY_MAX	20

/* Channel calibration rows (reference smac/dev.c:vt_tbl). */
struct ssv6xxx_ng_calib {
	u16 channel_id;
	u32 rf_ctrl_n;
	u32 rf_ctrl_f;
	u16 rf_precision_default;
};

static const struct ssv6xxx_ng_calib vt_tbl[SSV6XXX_IQK_CFG_XTAL_MAX][14] = {
	{	/* 26 MHz */
		{ 1, 0xB9, 0x89D89E, 3859 }, { 2, 0xB9, 0xEC4EC5, 3867 },
		{ 3, 0xBA, 0x4EC4EC, 3875 }, { 4, 0xBA, 0xB13B14, 3883 },
		{ 5, 0xBB, 0x13B13B, 3891 }, { 6, 0xBB, 0x762762, 3899 },
		{ 7, 0xBB, 0xD89D8A, 3907 }, { 8, 0xBC, 0x3B13B1, 3915 },
		{ 9, 0xBC, 0x9D89D9, 3923 }, { 10, 0xBD, 0x000000, 3931 },
		{ 11, 0xBD, 0x627627, 3939 }, { 12, 0xBD, 0xC4EC4F, 3947 },
		{ 13, 0xBE, 0x276276, 3955 }, { 14, 0xBF, 0x13B13B, 3974 },
	},
	{	/* 40 MHz */
		{ 1, 0xf1, 0x333333, 3859 }, { 2, 0xf1, 0xB33333, 3867 },
		{ 3, 0xf2, 0x333333, 3875 }, { 4, 0xf2, 0xB33333, 3883 },
		{ 5, 0xf3, 0x333333, 3891 }, { 6, 0xf3, 0xB33333, 3899 },
		{ 7, 0xf4, 0x333333, 3907 }, { 8, 0xf4, 0xB33333, 3915 },
		{ 9, 0xf5, 0x333333, 3923 }, { 10, 0xf5, 0xB33333, 3931 },
		{ 11, 0xf6, 0x333333, 3939 }, { 12, 0xf6, 0xB33333, 3947 },
		{ 13, 0xf7, 0x333333, 3955 }, { 14, 0xf8, 0x666666, 3974 },
	},
	{	/* 24 MHz */
		{ 1, 0xC9, 0x000000, 3859 }, { 2, 0xC9, 0x6AAAAB, 3867 },
		{ 3, 0xC9, 0xD55555, 3875 }, { 4, 0xCA, 0x400000, 3883 },
		{ 5, 0xCA, 0xAAAAAB, 3891 }, { 6, 0xCB, 0x155555, 3899 },
		{ 7, 0xCB, 0x800000, 3907 }, { 8, 0xCB, 0xEAAAAB, 3915 },
		{ 9, 0xCC, 0x555555, 3923 }, { 10, 0xCC, 0xC00000, 3931 },
		{ 11, 0xCD, 0x2AAAAB, 3939 }, { 12, 0xCD, 0x955555, 3947 },
		{ 13, 0xCE, 0x000000, 3955 }, { 14, 0xCF, 0x000000, 3974 },
	},
};

int ssv6xxx_ng_rf_enable(struct ssv6xxx_ng_dev *d)
{
	return ssv6xxx_ng_reg_set_bits(d, 0xce010000, (0x02 << 12),
				       (0x03 << 12));
}

int ssv6xxx_ng_rf_disable(struct ssv6xxx_ng_dev *d)
{
	return ssv6xxx_ng_reg_set_bits(d, 0xce010000, (0x01 << 12),
				       (0x03 << 12));
}

/* ------------------------------------------------------------------------ */
/* Packet buffer allocator                                                  */
/* ------------------------------------------------------------------------ */

/* 1 = mailbox full, 0 = space, <0 = the status read itself failed. */
static int ssv6xxx_ng_mcu_input_full(struct ssv6xxx_ng_dev *d)
{
	u32 regval = 0;
	int ret;

	ret = ssv6xxx_ng_read_reg(d, ADR_MCU_STATUS, &regval);
	if (ret)
		return ret;

	return !!(regval & CH0_FULL_MSK);
}

u32 ssv6xxx_ng_pbuf_alloc(struct ssv6xxx_ng_dev *d, u32 size, int type)
{
	u32 regval = 0, pad;
	u32 page_cnt;
	int cnt = SSV6XXX_NG_RETRY_MAX;

	page_cnt = (size + ((1 << SSV6XXX_NG_HW_MMU_PAGE_SHIFT) - 1)) >>
		   SSV6XXX_NG_HW_MMU_PAGE_SHIFT;

	mutex_lock(&d->mem_mutex);
	pad = size % 4;
	size += pad;

	do {
		ssv6xxx_ng_write_reg(d, ADR_WR_ALC, size | (type << 16));
		ssv6xxx_ng_read_reg(d, ADR_WR_ALC, &regval);
		if (regval == 0) {
			cnt--;
			msleep(1);
		} else {
			break;
		}
	} while (cnt);

	if (type == 1 /* TX_BUF */ && regval != 0) {
		/*
		 * Accounting on success only: on a failed allocation the
		 * hardware never received the pages, and page_count[0] is the
		 * ID of the WSID 0 packet buffer - taking page_cnt away there
		 * would corrupt the shared accounting.
		 */
		d->sh.tx_page_available -= page_cnt;
		d->sh.page_count[SSV6XXX_NG_PACKET_ADDR_2_ID(regval)] =
			page_cnt;
	}
	mutex_unlock(&d->mem_mutex);

	if (regval == 0)
		dev_err(d->dev, "ssv6xxx_ng: pbuf: allocation of %u bytes "
			"(type %d) failed\n", size, type);
	else
		dev_dbg(d->dev, "ssv6xxx_ng: pbuf: %u bytes (type %d, %u "
			"pages) at 0x%08x\n", size, type, page_cnt, regval);

	return regval;
}

bool ssv6xxx_ng_pbuf_free(struct ssv6xxx_ng_dev *d, u32 pbuf_addr)
{
	u32 regval;
	u8 *page_cnt;
	u16 fails = 0;
	int ret;

	page_cnt = &d->sh.page_count[
		SSV6XXX_NG_PACKET_ADDR_2_ID(pbuf_addr)];

	while ((ret = ssv6xxx_ng_mcu_input_full(d)) == 1) {
		if (fails++ < 1000) {
			usleep_range(50, 100);
			continue;
		}
		dev_err(d->dev, "ssv6xxx_ng: pbuf: mailbox blocked, cannot "
			"free 0x%08x\n", pbuf_addr);
		return false;
	}
	if (ret < 0) {
		/*
		 * A failed read is not a full mailbox: spinning on a dead or
		 * wedged card would retry the (potentially timing-out) CMD53
		 * up to 1000 times and stall remove/teardown for minutes. The
		 * page accounting stays untouched - the card is gone anyway.
		 */
		dev_err(d->dev, "ssv6xxx_ng: pbuf: mailbox unreadable (%d), "
			"cannot free 0x%08x\n", ret, pbuf_addr);
		return false;
	}

	mutex_lock(&d->mem_mutex);
	regval = (M_ENG_TRASH_CAN << 7) | (pbuf_addr >> 16);
	ssv6xxx_ng_write_reg(d, ADR_CH0_TRIG_1, regval);
	if (*page_cnt) {
		d->sh.tx_page_available += *page_cnt;
		*page_cnt = 0;
	}
	mutex_unlock(&d->mem_mutex);

	dev_dbg(d->dev, "ssv6xxx_ng: pbuf: freed 0x%08x\n", pbuf_addr);
	return true;
}

/* ------------------------------------------------------------------------ */
/* Channel tuning                                                           */
/* ------------------------------------------------------------------------ */

static void ssv6xxx_ng_channel_touch(struct ssv6xxx_ng_dev *d, int ch)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int i;

	if (!sh->p_ch_cfg || !sh->ch_cfg_size)
		return;

	if (ch == 13 || ch == 14) {
		if (sh->ipd_channel_touch)
			return;
		for (i = 0; i < sh->ch_cfg_size; i++)
			ssv6xxx_ng_write_reg(d, sh->p_ch_cfg[i].reg_addr,
					     sh->p_ch_cfg[i].ch13_14_value);
		sh->ipd_channel_touch = 1;
	} else {
		if (!sh->ipd_channel_touch)
			return;
		for (i = 0; i < sh->ch_cfg_size; i++)
			ssv6xxx_ng_write_reg(d, sh->p_ch_cfg[i].reg_addr,
					     sh->p_ch_cfg[i].ch1_12_value);
		sh->ipd_channel_touch = 0;
	}
}

int ssv6xxx_ng_set_channel(struct ssv6xxx_ng_dev *d, int ch)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	u32 crystal = sh->cfg.crystal_type;
	int fail_cnt = 0, ret = -EINVAL;
	int chidx, retry_cnt;
	bool chidx_vld = false;
	bool lock_ok = false;
	u32 lock_val = 0;
	u32 regval = 0;
	u32 tx_offset;

	dev_dbg(d->dev, "ssv6xxx_ng: phy: setting channel %d\n", ch);

	ssv6xxx_ng_channel_touch(d, ch);

	for (chidx = 0; chidx < 14; chidx++) {
		if (vt_tbl[crystal][chidx].channel_id == ch) {
			chidx_vld = true;
			break;
		}
	}

	if (!chidx_vld) {
		dev_dbg(d->dev, "ssv6xxx_ng: phy: channel %d not in the "
			"calibration table\n", ch);
		goto out;
	}

	ret = ssv6xxx_ng_rf_disable(d);
	if (ret)
		goto out;

	do {
		if (crystal == SSV6XXX_IQK_CFG_XTAL_26M ||
		    crystal == SSV6XXX_IQK_CFG_XTAL_24M) {
			ret = ssv6xxx_ng_reg_set_bits(d, ADR_SYN_DIV_SDM_XOSC,
						      (0x00 << 13),
						      (0x01 << 13));
		} else if (crystal == SSV6XXX_IQK_CFG_XTAL_40M) {
			ret = ssv6xxx_ng_reg_set_bits(d, ADR_SYN_DIV_SDM_XOSC,
						      (0x01 << 13),
						      (0x01 << 13));
		} else {
			dev_err(d->dev, "ssv6xxx_ng: phy: illegal crystal %u\n",
				crystal);
			ret = -EINVAL;
		}
		if (ret)
			break;

		ret = ssv6xxx_ng_reg_set_bits(d, ADR_SX_LCK_BIN_REGISTERS_I,
					      (0x01 << 19), (0x01 << 19));
		if (ret)
			break;

		regval = vt_tbl[crystal][chidx].rf_ctrl_f;
		ret = ssv6xxx_ng_reg_set_bits(d, ADR_SYN_REGISTER_1, regval,
					      (0x00ffffff << 0));
		if (ret)
			break;

		regval = vt_tbl[crystal][chidx].rf_ctrl_n;
		ret = ssv6xxx_ng_reg_set_bits(d, ADR_SYN_REGISTER_2, regval,
					      (0x07ff << 0));
		if (ret)
			break;

		ret = ssv6xxx_ng_read_reg(d, ADR_SX_LCK_BIN_REGISTERS_I,
					  &regval);
		if (ret)
			break;

		regval = vt_tbl[crystal][chidx].rf_precision_default;
		ret = ssv6xxx_ng_reg_set_bits(d, ADR_SX_LCK_BIN_REGISTERS_II,
					      regval, (0x1fff << 0));
		if (ret)
			break;

		ret = ssv6xxx_ng_reg_set_bits(d, ADR_MANUAL_ENABLE_REGISTER,
					      (0x00 << 14), (0x01 << 14));
		if (ret)
			break;
		ret = ssv6xxx_ng_reg_set_bits(d, ADR_MANUAL_ENABLE_REGISTER,
					      (0x01 << 14), (0x01 << 14));
		if (ret)
			break;

		retry_cnt = 0;
		do {
			usleep_range(1000, 1100);
			ret = ssv6xxx_ng_read_reg(d, ADR_READ_ONLY_FLAGS_1,
						  &lock_val);
			if (ret)
				break;
			if (lock_val & 0x00000002) {
				ret = ssv6xxx_ng_read_reg(
					d, ADR_READ_ONLY_FLAGS_2, &regval);
				if (ret)
					break;
				ret = ssv6xxx_ng_rf_enable(d);
				/*
				 * Which factory offset the block at the end of
				 * this function applies: index 1 on channels
				 * 1..7, index 2 above (the vendor's split).
				 */
				tx_offset = ch <= 7 ? sh->cfg.tx_power_index_1 :
						      sh->cfg.tx_power_index_2;
				if (tx_offset)
					dev_dbg(d->dev,
						"ssv6xxx_ng: phy: ch %d locked "
						"(vtune 0x%x), TX gain offset "
						"0x%02x (efuse %s)\n", ch,
						regval, tx_offset,
						ch <= 7 ? "txp1" : "txp2");
				else
					dev_dbg(d->dev,
						"ssv6xxx_ng: phy: ch %d locked "
						"(vtune 0x%x), TX gain offset "
						"none (efuse txp1/txp2 %u/%u)\n",
						ch, regval,
						sh->cfg.tx_power_index_1,
						sh->cfg.tx_power_index_2);
				d->hw_chan = ch;
				lock_ok = true;
				goto out;
			}
			retry_cnt++;
		} while (retry_cnt < SSV6XXX_NG_RETRY_MAX);

		fail_cnt++;
		dev_dbg(d->dev, "ssv6xxx_ng: phy: calibration failed %d\n",
			fail_cnt);
	} while (fail_cnt < SSV6XXX_NG_FAIL_MAX && ret == 0);

out:
	/*
	 * The vendor's channel-14 quirk: a lock reading of 0xff0 means the
	 * interface is stuck, so reset it and let mac80211 restart the device.
	 * Checked only on a failed lock, against the value the lock loop itself
	 * read from ADR_READ_ONLY_FLAGS_1 - whatever other register a scratch
	 * variable happens to hold could trigger the reset spuriously.
	 */
	if (ch == 14 && !lock_ok && lock_val == 0xff0) {
		dev_dbg(d->dev, "ssv6xxx_ng: phy: channel 14 lock stuck, "
			"resetting\n");
		/*
		 * The vendor here does SMAC_IFC_RESET() + ssv6xxx_restart_hw()
		 * (smac/dev.c:483): interface_reset() routes the RX flows to the
		 * trash can (vendor-parity), and the restarted ->start() programs
		 * them back - it re-runs init_mac() on every start, as the
		 * vendor's own ssv6200_start() does.
		 */
		ssv6xxx_ng_interface_reset(d);
		/*
		 * restart_hw() queues mac80211's restart work: it only makes
		 * sense once the hw is registered. set_channel() also runs from
		 * init_hw() in probe, before ieee80211_register_hw() - a stuck
		 * lock there must not queue work on an unregistered wiphy; the
		 * probe fails on its own through the error paths.
		 */
		if (d->registered)
			ieee80211_restart_hw(d->hw);
		else
			dev_err(d->dev, "ssv6xxx_ng: phy: channel 14 lock stuck "
				"at probe, no restart queued\n");
	}

	/*
	 * Per-band TX power offset from the efuse. The vendor only clears the
	 * field when the matching index is zero; keep that behaviour.
	 */
	if (ch <= 7) {
		if (sh->cfg.tx_power_index_1) {
			ssv6xxx_ng_read_reg(d, ADR_RX_TX_FSM_REGISTER, &regval);
			regval &= RG_TX_GAIN_OFFSET_I_MSK;
			regval |= sh->cfg.tx_power_index_1 <<
				  RG_TX_GAIN_OFFSET_SFT;
			ssv6xxx_ng_write_reg(d, ADR_RX_TX_FSM_REGISTER, regval);
		} else if (sh->cfg.tx_power_index_2) {
			ssv6xxx_ng_read_reg(d, ADR_RX_TX_FSM_REGISTER, &regval);
			regval &= RG_TX_GAIN_OFFSET_I_MSK;
			ssv6xxx_ng_write_reg(d, ADR_RX_TX_FSM_REGISTER, regval);
		}
	} else {
		if (sh->cfg.tx_power_index_2) {
			ssv6xxx_ng_read_reg(d, ADR_RX_TX_FSM_REGISTER, &regval);
			regval &= RG_TX_GAIN_OFFSET_I_MSK;
			regval |= sh->cfg.tx_power_index_2 <<
				  RG_TX_GAIN_OFFSET_SFT;
			ssv6xxx_ng_write_reg(d, ADR_RX_TX_FSM_REGISTER, regval);
		} else if (sh->cfg.tx_power_index_1) {
			ssv6xxx_ng_read_reg(d, ADR_RX_TX_FSM_REGISTER, &regval);
			regval &= RG_TX_GAIN_OFFSET_I_MSK;
			ssv6xxx_ng_write_reg(d, ADR_RX_TX_FSM_REGISTER, regval);
		}
	}

	/*
	 * TX power last: the level follows the channel's ceiling, which
	 * mac80211 has already folded into conf.power_level, and the efuse
	 * offset above must not be rewritten afterwards. Only on a successful
	 * tuning, and a failure here is reported but not propagated: the
	 * channel change itself succeeded and mac80211 would otherwise tear the
	 * interface down.
	 */
	if (!ret && ssv6xxx_ng_apply_tx_power(d))
		dev_warn(d->dev, "ssv6xxx_ng: phy: TX power update on channel "
			 "%d failed\n", ch);

	return ret;
}

/* ------------------------------------------------------------------------ */
/* Per-device table copies                                                  */
/* ------------------------------------------------------------------------ */

/*
 * The vendor keeps phy_setting/asic_rf_setting/phy_info_tbl in dev_tbl.c as
 * module-wide writable data and patches them in place, so a second adapter of a
 * different revision inherits the first one's RF patch, crystal and TX gain
 * settings. Copy them per device instead: init_hw() then patches and uploads
 * its own image. The templates in phy_tables.c are never written, so they also
 * stay identical for every probe (and check_writable.sh still finds writable
 * .data there, which is what the cfg80211-mutated tables need).
 */
int ssv6xxx_ng_tables_alloc(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;

	sh->phy_setting = kmemdup(phy_setting,
				  ssv6xxx_ng_phy_setting_len *
				  sizeof(ssv_cabrio_reg), GFP_KERNEL);
	sh->asic_rf_setting = kmemdup(asic_rf_setting,
				      ssv6xxx_ng_asic_rf_setting_len *
				      sizeof(ssv_cabrio_reg), GFP_KERNEL);
	sh->phy_info_tbl = kmemdup(phy_info_tbl,
				   phy_info_tbl_len * sizeof(u32), GFP_KERNEL);
	sh->iqk_cfg = kmemdup(&init_iqk_cfg, sizeof(init_iqk_cfg),
			      GFP_KERNEL);

	if (!sh->phy_setting || !sh->asic_rf_setting || !sh->phy_info_tbl ||
	    !sh->iqk_cfg) {
		ssv6xxx_ng_tables_free(d);
		return -ENOMEM;
	}

	dev_dbg(d->dev, "ssv6xxx_ng: phy: tables copied (%u+%u regs, %u words)\n",
		ssv6xxx_ng_phy_setting_len, ssv6xxx_ng_asic_rf_setting_len,
		phy_info_tbl_len);

	return 0;
}

void ssv6xxx_ng_tables_free(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;

	kfree(sh->phy_setting);
	kfree(sh->asic_rf_setting);
	kfree(sh->phy_info_tbl);
	kfree(sh->iqk_cfg);
	sh->phy_setting = NULL;
	sh->asic_rf_setting = NULL;
	sh->phy_info_tbl = NULL;
	sh->iqk_cfg = NULL;
}

/* ------------------------------------------------------------------------ */
/* Decision table                                                           */
/* ------------------------------------------------------------------------ */

int ssv6xxx_ng_update_decision_table(struct ssv6xxx_ng_dev *d)
{
	unsigned int i;
	int ret, err = 0;

	for (i = 0; i < SSV6XXX_NG_MAC_DECITBL1_SIZE; i++) {
		ret = ssv6xxx_ng_write_reg(d, ADR_MRX_FLT_TB0 + i * 4,
					   generic_deci_tbl[i]);
		ret = ret ?: ssv6xxx_ng_confirm_reg(d, ADR_MRX_FLT_TB0 + i * 4,
						   generic_deci_tbl[i]);
		err = err ?: ret;
	}
	for (i = 0; i < SSV6XXX_NG_MAC_DECITBL2_SIZE; i++) {
		u16 val = generic_deci_tbl[i + SSV6XXX_NG_MAC_DECITBL1_SIZE];

		ret = ssv6xxx_ng_write_reg(d, ADR_MRX_FLT_EN0 + i * 4, val);
		ret = ret ?: ssv6xxx_ng_confirm_reg(d, ADR_MRX_FLT_EN0 + i * 4,
						    val);
		err = err ?: ret;
	}

	return err;
}

/* ------------------------------------------------------------------------ */
/* init_hw                                                                  */
/* ------------------------------------------------------------------------ */

static void ssv6xxx_ng_apply_rf_patch(struct ssv6xxx_ng_dev *d)
{
	const struct ssv6xxx_ng_ops *ops = d->ops;
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int i, j;

	for (i = 0; i < ops->rf_patch_len; i++) {
		bool found = false;

		for (j = 0; j < ssv6xxx_ng_asic_rf_setting_len; j++) {
			if (sh->asic_rf_setting[j].address ==
			    ops->rf_patch[i].address) {
				sh->asic_rf_setting[j].data = ops->rf_patch[i].data;
				found = true;
				break;
			}
		}
		if (!found)
			dev_warn(d->dev, "ssv6xxx_ng: phy: RF patch 0x%08x "
				 "not in the table\n", ops->rf_patch[i].address);
	}
}

static void ssv6xxx_ng_apply_crystal(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int i;

	switch (sh->cfg.crystal_type) {
	case SSV6XXX_IQK_CFG_XTAL_26M:
		sh->iqk_cfg->cfg_xtal = SSV6XXX_IQK_CFG_XTAL_26M;
		break;
	case SSV6XXX_IQK_CFG_XTAL_40M:
		sh->iqk_cfg->cfg_xtal = SSV6XXX_IQK_CFG_XTAL_40M;
		break;
	case SSV6XXX_IQK_CFG_XTAL_24M:
		sh->iqk_cfg->cfg_xtal = SSV6XXX_IQK_CFG_XTAL_24M;
		for (i = 0; i < ssv6xxx_ng_asic_rf_setting_len; i++) {
			switch (sh->asic_rf_setting[i].address) {
			case ADR_SX_ENABLE_REGISTER:
				sh->asic_rf_setting[i].data = 0x0003E07C;
				break;
			case ADR_DPLL_DIVIDER_REGISTER:
				sh->asic_rf_setting[i].data = 0x00406000;
				break;
			case ADR_DPLL_FB_DIVIDER_REGISTERS_I:
				sh->asic_rf_setting[i].data = 0x00000028;
				break;
			case ADR_DPLL_FB_DIVIDER_REGISTERS_II:
				sh->asic_rf_setting[i].data = 0x00000000;
				break;
			default:
				break;
			}
		}
		break;
	default:
		dev_warn(d->dev, "ssv6xxx_ng: phy: crystal type %u unknown, "
			 "keeping 26 MHz\n", sh->cfg.crystal_type);
		sh->cfg.crystal_type = SSV6XXX_IQK_CFG_XTAL_26M;
		sh->iqk_cfg->cfg_xtal = SSV6XXX_IQK_CFG_XTAL_26M;
		break;
	}
}

static void ssv6xxx_ng_apply_tx_gain(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int i;

	for (i = 0; i < ssv6xxx_ng_phy_setting_len; i++) {
		u32 data;

		if (sh->phy_setting[i].address != ADR_TX_GAIN_FACTOR)
			continue;

		sh->phy_setting[i].data = d->ops->def_tx_gain;

		data = sh->phy_setting[i].data;
		if (sh->cfg.wifi_tx_gain_level_b) {
			data &= 0xffff0000;
			data |= wifi_tx_gain[sh->cfg.wifi_tx_gain_level_b] &
				0x0000ffff;
		}
		if (sh->cfg.wifi_tx_gain_level_gn) {
			data &= 0x0000ffff;
			data |= wifi_tx_gain[sh->cfg.wifi_tx_gain_level_gn] &
				0xffff0000;
		}
		sh->phy_setting[i].data = data;
		/* For the info-level PHY summary probe prints (sdio.c). */
		sh->tx_power_setting = data;
		/*
		 * The baseline apply_tx_power() rebuilds from: revision default
		 * plus the module parameters, without any regulatory level.
		 */
		sh->tx_gain_default = data;
		sh->tx_power_level = 0;

		dev_dbg(d->dev, "ssv6xxx_ng: phy: TX power setting 0x%08x\n",
			data);

		sh->iqk_cfg->cfg_def_tx_scale_11b = (data >> 0) & 0xff;
		sh->iqk_cfg->cfg_def_tx_scale_11b_p0d5 = (data >> 8) & 0xff;
		sh->iqk_cfg->cfg_def_tx_scale_11g = (data >> 16) & 0xff;
		sh->iqk_cfg->cfg_def_tx_scale_11g_p0d5 = (data >> 24) & 0xff;
		break;
	}
}

/*
 * Rebuild ADR_TX_GAIN_FACTOR from the baseline. Only the halves with a
 * non-zero level are replaced with the table row: 0 means "keep the chip's own
 * value" - the resting state of the driver and what 0 in the tx_gain_*
 * parameters has always meant. It is also the only representation the revision
 * defaults have: Z's 0x60606060 is not a row, and Q programs 2 for 11b and 5
 * for 11g/n.
 */
static u32 ssv6xxx_ng_tx_gain_value(struct ssv6xxx_ng_dev *d,
				    unsigned int level_b, unsigned int level_gn)
{
	u32 data = d->sh.tx_gain_default;

	if (level_b)
		data = (data & 0xffff0000) | (wifi_tx_gain[level_b] & 0x0000ffff);
	if (level_gn)
		data = (data & 0x0000ffff) |
		       (wifi_tx_gain[level_gn] & 0xffff0000);

	return data;
}

int ssv6xxx_ng_apply_tx_power(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int level = 0, level_b, level_gn, i;
	int target = INT_MIN;
	u32 data;
	int ret;

	/*
	 * Two sources, exactly the two mac80211 itself takes the minimum of
	 * (ieee80211_hw_conf_chan()):
	 *
	 * - hw->conf.power_level, what it computed for the current channel
	 *   (chan->max_power, i.e. min(our declared EIRP, the regdomain), the
	 *   per-vif level and the user setting folded together). 0 there means
	 *   no chandef exists yet - probe, and the boot-time set_channel().
	 * - the vif's own level, which is what `iw dev wlan0 set txpower`
	 *   changes: with NL80211_FEATURE_VIF_TXPOWER mac80211 stores it per
	 *   link and only recomputes hw->conf.power_level at the next channel
	 *   change, so BSS_CHANGED_TXPOWER would otherwise be lost. INT_MIN
	 *   means "not set".
	 *
	 * A configured pair of 0 dBm is a real request and must not be mistaken
	 * for "nothing set": only INT_MIN is unset.
	 */
	if (d->hw->conf.power_level > 0)
		target = d->hw->conf.power_level;
	if (d->vif && d->vif->bss_conf.txpower != INT_MIN &&
	    (target == INT_MIN || d->vif->bss_conf.txpower < target))
		target = d->vif->bss_conf.txpower;

	sh->tx_power_dbm = target;

	if (target != INT_MIN)
		level = ssv6xxx_ng_tx_level_for_dbm(ssv6xxx_ng_tx_max_eirp_dbm(),
						    target,
						    min_t(unsigned int,
							  SSV6XXX_NG_TX_LEVEL_MAX,
							  ssv6xxx_ng_wifi_tx_gain_len - 1));

	/*
	 * The module parameters can only make it quieter: 0 is "do not
	 * override", so it enters the comparison as the loudest choice and an
	 * explicit index wins with the larger (quieter) value.
	 */
	level_b = max(level, sh->cfg.wifi_tx_gain_level_b);
	level_gn = max(level, sh->cfg.wifi_tx_gain_level_gn);

	data = ssv6xxx_ng_tx_gain_value(d, level_b, level_gn);
	if (data != sh->tx_power_setting) {
		u32 readback = 0;

		ret = ssv6xxx_ng_write_reg(d, ADR_TX_GAIN_FACTOR, data);
		if (ret) {
			dev_err(d->dev, "ssv6xxx_ng: phy: TX power write "
				"failed %d\n", ret);
			return ret;
		}

		/*
		 * Read back for the log only: a mismatch does not undo the write
		 * and failing the call would abort a channel change that already
		 * happened, so it is reported and the value kept.
		 */
		if (!ssv6xxx_ng_read_reg(d, ADR_TX_GAIN_FACTOR, &readback) &&
		    readback != data)
			dev_warn(d->dev, "ssv6xxx_ng: phy: TX power reads back "
				 "0x%08x, wrote 0x%08x\n", readback, data);

		/* Keep the PHY image and the calibration template in step. */
		for (i = 0; i < ssv6xxx_ng_phy_setting_len; i++) {
			if (sh->phy_setting[i].address == ADR_TX_GAIN_FACTOR)
				sh->phy_setting[i].data = data;
		}
		if (sh->iqk_cfg) {
			sh->iqk_cfg->cfg_def_tx_scale_11b =
				(data >> 0) & 0xff;
			sh->iqk_cfg->cfg_def_tx_scale_11b_p0d5 =
				(data >> 8) & 0xff;
			sh->iqk_cfg->cfg_def_tx_scale_11g =
				(data >> 16) & 0xff;
			sh->iqk_cfg->cfg_def_tx_scale_11g_p0d5 =
				(data >> 24) & 0xff;
		}

		sh->tx_power_setting = data;
		sh->tx_power_level = level;
		dev_dbg(d->dev, "ssv6xxx_ng: phy: TX power target %d dBm, "
			"level %u/%u (11b/11g), TX_SCALE 0x%08x\n",
			target, level_b, level_gn, data);
	}

	/*
	 * Never re-send INIT_CALI from here, and that is measured, not cautious:
	 * it is a 2.2 KB host command plus msleep(50) that makes the firmware
	 * re-run its calibration, and issued on a live link it left the radio
	 * receiving but unable to transmit - `iw link` showed 5602 RX packets
	 * against 39 TX, no bus error anywhere, and DHCP never completed
	 * (2026-12-11, RK322x). mac80211 also delivers BSS_CHANGED_TXPOWER
	 * inside the association programming, so the command would land in the
	 * middle of it.
	 *
	 * The calibration therefore happens once per ->start(), where
	 * apply_tx_power() runs before do_iq_calib() and the command carries
	 * whatever level is in force at that moment. A change made later only
	 * reprograms the register: the PHY image below is updated so the next
	 * ifup calibrates for the new power, and the gap is documented in
	 * spec.md §4.
	 */
	return 0;
}

static void ssv6xxx_ng_apply_crystal_offset(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int i;

	if (!d->sh.cfg.crystal_frequency_offset)
		return;

	for (i = 0; i < ssv6xxx_ng_asic_rf_setting_len; i++) {
		if (sh->asic_rf_setting[i].address !=
		    ADR_SYN_KVCO_XO_FINE_TUNE_CBANK)
			continue;
		sh->asic_rf_setting[i].data &= RG_XOSC_CBANK_XO_I_MSK;
		sh->asic_rf_setting[i].data |=
			d->sh.cfg.crystal_frequency_offset <<
			RG_XOSC_CBANK_XO_SFT;
	}
}

static void ssv6xxx_ng_apply_regulator(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	unsigned int i;

	for (i = 0; i < ssv6xxx_ng_asic_rf_setting_len; i++) {
		if (sh->asic_rf_setting[i].address != ADR_PMU_2)
			continue;
		sh->asic_rf_setting[i].data &= 0xfffffffe;
		if (d->sh.cfg.volt_regulator == SSV6XXX_VOLT_DCDC_CONVERT)
			sh->asic_rf_setting[i].data |= 0x00000001;
	}
}

static int ssv6xxx_ng_write_table(struct ssv6xxx_ng_dev *d,
				  const ssv_cabrio_reg *tbl,
				  unsigned int len)
{
	unsigned int i;
	int ret;

	for (i = 0; i < len; i++) {
		ret = ssv6xxx_ng_write_reg(d, tbl[i].address, tbl[i].data);
		if (ret)
			return ret;
	}

	return 0;
}

int ssv6xxx_ng_init_hw(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	u32 regval;
	int ret;

	sh->tx_desc_len = SSV6XXX_TX_DESC_LEN;
	sh->rx_desc_len = SSV6XXX_RX_DESC_LEN;
	sh->rx_pinfo_pad = 0x04;
	sh->tx_page_available = SSV6XXX_NG_PAGE_TX_THRESHOLD;
	/* Nothing is in flight before the first drain: the whole pool is free. */
	WRITE_ONCE(sh->tx_page_free, SSV6XXX_NG_PAGE_TX_THRESHOLD);
	sh->ampdu_divider = SSV6XXX_NG_AMPDU_DIVIDER;
	memset(sh->page_count, 0, sizeof(sh->page_count));

	/* Z/P need per-channel IPD rows; their ops carry them. */
	sh->p_ch_cfg = d->ops->ch_cfg;
	sh->ch_cfg_size = d->ops->ch_cfg_size;
	sh->ipd_channel_touch = 0;

	/* Z replaces the head of the PHY info table with its own values. */
	if (d->ops->phy_info && d->ops->phy_info_len)
		memcpy(sh->phy_info_tbl, d->ops->phy_info,
		       d->ops->phy_info_len * sizeof(u32));

	ssv6xxx_ng_apply_rf_patch(d);
	ssv6xxx_ng_apply_crystal(d);
	ssv6xxx_ng_apply_crystal_offset(d);
	ssv6xxx_ng_apply_tx_gain(d);
	ssv6xxx_ng_apply_regulator(d);

	ret = ssv6xxx_ng_write_table(d, sh->asic_rf_setting,
				     ssv6xxx_ng_asic_rf_setting_len);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: phy: RF table write failed %d\n",
			ret);
		return ret;
	}

	ret = ssv6xxx_ng_write_reg(d, ADR_PHY_EN_1, 0x00000000);
	if (ret)
		return ret;

	/* PLL reset, unless the clock switch already happened. */
	ret = ssv6xxx_ng_read_reg(d, ADR_PHY_EN_0, &regval);
	if (ret)
		return ret;
	if (regval & (1 << RG_RF_BB_CLK_SEL_SFT)) {
		dev_dbg(d->dev, "ssv6xxx_ng: phy: PLL already switched\n");
	} else {
		ret = ssv6xxx_ng_read_reg(d, ADR_DPLL_CP_PFD_REGISTER,
					  &regval);
		if (ret)
			return ret;
		regval |= (1 << RG_DP_BBPLL_PD_SFT) |
			  (1 << RG_DP_BBPLL_SDM_EDGE_SFT);
		ret = ssv6xxx_ng_write_reg(d, ADR_DPLL_CP_PFD_REGISTER, regval);
		if (ret)
			return ret;
		regval &= ~((1 << RG_DP_BBPLL_PD_SFT) |
			    (1 << RG_DP_BBPLL_SDM_EDGE_SFT));
		ret = ssv6xxx_ng_write_reg(d, ADR_DPLL_CP_PFD_REGISTER, regval);
		if (ret)
			return ret;
		mdelay(10);
	}

	ret = ssv6xxx_ng_write_table(d, sh->phy_setting,
				     ssv6xxx_ng_phy_setting_len);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: phy: PHY table write failed %d\n",
			ret);
		return ret;
	}

	/* Bus sanity check: this register must read back what was written. */
	ret = ssv6xxx_ng_write_reg(d, ADR_TRX_DUMMY_REGISTER, 0xEAAAAAAA);
	if (ret)
		return ret;
	ret = ssv6xxx_ng_read_reg(d, ADR_TRX_DUMMY_REGISTER, &regval);
	if (ret)
		return ret;
	if (regval != 0xEAAAAAAA)
		dev_err(d->dev, "ssv6xxx_ng: sdio init: 0xCE01008C reads "
			"0x%08x, expected 0xEAAAAAAA\n", regval);

	ret = ssv6xxx_ng_write_reg(d, ADR_PAD53, 0x21);
	ret = ret ?: ssv6xxx_ng_write_reg(d, ADR_PAD54, 0x3000);
	ret = ret ?: ssv6xxx_ng_write_reg(d, ADR_PIN_SEL_0, 0x4000);
	ret = ret ?: ssv6xxx_ng_write_reg(d, 0xc0000304, 0x01);
	ret = ret ?: ssv6xxx_ng_write_reg(d, 0xc0000308, 0x01);
	ret = ret ?: ssv6xxx_ng_write_reg(d, ADR_CLOCK_SELECTION, 0x3);
	ret = ret ?: ssv6xxx_ng_write_reg(d, ADR_TRX_DUMMY_REGISTER,
					  0xAAAAAAAA);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: phy: pin/clock write failed %d\n",
			ret);
		return ret;
	}

	/* Tune the default channel before enabling the PHY engines. */
	ret = ssv6xxx_ng_set_channel(d, sh->cfg.def_chan);
	if (ret)
		return ret;

	dev_dbg(d->dev, "ssv6xxx_ng: phy: default channel %u tuned\n",
		sh->cfg.def_chan);

	return ssv6xxx_ng_write_reg(d, ADR_PHY_EN_1,
				    RG_PHYRX_MD_EN_MSK | RG_PHYTX_MD_EN_MSK |
				    RG_PHY11GN_MD_EN_MSK |
				    RG_PHY11B_MD_EN_MSK |
				    RG_PHYRXFIFO_MD_EN_MSK |
				    RG_PHYTXFIFO_MD_EN_MSK |
				    RG_PHY11BGN_MD_EN_MSK);
}

/* ------------------------------------------------------------------------ */
/* init_mac                                                                 */
/* ------------------------------------------------------------------------ */

static void ssv6xxx_ng_set_replay_ignore(struct ssv6xxx_ng_dev *d, u8 ignore)
{
	u32 val = 0;

	ssv6xxx_ng_read_reg(d, ADR_SCRT_SET, &val);
	val &= SCRT_RPLY_IGNORE_I_MSK;
	val |= ignore << SCRT_RPLY_IGNORE_SFT;
	ssv6xxx_ng_write_reg(d, ADR_SCRT_SET, val);
}

int ssv6xxx_ng_init_mac(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	u32 regval, id_len, temp[8];
	unsigned int i;
	int ret = 0;

	/* MAC soft reset and wait for it to clear. */
	ssv6xxx_ng_reg_set_bits(d, ADR_PHY_EN_1, (0 << RG_PHY_MD_EN_SFT),
				RG_PHY_MD_EN_MSK);
	ret = ssv6xxx_ng_write_reg(d, ADR_BRG_SW_RST, 1 << MAC_SW_RST_SFT);
	if (ret)
		return ret;

	for (i = 0; i < 10000; i++) {
		ret = ssv6xxx_ng_read_reg(d, ADR_BRG_SW_RST, &regval);
		if (ret) {
			/*
			 * A failing bus must not be reported as "the reset did
			 * not clear" after 10000 two-transfer reads: read_reg()
			 * also leaves 0xffffffff in regval on error, which is
			 * indistinguishable from the stuck case below.
			 */
			dev_err(d->dev, "ssv6xxx_ng: mac: soft reset poll "
				"failed %d\n", ret);
			return ret;
		}
		if (regval == 0)
			break;
	}
	if (regval != 0) {
		dev_err(d->dev, "ssv6xxx_ng: mac: soft reset did not clear\n");
		return -EIO;
	}
	/*
	 * A-MPDU hardware init runs AFTER the reset, never before: it programs
	 * ADR_MTX_MISC_EN (delimiter CRC auto-check) and ADR_MIB_EN (per-queue
	 * MIB counting), and the soft reset above clears both. Writing them
	 * first left MIB_EN at 0, which is why every MTX counter read as a
	 * constant zero and looked like "nothing was ever transmitted".
	 * ampdu=0 leaves both registers untouched.
	 */
	ret = ssv6xxx_ng_ampdu_hw_init(d);
	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: mac: A-MPDU hardware init "
			"failed %d\n", ret);
		return ret;
	}

	ssv6xxx_ng_write_reg(d, ADR_TXQ4_MTX_Q_AIFSN, 0xffff2101);
	ssv6xxx_ng_reg_set_bits(d, ADR_MTX_BCN_EN_MISC, 0,
				MTX_HALT_MNG_UNTIL_DTIM_MSK);
	ssv6xxx_ng_write_reg(d, ADR_CONTROL, 0x12000006);
	ssv6xxx_ng_write_reg(d, ADR_RX_TIME_STAMP_CFG,
			     (28 << MRX_STP_OFST_SFT) | 0x01);
	ssv6xxx_ng_write_reg(d, ADR_HCI_TX_RX_INFO_SIZE,
			     sh->tx_desc_len << TX_INFO_SIZE_SFT |
			     sh->rx_desc_len << RX_INFO_SIZE_SFT |
			     sh->rx_pinfo_pad << RX_LAST_PHY_SIZE_SFT |
			     (u32)TXPB_OFFSET << TX_PBOFFSET_SFT);

	ssv6xxx_ng_read_reg(d, ADR_MMU_CTRL, &regval);
	regval |= 0xff << MMU_SHARE_MCU_SFT;
	ssv6xxx_ng_write_reg(d, ADR_MMU_CTRL, regval);

	ssv6xxx_ng_read_reg(d, ADR_MRX_WATCH_DOG, &regval);
	regval &= 0xfffffff0;
	ssv6xxx_ng_write_reg(d, ADR_MRX_WATCH_DOG, regval);

	ssv6xxx_ng_read_reg(d, ADR_TRX_ID_THRESHOLD, &id_len);
	id_len = (id_len & 0xffff0000) |
		 (ssv6xxx_ng_tx_id_threshold() << TX_ID_THOLD_SFT) |
		 (SSV6XXX_NG_ID_RX_THRESHOLD << RX_ID_THOLD_SFT);
	ssv6xxx_ng_write_reg(d, ADR_TRX_ID_THRESHOLD, id_len);

	ssv6xxx_ng_read_reg(d, ADR_ID_LEN_THREADSHOLD1, &id_len);
	id_len = (id_len & 0x0f) |
		 (SSV6XXX_NG_PAGE_TX_THRESHOLD << ID_TX_LEN_THOLD_SFT) |
		 (SSV6XXX_NG_PAGE_RX_THRESHOLD << ID_RX_LEN_THOLD_SFT);
	ssv6xxx_ng_write_reg(d, ADR_ID_LEN_THREADSHOLD1, id_len);

	/* TSF timer for RX timestamps. */
	ssv6xxx_ng_read_reg(d, ADR_MTX_BCN_EN_MISC, &regval);
	regval |= 1 << MTX_TSF_TIMER_EN_SFT;
	ssv6xxx_ng_write_reg(d, ADR_MTX_BCN_EN_MISC, regval);

	ssv6xxx_ng_write_reg(d, 0xcd010004, 0x1213);

	/*
	 * One packet buffer per WSID. Slot 0 also holds the PHY info table,
	 * so it is larger; the rest only hold the security block.
	 */
	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		u32 size = sizeof(struct ssv6xxx_hw_sec);

		if (i == 0)
			size += phy_info_tbl_len * sizeof(u32);

		sh->hw_buf_ptr[i] = ssv6xxx_ng_pbuf_alloc(d, size, 0);
		if ((sh->hw_buf_ptr[i] >> 28) != 8) {
			dev_err(d->dev, "ssv6xxx_ng: mac: pbuf allocation "
				"for WSID %u failed\n", i);
			return -ENOMEM;
		}
	}

	/* Probe the allocator with eight 256-byte buffers. */
	for (i = 0; i < ARRAY_SIZE(temp); i++)
		temp[i] = ssv6xxx_ng_pbuf_alloc(d, 256, 0);
	for (i = 0; i < ARRAY_SIZE(temp); i++) {
		/*
		 * A failed allocation returns 0: freeing it would act on packet
		 * buffer ID 0 (the WSID 0 buffer) and corrupt the shared page
		 * accounting. The vendor frees it anyway (smac/init.c); this is
		 * a deliberate deviation on the failure path (spec.md §7).
		 */
		if (!temp[i]) {
			dev_dbg(d->dev, "ssv6xxx_ng: mac: probe allocation "
				"%u failed\n", i);
			continue;
		}
		if (temp[i] != 0x800e0000)
			ssv6xxx_ng_pbuf_free(d, temp[i]);
	}

	for (i = 0; i < SSV_RC_MAX_STA; i++)
		sh->hw_sec_key[i] = sh->hw_buf_ptr[i];

	/*
	 * The security engine derives WSID N's key block from the single
	 * SCRT_PKT_ID base as base + 0x10000 * N (sec.c,
	 * ssv6xxx_ng_sec_key_tbl()): the packet buffer allocations must sit
	 * one 64 KiB slot apart, exactly like the vendor's (smac/init.c scales
	 * the same way). The register write above already assumes it.
	 */
	for (i = 1; i < SSV_RC_MAX_STA; i++) {
		if (sh->hw_buf_ptr[i] !=
		    sh->hw_buf_ptr[0] + (0x10000 * i))
			dev_warn(d->dev, "ssv6xxx_ng: mac: packet buffer for "
				"WSID %u at 0x%08x is not base + 0x%05x; "
				"hardware key tables will be wrong\n",
				i, sh->hw_buf_ptr[i], 0x10000 * i);
	}

	/*
	 * Zero the per-WSID security block: 140 words each, written in one claim
	 * per WSID instead of one per word (1120 claim/release pairs per ifup,
	 * since init_mac() runs on every ->start).
	 */
	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		ret = ssv6xxx_ng_write_zero_block(d, sh->hw_sec_key[i],
						  sizeof(struct ssv6xxx_hw_sec));
		if (ret)
			return ret;
	}

	ssv6xxx_ng_read_reg(d, ADR_SCRT_SET, &regval);
	regval &= SCRT_PKT_ID_I_MSK;
	regval |= (sh->hw_sec_key[0] >> 16) << SCRT_PKT_ID_SFT;
	ssv6xxx_ng_write_reg(d, ADR_SCRT_SET, regval);

	sh->hw_pinfo = sh->hw_sec_key[0] + sizeof(struct ssv6xxx_hw_sec);

	/* PHY info tables: into ADR_INFO0, then into the pbuf. */
	for (i = 0; i < SSV6XXX_NG_PHY_INFO_TBL1_SIZE; i++) {
		ssv6xxx_ng_write_reg(d, ADR_INFO0 + i * 4, sh->phy_info_tbl[i]);
		ssv6xxx_ng_confirm_reg(d, ADR_INFO0 + i * 4, sh->phy_info_tbl[i]);
	}
	for (i = 0; i < SSV6XXX_NG_PHY_INFO_TBL2_SIZE; i++) {
		ssv6xxx_ng_write_reg(d, sh->hw_pinfo + i * 4,
				     sh->phy_info_tbl[SSV6XXX_NG_PHY_INFO_TBL1_SIZE + i]);
		ssv6xxx_ng_confirm_reg(d, sh->hw_pinfo + i * 4,
				       sh->phy_info_tbl[SSV6XXX_NG_PHY_INFO_TBL1_SIZE + i]);
	}
	for (i = 0; i < SSV6XXX_NG_PHY_INFO_TBL3_SIZE; i++) {
		u32 addr = sh->hw_pinfo +
			   (SSV6XXX_NG_PHY_INFO_TBL2_SIZE << 2) + i * 4;
		u32 val = sh->phy_info_tbl[SSV6XXX_NG_PHY_INFO_TBL1_SIZE +
				       SSV6XXX_NG_PHY_INFO_TBL2_SIZE + i];

		ssv6xxx_ng_write_reg(d, addr, val);
		ssv6xxx_ng_confirm_reg(d, addr, val);
	}

	ssv6xxx_ng_write_reg(d, ADR_INFO_RATE_OFFSET, 0x00040000);
	ssv6xxx_ng_write_reg(d, ADR_INFO_IDX_ADDR, sh->hw_pinfo);
	ssv6xxx_ng_write_reg(d, ADR_INFO_LEN_ADDR,
			     sh->hw_pinfo +
			     SSV6XXX_NG_PHY_INFO_TBL2_SIZE * 4);

	ssv6xxx_ng_write_reg(d, ADR_GLBLE_SET,
			     (0 << OP_MODE_SFT) | (0 << SNIFFER_MODE_SFT) |
			     (1 << DUP_FLT_SFT) |
			     (SSV6200_TX_PKT_RSVD_SETTING << TX_PKT_RSVD_SFT) |
			     ((u32)RXPB_OFFSET << PB_OFFSET_SFT));

	ssv6xxx_ng_write_reg(d, ADR_STA_MAC_0,
			     get_unaligned_le32(&sh->cfg.maddr[0][0]));
	/*
	 * 16 bits, not 32: ADR_STA_MAC_1 and ADR_BSSID_1 carry MAC[47:32] /
	 * BSSID[47:32] only (the GET_*_47_32 masks are 0x0000ffff). The vendor
	 * casts the 6-byte address to u32 (init.c:998/1000) and so writes two
	 * bytes read past the array into the reserved upper half; the low half,
	 * the only one the MAC compares, is the same either way.
	 */
	ssv6xxx_ng_write_reg(d, ADR_STA_MAC_1,
			     get_unaligned_le16(&sh->cfg.maddr[0][4]));
	ssv6xxx_ng_write_reg(d, ADR_BSSID_0, get_unaligned_le32(&d->bssid[0]));
	ssv6xxx_ng_write_reg(d, ADR_BSSID_1, get_unaligned_le16(&d->bssid[4]));
	ssv6xxx_ng_write_reg(d, ADR_TX_ETHER_TYPE_0, 0x00000000);
	ssv6xxx_ng_write_reg(d, ADR_TX_ETHER_TYPE_1, 0x00000000);
	ssv6xxx_ng_write_reg(d, ADR_RX_ETHER_TYPE_0, 0x00000000);
	ssv6xxx_ng_write_reg(d, ADR_RX_ETHER_TYPE_1, 0x00000000);
	ssv6xxx_ng_write_reg(d, ADR_REASON_TRAP0, 0x7FBC7F87);
	ssv6xxx_ng_write_reg(d, ADR_REASON_TRAP1, 0x0000003F);
	ssv6xxx_ng_write_reg(d, ADR_TRAP_HW_ID, M_ENG_CPU);
	ssv6xxx_ng_write_reg(d, ADR_WSID0, 0x00000000);
	ssv6xxx_ng_write_reg(d, ADR_WSID1, 0x00000000);

	/*
	 * RX engine routes. Without hardware decryption, encrypted data frames
	 * are handed to mac80211 untouched, so the MACRX -> HWHCI path is the
	 * one to use for DATA and MNG.
	 *
	 * With the security engine active (hw_decrypt=1, sec.c) the data flow
	 * is the vendor default (smac/init.c:1017): MACRX -> ENCRYPT_SEC ->
	 * HWHCI. The engine passes unencrypted frames through and decrypts
	 * the data frames its SCRT cipher types and the firmware's WSID watch
	 * list select; MNG keeps the direct MACRX -> HWHCI path (the vendor
	 * writes the same value without CONFIG_P2P_NOA/CONFIG_RX_MGMT_CHECK).
	 *
	 * Control frames are different and must go through the CPU:
	 * BlockAck/BlockAckReq are generated by the MAC but processed by the
	 * firmware (Enable_AMPDU_FW_Retry in the vendor ampdu.h, which is the
	 * configuration its ampdu.c targets). Going straight to HWHCI leaves
	 * them unprocessed: the firmware then never updates the BA window, never
	 * reports SOC_EVT_RC_AMPDU_REPORT and the driver sees nothing but
	 * NO_BA/800 ms timeouts, with TX effectively stalled. The vendor writes
	 * exactly this value in ssv6xxx_init_mac().
	 */
	if (ssv6xxx_ng_hw_decrypt_enabled(d)) {
		ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_DATA,
				     M_ENG_MACRX | (M_ENG_ENCRYPT_SEC << 4) |
				     (M_ENG_HWHCI << 8));
		dev_dbg(d->dev, "ssv6xxx_ng: sec: rx flow data = "
			"macrx|encrypt_sec|hwhci (0x1b4)\n");
	} else {
		ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_DATA,
				     M_ENG_MACRX | (M_ENG_HWHCI << 4));
		dev_dbg(d->dev, "ssv6xxx_ng: sec: rx flow data = "
			"macrx|hwhci (0x14), hardware decryption off\n");
	}
	ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_MNG,
			     M_ENG_MACRX | (M_ENG_HWHCI << 4));
	ssv6xxx_ng_write_reg(d, ADR_RX_FLOW_CTRL,
			     M_ENG_MACRX | (M_ENG_CPU << 4) |
			     (M_ENG_HWHCI << 8));

	ssv6xxx_ng_set_replay_ignore(d, 1);
	ssv6xxx_ng_update_decision_table(d);
	ssv6xxx_ng_reg_set_bits(d, ADR_GLBLE_SET, SSV6200_OPMODE_STA,
				OP_MODE_MSK);
	ssv6xxx_ng_write_reg(d, ADR_SDIO_MASK, 0xfffe1fff);

	/* TX low threshold: one shared resource-low interrupt. */
	ssv6xxx_ng_write_reg(d, ADR_TX_LIMIT_INTR,
			     0x80000000 |
			     SSV6XXX_NG_TX_LOWTHRESHOLD_ID_TRIGGER << 16 |
			     SSV6XXX_NG_TX_LOWTHRESHOLD_PAGE_TRIGGER);

	return 0;
}

void ssv6xxx_ng_deinit_mac(struct ssv6xxx_ng_dev *d)
{
	unsigned int i;

	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		if (d->sh.hw_buf_ptr[i]) {
			ssv6xxx_ng_pbuf_free(d, d->sh.hw_buf_ptr[i]);
			d->sh.hw_buf_ptr[i] = 0;
		}
	}
}

/* ------------------------------------------------------------------------ */
/* Basic-rate ACK rate of the PHY info table                                 */
/* ------------------------------------------------------------------------ */

/*
 * The per-rate PHY info entries carry a 6-bit ACK rate field at bits 4..9
 * (vendor UPDATE_PHY_INFO_ACK_RATE, ssv_rc.c); it selects the rate the
 * firmware answers a frame received at that rate with.
 */
static int ssv6xxx_ng_rc_update_bmode_ctrl_rate(struct ssv6xxx_ng_dev *d,
						int rate_tbl_idx,
						int ctrl_rate_idx)
{
	u32 addr = d->sh.hw_pinfo + rate_tbl_idx * 4;
	u32 temp32 = 0;
	int ret;

	ret = ssv6xxx_ng_read_reg(d, addr, &temp32);
	if (ret)
		return ret;
	temp32 = (temp32 & 0xfffffc0f) | ((u32)ctrl_rate_idx << 4);
	ret = ssv6xxx_ng_write_reg(d, addr, temp32);
	if (ret)
		return ret;
	return ssv6xxx_ng_confirm_reg(d, addr, temp32);
}

/*
 * CCK entries 0..3 (long preamble) and 4..6 (short preamble, i+3) of the
 * per-rate PHY info table acknowledge at the lowest basic rate at or below
 * them (vendor ssv6xxx_rc_update_basic_rate(), BSS_CHANGED_BASIC_RATES;
 * mac80211's basic_rates bitmap is over the band rates, 0 = 1 Mbit).
 */
int ssv6xxx_ng_rc_update_basic_rate(struct ssv6xxx_ng_dev *d, u32 basic_rates)
{
	int i, rate_idx, pre_rate_idx = 0;
	int ret = 0;

	for (i = 0; i < 4; i++) {
		if ((basic_rates >> i) & 0x01) {
			rate_idx = i;
			pre_rate_idx = i;
		} else {
			rate_idx = pre_rate_idx;
		}
		ret = ssv6xxx_ng_rc_update_bmode_ctrl_rate(d, i, rate_idx);
		if (ret)
			goto out;
		if (i) {
			ret = ssv6xxx_ng_rc_update_bmode_ctrl_rate(d, i + 3,
								   rate_idx);
			if (ret)
				goto out;
		}
	}

	dev_dbg(d->dev, "ssv6xxx_ng: mac: basic rates %#x\n", basic_rates);
	return 0;
out:
	dev_err(d->dev, "ssv6xxx_ng: mac: basic rate update failed at entry "
		"%d: %d\n", i, ret);
	return ret;
}

/* ------------------------------------------------------------------------ */
/* INIT_CALI host command                                                   */
/* ------------------------------------------------------------------------ */

int ssv6xxx_ng_do_iq_calib(struct ssv6xxx_ng_dev *d)
{
	struct ssv6xxx_ng_hw *sh = &d->sh;
	struct ssv6xxx_iqk_cfg *cfg = sh->iqk_cfg;
	size_t phy_len = ssv6xxx_ng_phy_setting_len * sizeof(ssv_cabrio_reg);
	size_t rf_len = ssv6xxx_ng_asic_rf_setting_len *
			sizeof(ssv_cabrio_reg);
	size_t cmd_len = HOST_CMD_HDR_LEN + sizeof(*cfg) + phy_len + rf_len;
	struct sk_buff *skb;
	struct cfg_host_cmd *host_cmd;
	int ret;

	if (phy_len > MAX_PHY_SETTING_TABLE_SIZE ||
	    rf_len > MAX_RF_SETTING_TABLE_SIZE) {
		dev_err(d->dev, "ssv6xxx_ng: phy: PHY/RF table too large\n");
		return -EINVAL;
	}

	skb = alloc_skb(cmd_len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	host_cmd = (struct cfg_host_cmd *)skb_put(skb, cmd_len);
	memset(host_cmd, 0, cmd_len);
	host_cmd->c_type = HOST_CMD;
	host_cmd->h_cmd = SSV6XXX_HOST_CMD_INIT_CALI;
	host_cmd->len = cmd_len;

	/*
	 * The command must go out in one SDIO transfer, so the skb data has to
	 * be one physically contiguous region: alloc_skb() gives an order-2
	 * kmalloc here, never a vmalloc address.
	 */
	if (!virt_addr_valid(skb->data)) {
		dev_err(d->dev, "ssv6xxx_ng: phy: INIT_CALI buffer is not "
			"physically contiguous\n");
		kfree_skb(skb);
		return -ENOMEM;
	}

	cfg->phy_tbl_size = phy_len;
	cfg->rf_tbl_size = rf_len;

	memcpy(host_cmd->dat8, cfg, sizeof(*cfg));
	memcpy(host_cmd->dat8 + sizeof(*cfg), sh->phy_setting, phy_len);
	memcpy(host_cmd->dat8 + sizeof(*cfg) + phy_len, sh->asic_rf_setting,
	       rf_len);

	ret = ssv6xxx_ng_bus_write_skb(d, skb);
	kfree_skb(skb);

	if (ret) {
		dev_err(d->dev, "ssv6xxx_ng: phy: INIT_CALI command failed "
			"%d\n", ret);
		return ret;
	}

	msleep(50);

	dev_dbg(d->dev, "ssv6xxx_ng: phy: INIT_CALI sent (%zu bytes)\n",
		cmd_len);

	return 0;
}
