// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ssv6xxx-ng - hardware decryption (RX crypto offload)
 *
 * See sec.h for the scope and the mechanism; this file is the port of the
 * vendor's hardware security path, reduced to what a single-VIF station
 * driver with RX-only offload needs. Every vendor function it replaces is
 * named in the comment next to its port.
 *
 * Copyright (c) 2024 ssv6xxx-ng contributors
 */

#include <linux/etherdevice.h>
#include <linux/kernel.h>
#include <linux/skbuff.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ssv6xxx_ng.h"
#include "sec.h"

/* vendor hw_update_watch_wsid(): retry count for the WSID_OP command. */
#define SSV6XXX_NG_WSID_CMD_RETRY	20

bool ssv6xxx_ng_hw_decrypt_enabled(struct ssv6xxx_ng_dev *d)
{
	return !!(d->sh.cfg.hw_caps & SSV6200_HW_CAP_SECURITY);
}

/* ------------------------------------------------------------------------ */
/* Cipher selection (vendor _prepare_key(), smac/dev.c:1288)                 */
/* ------------------------------------------------------------------------ */

/*
 * Map a mac80211 cipher onto the SSV_CIPHER_E id the SCRT registers use.
 * Ciphers this driver does not offload return SSV_CIPHER_INVALID: .set_key()
 * then returns -EOPNOTSUPP and mac80211 keeps its software crypto, exactly
 * like the vendor's fallthrough. The GENERATE_MMIC flag for TKIP mirrors the
 * vendor (a hardware-encrypt request mac80211 ignores once the key falls
 * back to software); CCMP's SW_MGMT flags only concern hardware TX
 * encryption, which is out of scope here.
 */
static enum ssv6xxx_ng_cipher ssv6xxx_ng_prepare_key(struct ieee80211_key_conf *key)
{
	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_TKIP:
		key->flags |= IEEE80211_KEY_FLAG_GENERATE_MMIC;
		return SSV_CIPHER_TKIP;
	case WLAN_CIPHER_SUITE_CCMP:
		return SSV_CIPHER_CCMP;
	default:
		return SSV_CIPHER_INVALID;
	}
}

static u8 ssv6xxx_ng_cipher_to_me(enum ssv6xxx_ng_cipher cipher)
{
	switch (cipher) {
	case SSV_CIPHER_TKIP:
		return ME_TKIP;
	case SSV_CIPHER_CCMP:
		return ME_CCMP;
	default:
		return ME_NONE;
	}
}

/* ------------------------------------------------------------------------ */
/* SCRT cipher selectors (vendor ssv6200_hw_set_pair_type/group_type,        */
/* smac/dev.c:832-861)                                                       */
/* ------------------------------------------------------------------------ */

static void ssv6xxx_ng_hw_set_pair_type(struct ssv6xxx_ng_dev *d, u8 type)
{
	u32 temp;

	ssv6xxx_ng_read_reg(d, ADR_SCRT_SET, &temp);
	temp &= ~PAIR_SCRT_MSK;
	temp |= type << PAIR_SCRT_SFT;
	ssv6xxx_ng_write_reg(d, ADR_SCRT_SET, temp);
	dev_dbg(d->dev, "ssv6xxx_ng: sec: pair cipher type %u\n", type);
}

static void ssv6xxx_ng_hw_set_group_type(struct ssv6xxx_ng_dev *d, u8 type)
{
	u32 temp;

	ssv6xxx_ng_read_reg(d, ADR_SCRT_SET, &temp);
	temp &= ~GRP_SCRT_MSK;
	temp |= type << GRP_SCRT_SFT;
	ssv6xxx_ng_write_reg(d, ADR_SCRT_SET, temp);
	dev_dbg(d->dev, "ssv6xxx_ng: sec: group cipher type %u\n", type);
}

/* ------------------------------------------------------------------------ */
/* Firmware WSID watch list (vendor hw_update_watch_wsid(),                  */
/* smac/dev.c:865-915)                                                       */
/* ------------------------------------------------------------------------ */

static int ssv6xxx_ng_wsid_op(struct ssv6xxx_ng_dev *d, u8 ops, u8 wsid_idx,
			      const u8 *addr, u8 hw_security)
{
	size_t cmd_len = HOST_CMD_HDR_LEN + sizeof(struct ssv6xxx_wsid_params);
	struct ssv6xxx_wsid_params *params;
	struct cfg_host_cmd *host_cmd;
	struct sk_buff *skb;
	int ret = 0;
	int retry = SSV6XXX_NG_WSID_CMD_RETRY;

	skb = alloc_skb(cmd_len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	/*
	 * One SDIO transfer, one physically contiguous buffer (see
	 * ssv6xxx_ng_do_iq_calib() for the reasoning).
	 */
	if (!virt_addr_valid(skb->data)) {
		dev_err(d->dev, "ssv6xxx_ng: sec: WSID command buffer is "
			"not physically contiguous\n");
		kfree_skb(skb);
		return -ENOMEM;
	}

	host_cmd = (struct cfg_host_cmd *)skb_put(skb, cmd_len);
	memset(host_cmd, 0, cmd_len);
	host_cmd->c_type = HOST_CMD;
	host_cmd->h_cmd = (u8)SSV6XXX_HOST_CMD_WSID_OP;
	host_cmd->len = cmd_len;

	params = (struct ssv6xxx_wsid_params *)host_cmd->dat8;
	params->cmd = ops;
	params->wsid_idx = wsid_idx;
	memcpy(&params->target_wsid[0], addr, ETH_ALEN);
	params->hw_security = hw_security;

	/* Vendor retry loop: the command path has no resource check. */
	while ((ret = ssv6xxx_ng_hci_send_cmd(d, skb)) != 0 && retry--)
		dev_dbg(d->dev, "ssv6xxx_ng: sec: WSID op %u retry %d\n",
			ops, SSV6XXX_NG_WSID_CMD_RETRY - retry);

	kfree_skb(skb);

	if (ret)
		dev_err(d->dev, "ssv6xxx_ng: sec: WSID op %u for wsid %u "
			"failed %d\n", ops, wsid_idx, ret);
	else
		dev_dbg(d->dev, "ssv6xxx_ng: sec: WSID op %u wsid %u "
			"security %u sent\n", ops, wsid_idx, hw_security);

	return ret;
}

static void ssv6xxx_ng_write_group_key(struct ssv6xxx_ng_dev *d,
				       struct ssv6xxx_ng_vif *vif_priv,
				       struct ssv6xxx_ng_sta *sta_priv);

void ssv6xxx_ng_sta_sec_add(struct ssv6xxx_ng_dev *d,
			    struct ssv6xxx_ng_sta *priv)
{
	struct ssv6xxx_ng_vif *vif_priv;

	if (!ssv6xxx_ng_hw_decrypt_enabled(d) ||
	    priv->hw_wsid < 0 || priv->hw_wsid >= SSV6XXX_NG_NUM_HW_STA)
		return;

	/*
	 * Vendor ssv6200_sta_add(): a hardware WSID starts on the software
	 * side of the firmware watch list; .set_key() promotes it to
	 * SSV6XXX_WSID_SEC_HW when a key is installed.
	 */
	ssv6xxx_ng_wsid_op(d, SSV6XXX_WSID_OPS_HWWSID_PAIRWISE_SET_TYPE,
			   (u8)priv->hw_wsid, priv->addr, SSV6XXX_WSID_SEC_SW);

	if (d->vif)
		vif_priv = (struct ssv6xxx_ng_vif *)d->vif->drv_priv;
	else
		vif_priv = NULL;

	/*
	 * A group key installed before this station existed (or after a
	 * sta_add/sta_remove cycle with the key still held) must be
	 * re-propagated to the new WSID table and the WSID promoted back to
	 * hardware - the vendor does the same dance for WEP in ssv6200_sta_add
	 * (smac/dev.c:3938-3947); group keys in station mode always follow the
	 * association there, so its TKIP/CCMP path never needs it. Here the
	 * order is not guaranteed.
	 */
	if (vif_priv && vif_priv->has_hw_decrypt && vif_priv->group_key_idx) {
		ssv6xxx_ng_write_group_key(d, vif_priv, priv);
		ssv6xxx_ng_wsid_op(d, SSV6XXX_WSID_OPS_HWWSID_GROUP_SET_TYPE,
				   (u8)priv->hw_wsid, priv->addr,
				   SSV6XXX_WSID_SEC_HW);
	} else {
		ssv6xxx_ng_wsid_op(d, SSV6XXX_WSID_OPS_HWWSID_GROUP_SET_TYPE,
				   (u8)priv->hw_wsid, priv->addr,
				   SSV6XXX_WSID_SEC_SW);
	}
}

void ssv6xxx_ng_sta_sec_remove(struct ssv6xxx_ng_dev *d,
			       struct ssv6xxx_ng_sta *priv)
{
	/*
	 * The vendor only messages the firmware about software WSIDs
	 * (>= SSV_NUM_HW_STA) here, and this driver's single station always
	 * occupies hardware WSID 0: a no-op unless that changes.
	 */
}

/* ------------------------------------------------------------------------ */
/* Key table writes (vendor _write_pairwise_key_to_hw(),                     */
/* _write_group_key_to_hw(), _set_aes_tkip_hw_crypto_group_key(),            */
/* smac/dev.c:1122-1260, SSV6200_ECO branch)                                 */
/* ------------------------------------------------------------------------ */

/*
 * The hardware derives WSID N's security block from the single base
 * programmed into ADR_SCRT_SET[SCRT_PKT_ID] as base + 0x10000 * N — that is
 * why the vendor always indexes hw_sec_key[0] and scales by 0x10000
 * (smac/dev.c:1175-1180, 1195-1197). init_mac() warns if its packet buffer
 * allocations ever drift from that layout.
 */
static u32 ssv6xxx_ng_sec_key_tbl(struct ssv6xxx_ng_dev *d, int wsid)
{
	return d->sh.hw_sec_key[0] + (0x10000 * wsid);
}

static void ssv6xxx_ng_write_words(struct ssv6xxx_ng_dev *d, u32 address,
				   const u32 *words, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		ssv6xxx_ng_write_reg(d, address + (i * 4), words[i]);
}

/* The first word of struct ssv6xxx_hw_sta_key: key indices and valid bit. */
static u32 ssv6xxx_ng_sta_key_word(u8 pair_key_idx, u8 group_key_idx)
{
	struct ssv6xxx_hw_sta_key hdr = {
		.pair_key_idx = pair_key_idx,
		.group_key_idx = group_key_idx,
	};
	u32 word;

	BUILD_BUG_ON(sizeof(hdr) != 52);
	BUILD_BUG_ON(sizeof(struct ssv6xxx_hw_key) != 48);
	BUILD_BUG_ON(sizeof(struct ssv6xxx_hw_sec) != 560);
	memcpy(&word, &hdr, sizeof(word));
	return word;
}

/*
 * The vendor keeps a shadow struct ssv6xxx_hw_sec per VIF and writes the
 * sta_key block out of it; the only fields that differ from the reset state
 * are the key bytes and the two index nibbles, so the block is composed here
 * instead. pair_key_idx is always 0 for the ciphers this driver offloads
 * (pairwise keys are keyidx 0, vendor smac/dev.c:1191), and the PN fields
 * install as zero like the vendor's fresh shadow does. struct
 * ssv6xxx_hw_sta_key = header word + 8 key words + 4 PN words.
 */
#define SSV6XXX_NG_STA_KEY_WORDS	13

static int ssv6xxx_ng_write_pairwise_key(struct ssv6xxx_ng_dev *d,
					 struct ssv6xxx_ng_vif *vif_priv,
					 struct ssv6xxx_ng_sta *sta_priv,
					 struct ieee80211_key_conf *key)
{
	u32 words[SSV6XXX_NG_STA_KEY_WORDS];
	u32 address;
	unsigned int i;

	/* vendor _write_pairwise_key_to_hw(): NULL/invalid station guard. */
	if (!sta_priv || sta_priv->hw_wsid < 0 ||
	    sta_priv->hw_wsid >= SSV_RC_MAX_STA) {
		dev_err(d->dev, "ssv6xxx_ng: sec: pairwise key without a "
			"hardware WSID\n");
		return -EOPNOTSUPP;
	}

	memset(words, 0, sizeof(words));
	words[0] = ssv6xxx_ng_sta_key_word(0, vif_priv->group_key_idx);
	for (i = 0; i < key->keylen; i += 4)
		words[1 + i / 4] = get_unaligned_le32(&key->key[i]);

	address = ssv6xxx_ng_sec_key_tbl(d, sta_priv->hw_wsid) +
		  3 * sizeof(struct ssv6xxx_hw_key) +
		  sta_priv->hw_wsid * sizeof(struct ssv6xxx_hw_sta_key);
	ssv6xxx_ng_write_words(d, address, words, ARRAY_SIZE(words));

	return 0;
}

#define SSV6XXX_NG_GROUP_KEY_WORDS	12

static void ssv6xxx_ng_write_group_key(struct ssv6xxx_ng_dev *d,
				       struct ssv6xxx_ng_vif *vif_priv,
				       struct ssv6xxx_ng_sta *sta_priv)
{
	u32 words[SSV6XXX_NG_GROUP_KEY_WORDS];
	u32 address;
	u32 word0;
	unsigned int i;
	u8 keyidx = vif_priv->group_key_idx;
	int wsid = sta_priv ? sta_priv->hw_wsid : -1;

	/*
	 * vendor _write_group_key_to_hw(): the group key material goes into
	 * the (keyidx - 1) slot of the WSID's table, then the sta_key header
	 * word is rewritten so the hardware picks the new group slot. The
	 * material comes from the VIF shadow (vif_priv->group_key), like the
	 * vendor's sramKey shadow.
	 */
	if (wsid < 0 || wsid >= SSV_RC_MAX_STA || keyidx == 0)
		return;

	memset(words, 0, sizeof(words));
	for (i = 0; i < SECURITY_KEY_LEN; i += 4)
		words[i / 4] = get_unaligned_le32(&vif_priv->group_key[keyidx - 1][i]);

	address = ssv6xxx_ng_sec_key_tbl(d, wsid) +
		  (keyidx - 1) * sizeof(struct ssv6xxx_hw_key);
	ssv6xxx_ng_write_words(d, address, words, ARRAY_SIZE(words));

	word0 = ssv6xxx_ng_sta_key_word(0, keyidx);
	address = ssv6xxx_ng_sec_key_tbl(d, wsid) +
		  3 * sizeof(struct ssv6xxx_hw_key) +
		  wsid * sizeof(struct ssv6xxx_hw_sta_key);
	ssv6xxx_ng_write_reg(d, address, word0);
}

/* ------------------------------------------------------------------------ */
/* mac80211 .set_key() (vendor ssv6200_set_key(), smac/dev.c:1803-2103)      */
/* ------------------------------------------------------------------------ */

/*
 * Resolve the by-value d->sta[] slot a mac80211 station currently occupies.
 * set_key() gets the drv_priv struct, but rx_deliver_work reads the slot
 * state (rx.c), so the hardware-decrypt flag has to land there; the slot is
 * re-resolved by address instead of trusting priv->idx (sta_remove does the
 * same).
 */
static struct ssv6xxx_ng_sta *ssv6xxx_ng_sta_slot(struct ssv6xxx_ng_dev *d,
						  const u8 *addr)
{
	unsigned int i;

	for (i = 0; i < SSV_RC_MAX_STA; i++) {
		if (d->sta[i].valid && ether_addr_equal(d->sta[i].addr, addr))
			return &d->sta[i];
	}

	return NULL;
}

int ssv6xxx_ng_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		       struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		       struct ieee80211_key_conf *key)
{
	struct ssv6xxx_ng_dev *d = hw->priv;
	struct ssv6xxx_ng_vif *vif_priv = (struct ssv6xxx_ng_vif *)vif->drv_priv;
	struct ssv6xxx_ng_sta *sta_priv = sta ?
		(struct ssv6xxx_ng_sta *)sta->drv_priv : NULL;
	enum ssv6xxx_ng_cipher cipher;
	struct ssv6xxx_ng_sta *slot;
	u8 me;

	/* Vendor: no security capability, no hardware crypto at all. */
	if (!ssv6xxx_ng_hw_decrypt_enabled(d)) {
		dev_dbg(d->dev, "ssv6xxx_ng: sec: hardware decryption off\n");
		return -EOPNOTSUPP;
	}

	cipher = ssv6xxx_ng_prepare_key(key);
	if (cipher == SSV_CIPHER_INVALID) {
		dev_dbg(d->dev, "ssv6xxx_ng: sec: cipher 0x%x not offloaded, "
			"mac80211 keeps it\n", key->cipher);
		return -EOPNOTSUPP;
	}
	if (key->keylen == 0 || key->keylen > SECURITY_KEY_LEN ||
	    key->keylen % 4) {
		dev_err(d->dev, "ssv6xxx_ng: sec: unsupported key length %d\n",
			key->keylen);
		return -EOPNOTSUPP;
	}
	me = ssv6xxx_ng_cipher_to_me(cipher);

	mutex_lock(&d->lock);

	switch (cmd) {
	case SET_KEY:
		if (key->keyidx == 0) {
			/* Pairwise (vendor _set_pairwise_key_tkip_ccmp()). */
			if (!sta_priv) {
				dev_err(d->dev, "ssv6xxx_ng: sec: pairwise "
					"key without a station\n");
				mutex_unlock(&d->lock);
				return -EOPNOTSUPP;
			}
			slot = ssv6xxx_ng_sta_slot(d, sta->addr);
			if (!slot) {
				dev_err(d->dev, "ssv6xxx_ng: sec: pairwise "
					"key for unregistered station %pM\n",
					sta->addr);
				mutex_unlock(&d->lock);
				return -EOPNOTSUPP;
			}
			sta_priv->has_hw_decrypt = true;
			slot->has_hw_decrypt = true;
			vif_priv->is_security_valid = true;

			ssv6xxx_ng_write_pairwise_key(d, vif_priv, slot, key);
			ssv6xxx_ng_hw_set_pair_type(d, me);
			if (slot->hw_wsid >= 0 &&
			    slot->hw_wsid < SSV6XXX_NG_NUM_HW_STA)
				ssv6xxx_ng_wsid_op(d,
						   SSV6XXX_WSID_OPS_HWWSID_PAIRWISE_SET_TYPE,
						   (u8)slot->hw_wsid, slot->addr,
						   SSV6XXX_WSID_SEC_HW);
			dev_dbg(d->dev, "ssv6xxx_ng: sec: pairwise key %u "
				"(%d bytes) installed for wsid %d\n",
				key->keyidx, key->keylen, slot->hw_wsid);
		} else {
			/* Group (vendor _set_group_key_tkip_ccmp()). */
			unsigned int i;

			vif_priv->group_cipher = me;
			vif_priv->has_hw_decrypt = true;
			vif_priv->group_key_idx = key->keyidx;
			vif_priv->is_security_valid = true;
			key->hw_key_idx = key->keyidx;

			/*
			 * Keep the material in the VIF shadow so a later
			 * sta_add() can re-propagate it (vendor sramKey).
			 */
			memset(vif_priv->group_key[key->keyidx - 1], 0,
			       SECURITY_KEY_LEN);
			memcpy(vif_priv->group_key[key->keyidx - 1], key->key,
			       min_t(u32, key->keylen, SECURITY_KEY_LEN));

			/*
			 * vendor _set_aes_tkip_hw_crypto_group_key() runs per
			 * station: every WSID's table gets the key material
			 * and the updated group slot index.
			 */
			for (i = 0; i < SSV_RC_MAX_STA; i++) {
				if (!d->sta[i].valid)
					continue;
				ssv6xxx_ng_write_group_key(d, vif_priv,
							   &d->sta[i]);
			}
			ssv6xxx_ng_hw_set_group_type(d, me);

			/*
			 * One firmware message, for the station the vendor would
			 * pick (the first on the VIF's list — here the single
			 * registered station).
			 */
			for (i = 0; i < SSV_RC_MAX_STA; i++) {
				if (!d->sta[i].valid ||
				    d->sta[i].hw_wsid < 0 ||
				    d->sta[i].hw_wsid >= SSV6XXX_NG_NUM_HW_STA)
					continue;
				ssv6xxx_ng_wsid_op(d,
						   SSV6XXX_WSID_OPS_HWWSID_GROUP_SET_TYPE,
						   (u8)d->sta[i].hw_wsid,
						   d->sta[i].addr,
						   SSV6XXX_WSID_SEC_HW);
				break;
			}
			dev_dbg(d->dev, "ssv6xxx_ng: sec: group key %u "
				"(%d bytes) installed\n",
				key->keyidx, key->keylen);
		}
		break;

	case DISABLE_KEY:
		if (key->keyidx == 0) {
			/* Vendor: pair type back to ME_NONE, sta flag off. */
			if (sta_priv)
				sta_priv->has_hw_decrypt = false;
			slot = sta ? ssv6xxx_ng_sta_slot(d, sta->addr) : NULL;
			if (slot)
				slot->has_hw_decrypt = false;
			ssv6xxx_ng_hw_set_pair_type(d, ME_NONE);
			dev_dbg(d->dev, "ssv6xxx_ng: sec: pairwise key "
				"removed\n");
		} else {
			vif_priv->group_cipher = ME_NONE;
			vif_priv->group_key_idx = 0;
			vif_priv->has_hw_decrypt = false;
			vif_priv->is_security_valid = false;
			ssv6xxx_ng_hw_set_group_type(d, ME_NONE);
			dev_dbg(d->dev, "ssv6xxx_ng: sec: group key %u "
				"removed\n", key->keyidx);
		}
		break;

	default:
		mutex_unlock(&d->lock);
		return -EINVAL;
	}

	mutex_unlock(&d->lock);

	/*
	 * Decrypt-only offload: mac80211 keeps its software key so TX frames
	 * still arrive encrypted (vendor CONFIG_SSV_HW_ENCRYPT_SW_DECRYPT
	 * intent, implemented coherently — see sec.h). The hardware state
	 * above only drives the RX path.
	 */
	return -EOPNOTSUPP;
}
