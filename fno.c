/**
 *  Copyright 2026 Morse Micro
 */

#include <linux/bitfield.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/module.h>
#include <linux/rtnetlink.h>
#include <linux/workqueue.h>
#include <net/cfg80211.h>
#include <net/genetlink.h>
#include <net/sock.h>

#include "bus.h"
#include "command.h"
#include "command_netlink.h"
#include "debug.h"
#include "fno.h"
#include "hw.h"
#include "mac.h"
#include "mmagic_netlink.h"
#include "ps.h"
#include "skb_header.h"
#include "skbq.h"

/* WAR for SW-22843. CMD YAPS pool is 10 pages and MMAGIC doesn't support fragmentation */
#define MMAGIC_MAX_LEN 1982

/* FNO status register definitions */
#define FNO_STATUS_LINK_UP		BIT(0)
#define FNO_STATUS_RESET_PENDING	BIT(3)
/* Holds an enum fno_status_routing */
#define FNO_STATUS_ROUTING		GENMASK(2, 1)

/*
 * fno_vif - singleton FNO vif in Full Network Offload mode
 *
 * FNO only supports one station virtual interface. This is a pointer to its private structure,
 * or NULL if it was removed.
 *
 * TODO: refactor private struct layout to allow multiple vifs, remove this global pointer.
 */
static struct morse_vif *sta_fno_vif;

static struct morse_vif *morse_fno_ndev_idx_to_vif(int idx)
{
	if (sta_fno_vif && sta_fno_vif->ndev->ifindex == idx)
		return sta_fno_vif;

	return NULL;
}

static int morse_mmagic_passthrough_doit(struct sk_buff *skb, struct genl_info *info)
{
	struct morse_vif *fno_vif;
	struct morse_skbq *mq;
	struct sk_buff *tx_skb;
	struct nlattr *attr;
	struct morse *mors;
	int len;
	int ret;

	attr = info->attrs[MORSE_MMAGIC_A_MSG];
	if (!attr)
		return -EINVAL;
	len = nla_len(attr);
	if (len <= 0)
		return -EINVAL;

	if (len > MMAGIC_MAX_LEN)
		return -E2BIG;

	fno_vif = morse_fno_get_vif();
	if (!fno_vif)
		return -ENODEV;

	mors = morse_vif_to_morse(fno_vif);
	mq = morse_chip_if_cmd_q(mors);
	tx_skb = morse_skbq_alloc_skb(mq, len);
	if (!tx_skb)
		return -ENOMEM;

	nla_memcpy(tx_skb->data, attr, len);
	ret = morse_skbq_skb_tx(mq, &tx_skb, NULL, MORSE_SKB_CHAN_MMAGIC);
	if (ret)
		MORSE_ERR_RATELIMITED(mors, "%s: mmagic tx failed: %d\n", __func__, ret);

	return ret;
}

static const struct nla_policy morse_mmagic_policy[MORSE_MMAGIC_A_MAX + 1] = {
	[MORSE_MMAGIC_A_MSG] = { .type = NLA_BINARY },
};

static const struct genl_ops morse_mmagic_ops[] = {
	{
		.cmd	= MORSE_MMAGIC_CMD_PASSTHROUGH,
		.doit	= morse_mmagic_passthrough_doit,
#if KERNEL_VERSION(5, 2, 0) > LINUX_VERSION_CODE && !defined(MAC80211_BACKPORT_VERSION_CODE)
		.policy = morse_mmagic_policy,
#endif
	}
};

static const struct genl_multicast_group morse_mmagic_mcgrps[] = {
	{
		.name = MORSE_MMAGIC_MC_GRP_NAME,
	},
};

static struct genl_family morse_mmagic_genl = {
	.name = MORSE_MMAGIC_GENL_NAME,
	.version = MORSE_MMAGIC_GENL_VERSION,
	.module = THIS_MODULE,
	.maxattr = MORSE_MMAGIC_A_MAX,
	.netnsok = false,
	.hdrsize = 0,
	.ops = morse_mmagic_ops,
	.n_ops = ARRAY_SIZE(morse_mmagic_ops),
	.mcgrps = morse_mmagic_mcgrps,
	.n_mcgrps = ARRAY_SIZE(morse_mmagic_mcgrps),
	.parallel_ops = true,
#if KERNEL_VERSION(5, 2, 0) <= LINUX_VERSION_CODE || defined(MAC80211_BACKPORT_VERSION_CODE)
	.policy = morse_mmagic_policy,
#endif
};

void morse_fno_mmagic_rx(struct morse *mors, struct sk_buff *skb)
{
	/* Index into morse_mmagic_mcgrps[] */
	const unsigned int mcgrp_idx = 0;

	struct sk_buff *msg;
	void *hdr;
	int ret;

	if (!morse_fno_get_vif())
		goto free_skb;

	msg = genlmsg_new(nla_total_size(skb->len), GFP_KERNEL);
	if (!msg)
		goto free_skb;

	hdr = genlmsg_put(msg, 0, 0, &morse_mmagic_genl, 0, MORSE_MMAGIC_CMD_PASSTHROUGH);
	if (!hdr) {
		nlmsg_free(msg);
		goto free_skb;
	}

	ret = nla_put(msg, MORSE_MMAGIC_A_MSG, skb->len, skb->data);
	if (ret) {
		genlmsg_cancel(msg, hdr);
		nlmsg_free(msg);
		goto free_skb;
	}

	genlmsg_end(msg, hdr);

	ret = genlmsg_multicast(&morse_mmagic_genl, msg, 0, mcgrp_idx, GFP_KERNEL);
	if (ret && ret != -ESRCH) /* -ESRCH means nobody is listening */
		MORSE_ERR(mors, "%s: mmagic multicast failed: %d\n", __func__, ret);

free_skb:
	dev_kfree_skb_any(skb);
}

static int morse_cmd_genl_direct_to_hw_doit(struct sk_buff *skb, struct genl_info *info);

static const struct nla_policy morse_cmd_genl_policy[] = {
	[MORSE_CMD_GENL_A_MSG] = { .type = NLA_BINARY,
				   .len = sizeof(struct morse_cmd_req_vendor) },
	[MORSE_CMD_GENL_A_IFINDEX] = { .type = NLA_U32 },
};

static const struct genl_ops morse_cmd_genl_ops[] = {
	{
		.cmd	= MORSE_CMD_GENL_CMD_DIRECT_TO_HW,
		.doit	= morse_cmd_genl_direct_to_hw_doit,
		.flags	= GENL_UNS_ADMIN_PERM,
#if KERNEL_VERSION(5, 2, 0) > LINUX_VERSION_CODE && !defined(MAC80211_BACKPORT_VERSION_CODE)
		.policy = morse_cmd_genl_policy,
#endif
	}
};

static struct genl_family morse_cmd_genl = {
	.name = MORSE_CMD_GENL_NAME,
	.version = MORSE_CMD_GENL_VERSION,
	.module = THIS_MODULE,
	.maxattr = MORSE_CMD_GENL_A_MAX,
	.netnsok = false,
	.hdrsize = 0,
	.ops = morse_cmd_genl_ops,
	.n_ops = ARRAY_SIZE(morse_cmd_genl_ops),
	.parallel_ops = true,
#if KERNEL_VERSION(5, 2, 0) <= LINUX_VERSION_CODE || defined(MAC80211_BACKPORT_VERSION_CODE)
	.policy = morse_cmd_genl_policy,
#endif
};

static int morse_cmd_genl_direct_to_hw_doit(struct sk_buff *skb, struct genl_info *info)
{
	struct morse_cmd_req_vendor *req;
	struct morse_cmd_resp_vendor *resp;
	struct morse_vif *fno_vif;
	struct sk_buff *resp_skb;
	struct nlattr *attr;
	struct morse *mors;
	int req_len;
	int resp_len = 0;
	void *hdr;
	int ret;

	attr = info->attrs[MORSE_CMD_GENL_A_IFINDEX];
	if (!attr)
		return -EINVAL;

	fno_vif = morse_fno_ndev_idx_to_vif(nla_get_u32(attr));
	if (!fno_vif)
		return -ENODEV;

	mors = morse_vif_to_morse(fno_vif);

	attr = info->attrs[MORSE_CMD_GENL_A_MSG];
	if (!attr)
		return -EINVAL;

	req = nla_data(attr);
	req_len = nla_len(attr);
	if (req_len < sizeof(req->hdr) ||
	    req_len < le16_to_cpu(req->hdr.len) + sizeof(req->hdr))
		return -EINVAL;

	resp = kzalloc(sizeof(*resp), GFP_KERNEL);
	if (!resp)
		return -ENOMEM;

	mutex_lock(&mors->lock);
	ret = morse_cmd_vendor(mors, fno_vif, req, req_len, resp, &resp_len);
	mutex_unlock(&mors->lock);

	if (ret)
		goto exit;

	resp_skb = genlmsg_new(nla_total_size(resp_len), GFP_KERNEL);
	if (!resp_skb) {
		ret = -ENOMEM;
		goto exit;
	}

	hdr = genlmsg_put_reply(resp_skb, info, &morse_cmd_genl, 0,
				MORSE_CMD_GENL_CMD_DIRECT_TO_HW);
	if (!hdr) {
		ret = -EMSGSIZE;
		goto free_resp_skb;
	}

	ret = nla_put(resp_skb, MORSE_CMD_GENL_A_MSG, resp_len, resp);
	if (ret)
		goto free_resp_skb;

	genlmsg_end(resp_skb, hdr);

	ret = genlmsg_reply(resp_skb, info);
	goto exit;

free_resp_skb:
	nlmsg_free(resp_skb);
exit:
	kfree(resp);
	return ret;
}

/** Ethernet Tool operations */
static const struct ethtool_ops mors_fno_ethtool_ops = {
	/*
	 * TBD
	 * Place holder of what we need to do. Do not remove
	 */
	/*
	 * .get_drvinfo = morse_ethtool__get_drvinfo,
	 * .get_link = morse_ethtool_op_get_link,
	 * .get_strings = morse_ethtool_et_strings,
	 * .get_ethtool_stats = morse_ethtool_et_stats,
	 * .get_sset_count = morse_ethtool_et_sset_count,
	 */
};

struct morse_vif *morse_fno_get_vif(void)
{
	return sta_fno_vif;
}

static int morse_fno_ndev_open(struct net_device *ndev)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();
	struct morse *mors = morse_vif_to_morse(fno_vif);

	if (fno_vif->fno_started)
		return 0;

	fno_vif->fno_started = true;

	if (mors->fno.routing == FNO_STATUS_ROUTING_INTERNAL)
		MORSE_INFO(mors,
			   "%s: wlan.routing is set to \"internal\", %s will not carry traffic\n",
			   __func__, ndev->name);

	return 0;
}

static int morse_fno_ndev_close(struct net_device *ndev)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();

	if (!fno_vif->fno_started)
		return 0;

	fno_vif->fno_started = false;

	return 0;
}

static int morse_fno_ndev_set_mac_address(struct net_device *ndev, void *addr)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();
	struct morse *mors = morse_vif_to_morse(fno_vif);
	struct sockaddr *sa = addr;

	if (ether_addr_equal_unaligned(sa->sa_data, mors->macaddr)) {
		MORSE_ERR(mors, "%s: %pM is in use by the chip\n", __func__, mors->macaddr);
		return -EADDRINUSE;
	}

	return eth_mac_addr(ndev, addr);
}

static netdev_tx_t morse_fno_data_tx(struct sk_buff *skb, struct net_device *dev)
{
	int ret;
	int aci;
	struct morse_skbq *mq;
	struct morse_vif *fno_vif = morse_fno_get_vif();
	struct morse *mors;
	union morse_skb_hdr_info skb_hdr_info = {
		.tx_info.flags = cpu_to_le32(MORSE_TX_CONF_FLAGS_FULLMAC_REPORT),
	};

	if (!fno_vif || !fno_vif->fno_started || !netif_carrier_ok(dev)) {
		dev_kfree_skb_any(skb);
		dev->stats.tx_dropped++;

		return NETDEV_TX_OK;
	}

	mors = morse_vif_to_morse(fno_vif);

	/* This intentionally differs from SK_PACING_SHIFT */
	sk_pacing_shift_update(skb->sk, 3);

	skb->priority = cfg80211_classify8021d(skb, NULL);
	aci = dot11_tid_to_ac(skb->priority);
	mq = morse_chip_if_data_q(mors, aci);
	skb_hdr_info.tx_info.tid = skb->priority;

	ret = morse_skbq_skb_tx(mq, &skb, &skb_hdr_info, MORSE_SKB_CHAN_WIPHY);
	if (ret < 0) {
		MORSE_DBG_RATELIMITED(mors, "%s failed with error [%d]\n", __func__, ret);
		dev->stats.tx_dropped++;
		dev->stats.tx_aborted_errors++;
		return NETDEV_TX_OK;
	}

	/* Pause the netdev queue once the data SKBQs (all ACs) are full */
	morse_chip_if_may_stop_tx_queues(mors);

	dev->stats.tx_packets++;
	dev->stats.tx_bytes += skb->len;
	return NETDEV_TX_OK;
}

void morse_fno_data_rx(struct morse *mors, struct sk_buff *skb)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();
	struct net_device *ndev;

	if (!fno_vif || !fno_vif->fno_started) {
		dev_kfree_skb_any(skb);
		return;
	}

	ndev = fno_vif->ndev;
	skb->dev = ndev;
	skb->protocol = eth_type_trans(skb, ndev);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += skb->len;
#if KERNEL_VERSION(5, 18, 0) <= LINUX_VERSION_CODE
	netif_rx(skb);
#else
	netif_rx_ni(skb);
#endif
}

static const struct net_device_ops fno_netdev_ops = {
	.ndo_open = morse_fno_ndev_open,
	.ndo_stop = morse_fno_ndev_close,
	.ndo_start_xmit = morse_fno_data_tx,
	.ndo_set_mac_address = morse_fno_ndev_set_mac_address,
};

int morse_fno_firmware_sync(struct morse *mors, bool reset_fw)
{
	int ret;

	if (!reset_fw && morse_hw_coredump_if_stopped(mors))
		reset_fw = true;

	if (reset_fw) {
		if (mors->cfg->pre_firmware_ndr)
			mors->cfg->pre_firmware_ndr(mors);

		morse_claim_bus(mors);
		morse_hw_clear_aon(mors);
		morse_release_bus(mors);

		MORSE_INFO(mors, "%s: FNO firmware digital reset\n", __func__);
		ret = morse_hw_digital_reset(mors);
		if (ret)
			goto exit;
	}

	ret = morse_firmware_get_host_table_ptr(mors);
	if (ret) {
		MORSE_ERR(mors, "FW manifest pointer not set (ret:%d)\n", ret);
		goto exit;
	}

	ret = morse_hw_enable_fno_status_interrupt(mors, true);
	if (ret)
		MORSE_ERR(mors, "%s: failed to enable FNO status IRQ (ret:%d)\n", __func__, ret);

exit:
	return ret;
}

static void morse_fno_status_work(struct work_struct *work);

struct morse *morse_fno_create(size_t priv_size)
{
	struct morse *mors;

	mors = kzalloc(sizeof(*mors) + priv_size, GFP_KERNEL);
	if (!mors)
		return NULL;

	INIT_WORK(&mors->fno.status_work, morse_fno_status_work);

	mors->fno.wq = create_singlethread_workqueue("MorseFnoWorkQ");
	if (!mors->fno.wq) {
		kfree(mors);
		return NULL;
	}

	return mors;
}

void morse_fno_destroy(struct morse *mors)
{
	destroy_workqueue(mors->fno.wq);
	debugfs_remove(mors->debug.debugfs_phy);

	kfree(mors);
}

int morse_fno_register(struct morse *mors)
{
	struct morse_vif *fno_vif;
	struct net_device *ndev;
	u8 local_addr[ETH_ALEN];
	bool ndev_registered = false;
	bool mmagic_registered = false;
	int ret;

	morse_skbq_stale_tx_status_timer_init(mors);

	rtnl_lock();
	ndev = alloc_etherdev(sizeof(*fno_vif));
	if (!ndev) {
		ret = -ENOMEM;
		goto err;
	}

	fno_vif = netdev_priv(ndev);
	fno_vif->ndev = ndev;
	fno_vif->custom_configs = &mors->custom_configs;

	SET_NETDEV_DEV(ndev, mors->dev);

	/*
	 * The netdev MAC address must be distinct from FNO firmware’s internal
	 * MAC address since the two interfaces are bridged virtually inside the chip.
	 * By default we use the chip MAC address with the locally administered bit set.
	 */
	ether_addr_copy(local_addr, mors->macaddr);
	local_addr[0] |= 0x02;

	memcpy(ndev->perm_addr, local_addr, ETH_ALEN);
#if KERNEL_VERSION(5, 17, 0) > LINUX_VERSION_CODE
	memcpy(ndev->dev_addr, local_addr, ETH_ALEN);
#else
	dev_addr_set(ndev, local_addr);
#endif

	mors->extra_tx_offset = FULLMAC_EXTRA_TX_OFFSET;

	ndev->netdev_ops = &fno_netdev_ops;
	ndev->needed_headroom = ETH_HLEN + sizeof(struct morse_buff_skb_header) +
			       mors->bus_ops->bulk_alignment +
			       mors->extra_tx_offset;
#if KERNEL_VERSION(4, 12, 0) <= LINUX_VERSION_CODE
	ndev->needs_free_netdev = true;
#else
	ndev->destructor = free_netdev;
#endif
	netdev_set_default_ethtool_ops(ndev, &mors_fno_ethtool_ops);

	ret = register_netdevice(ndev);
	if (ret)
		goto err;
	ndev_registered = true;

	ret = genl_register_family(&morse_mmagic_genl);
	if (ret)
		goto err;
	mmagic_registered = true;

	ret = genl_register_family(&morse_cmd_genl);
	if (ret)
		goto err;

	ret = morse_init_debug(mors, NULL);
	if (ret)
		MORSE_ERR(mors, "Unable to create debugfs files\n");

	morse_ps_update_interface_state(mors, fno_vif, true);

	netif_carrier_off(ndev);
	sta_fno_vif = fno_vif;
	rtnl_unlock();

	morse_fno_status_notify(mors);

#ifdef MODULE
	if (is_log_modparams_on_boot_enabled())
		morse_log_modparams(mors);
#endif

	return ret;

err:
	if (mmagic_registered)
		genl_unregister_family(&morse_mmagic_genl);
	if (ndev_registered)
		unregister_netdevice(ndev);
	else
		free_netdev(ndev);
	rtnl_unlock();
	morse_skbq_stale_tx_status_timer_finish(mors);
	return ret;
}

void morse_fno_deinit(struct morse *mors)
{
	struct net_device *ndev;

	if (!sta_fno_vif)
		return;

	ndev = sta_fno_vif->ndev;

	morse_hw_enable_fno_status_interrupt(mors, false);
	cancel_work_sync(&mors->fno.status_work);

	genl_unregister_family(&morse_mmagic_genl);
	genl_unregister_family(&morse_cmd_genl);
	unregister_netdev(ndev);

	morse_chip_if_flush_cmds(mors);
	morse_chip_if_flush_tx_data(mors);
	morse_skbq_stale_tx_status_timer_finish(mors);
	morse_ps_finish(mors);

	sta_fno_vif = NULL;
}

void morse_fno_stop_tx_queues(struct morse *mors)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();

	if (!fno_vif || !fno_vif->ndev)
		return;

	mors->debug.page_stats.queue_stop++;
	netif_stop_queue(fno_vif->ndev);

	set_bit(MORSE_STATE_FLAG_DATA_QS_STOPPED, &mors->state_flags);
}

void morse_fno_cleanup_during_restart(struct morse *mors)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();

	if (!fno_vif || !fno_vif->ndev)
		return;

	netif_carrier_off(fno_vif->ndev);
	fno_vif->fno_started = false;

	set_bit(MORSE_STATE_FLAG_DATA_QS_STOPPED, &mors->state_flags);
}

static void morse_fno_set_link_status(struct morse *mors, bool up)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();

	if (!fno_vif || !fno_vif->ndev)
		return;

	if (netif_carrier_ok(fno_vif->ndev) == up)
		return;

	MORSE_INFO(mors, "%s: WLAN link %s\n", __func__, up ? "up" : "down");

	if (!up) {
		netif_carrier_off(fno_vif->ndev);
		return;
	}

	netif_carrier_on(fno_vif->ndev);
	netif_wake_queue(fno_vif->ndev);
}

/* Read the FNO status word and apply it to the netdev. */
static void morse_fno_status_work(struct work_struct *work)
{
	struct morse *mors = container_of(work, struct morse, fno.status_work);
	u32 status;
	int ret;

	if (!morse_fno_get_vif())
		return;

	if (!morse_hw_is_on(mors))
		return;

	mutex_lock(&mors->lock);

	if (!mors->fno.status_addr) {
		MORSE_WARN_RATELIMITED(mors, "%s: firmware does not advertise FNO status\n",
				       __func__);
		goto exit;
	}

	morse_claim_bus(mors);
	ret = morse_reg32_read(mors, mors->fno.status_addr, &status);
	morse_release_bus(mors);
	if (ret) {
		MORSE_ERR_RATELIMITED(mors, "%s: failed to read FNO status: %d\n", __func__, ret);
		goto exit;
	}

	if (status & FNO_STATUS_RESET_PENDING) {
		morse_watchdog_driver_restart(mors);
		goto exit;
	}

	mors->fno.routing = FIELD_GET(FNO_STATUS_ROUTING, status);

	morse_fno_set_link_status(mors, (status & FNO_STATUS_LINK_UP) &&
				  mors->fno.routing != FNO_STATUS_ROUTING_INTERNAL);

exit:
	mutex_unlock(&mors->lock);
}

void morse_fno_wake_tx_queues(struct morse *mors)
{
	struct morse_vif *mors_fno_vif = morse_fno_get_vif();

	if (!mors_fno_vif || !mors_fno_vif->ndev)
		return;

	if (!mors_fno_vif->fno_started)
		return;

	netif_wake_queue(mors_fno_vif->ndev);

	clear_bit(MORSE_STATE_FLAG_DATA_QS_STOPPED, &mors->state_flags);
}

void morse_fno_restarted(struct morse *mors)
{
	struct morse_vif *fno_vif = morse_fno_get_vif();
	u32 attach_cfg = morse_hw_get_attach_config();
	int ret;

	if (mors->cfg->post_firmware_ndr)
		mors->cfg->post_firmware_ndr(mors);

	mors->headless.state = HEADLESS_ON;

	ret = morse_hw_attach(mors, attach_cfg);
	if (ret)
		MORSE_ERR(mors, "%s: reattach failed after FNO restarted", __func__);

	if (!fno_vif || !fno_vif->ndev)
		return;

	fno_vif->fno_started = true;
	morse_fno_status_notify(mors);
}

void morse_fno_status_notify(struct morse *mors)
{
	if (mors->fno.wq)
		queue_work(mors->fno.wq, &mors->fno.status_work);
}
