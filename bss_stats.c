/*
 * Copyright 2025 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */

#include "debug.h"
#include "bss_stats.h"
#include "vendor.h"

/* BSS stats peer list and timer are used for all VIF types except STA */
static inline bool morse_bss_stats_has_peer_list(struct morse_vif *mors_vif)
{
	return morse_vif_to_ieee80211_vif(mors_vif)->type != NL80211_IFTYPE_STATION;
}

/**
 * Structure passed to station iterate func
 */
struct sta_stats_iter_data {
	const struct ieee80211_vif *vif;
	u16 num_stas_alloc;
	struct morse_evt_bss_stats *evt_data;
	u8 *next_sta_entry;
	size_t evt_data_len;
};

/**
 * Structure passed for finding most-used rate
 */
struct max_mcs_info {
	u16 mcs;
	u16 bw;
	u32 count;
};

/* Add an inactive STA entry to the buffer */
#define ADD_INACTIVE_STA(ptr, mac_addr)                  \
	do {                                                 \
		*(ptr)++ = MORSE_STA_TYPE_INACTIVE;              \
		memcpy(ptr, mac_addr, ETH_ALEN);                        \
		(ptr) += ETH_ALEN;                                      \
	} while (0)

/* Get next STA entry in the buffer based on active STA or not */
#define NEXT_STA_ENTRY_PTR(ptr, is_active) \
	((is_active) \
	 ? ((u8 *)(ptr) + 1 + sizeof(struct morse_active_sta_stats)) \
	 : ((u8 *)(ptr) + 1 + sizeof(struct morse_inactive_sta_info)))

/**
 * find_max_mcs_info() - Find the most-used MCS/BW bin in a TX/RX histogram
 *
 * @stats: Morse STA statistics structure
 * @is_tx: Flag to notify if find is for Tx or Rx
 * @out:  Output struct to receive {mcs, bw, count}; must be non-NULL
 *
 * Return: none
 */
static void find_max_mcs_info(struct morse_sta_stats *stats, bool is_tx,
				     struct max_mcs_info *out)
{
	struct morse_sta_stats_mcs_hist *hist;
	size_t i;
	size_t j;

	if (!stats || !out)
		return;

	hist = is_tx ? &stats->tx_mcs_hist : &stats->rx_mcs_hist;

	for (i = 0; i < ARRAY_SIZE(hist->h); i++) {
		const u32 *row = hist->h[i];

		for (j = 0; j < ARRAY_SIZE(hist->h[0]); j++) {
			if (row[j] > out->count) {
				out->count = row[j];
				out->mcs = i;
				out->bw = j;
			}
		}
	}
}

/**
 * prepare_sta_stats() - Prepare STA statistics. Called per active STA.
 *
 * @data: iterative func data
 * @sta: ieee80211 STA context
 */
static void prepare_sta_stats(void *data, struct morse_sta *msta)
{
	struct sta_stats_iter_data *iter_data = data;
	struct morse_vif *mors_vif =
		ieee80211_vif_to_morse_vif((struct ieee80211_vif *)iter_data->vif);
	const struct morse *mors = morse_vif_to_morse(mors_vif);
	struct ieee80211_sta *sta = morse_sta_to_ieee80211_sta(msta);
	struct morse_bss_stats_context *bss_stats;
	struct morse_active_sta_stats *sta_stats;
	struct morse_bss_stats_sta *bs_sta;
	struct morse_sta_entry *sta_entry;
	struct max_mcs_info tx_mcs_info;
	struct max_mcs_info rx_mcs_info;
	struct mmrc_rate tx_rate;
	size_t partial_stats_size = offsetof(struct morse_sta_stats, last_reset_time);
	unsigned long next_hist_reset = 0;
	u64 now, elapsed_ns;
	u32 total_tx_pkts = 0, total_rx_pkts = 0;
	int ac;
	u16 sta_index;

	if (!mors_vif->ap)
		return;

	bss_stats = &mors_vif->bss_stats;
	lockdep_assert_held(&bss_stats->lock);

	if (!msta) {
		MORSE_WARN_ON(FEATURE_ID_RAW, 1);
		return;
	}

	if (msta->vif != iter_data->vif)
		return;

	/* Make sure the BSS stats layout matches assumptions */
	BUILD_BUG_ON(offsetof(struct morse_sta_stats, hist_last_reset_jiffies) <
			offsetof(struct morse_sta_stats, last_reset_time));
#ifdef CONFIG_MORSE_RC
	BUILD_BUG_ON(offsetof(struct morse_sta_stats, tx_mcs_hist) <
			offsetof(struct morse_sta_stats, hist_last_reset_jiffies));
#endif

	bs_sta = &msta->bss_stats_sta;
	sta_index = iter_data->evt_data->num_stas;
	if (sta_index >= iter_data->num_stas_alloc) {
		MORSE_DBG(mors, "no space for new STA %pM in stats\n",
		       msta->addr);
		return;
	}
	sta_entry = (struct morse_sta_entry *)iter_data->next_sta_entry;
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
		total_tx_pkts += bs_sta->stats->num_tx_pkts[ac];
		total_rx_pkts += bs_sta->stats->num_rx_pkts[ac];
	}
	iter_data->evt_data->num_stas++;
	/* Not an active STA, fill basic info */
	if (!total_tx_pkts && !total_rx_pkts) {
		sta_entry->is_active = false;
		memcpy(sta_entry->sta_info.mac_addr, msta->addr, ETH_ALEN);
		sta_entry->sta_info.raw_priority = msta->raw_priority;
		sta_entry->sta_info.avg_rssi = msta->avg_rssi;
		sta_entry->sta_info.aid = sta->aid;
		iter_data->next_sta_entry = NEXT_STA_ENTRY_PTR(sta_entry, false);
		iter_data->evt_data_len += 1 + sizeof(struct morse_inactive_sta_info);
		return;
	}

	iter_data->evt_data->num_active_stas++;
	sta_entry->is_active = true;
	sta_stats = &sta_entry->sta_stats;

	memcpy(sta_stats->num_tx_bytes, &bs_sta->stats->num_tx_bytes,
		sizeof(bs_sta->stats->num_tx_bytes));
	memcpy(sta_stats->num_rx_bytes, &bs_sta->stats->num_rx_bytes,
		sizeof(bs_sta->stats->num_rx_bytes));
	memcpy(sta_stats->mac_addr, msta->addr, ETH_ALEN);
	sta_stats->aid = sta->aid;
	sta_stats->avg_rssi = msta->avg_rssi;
	memcpy(sta_stats->num_tx_pkts, &bs_sta->stats->num_tx_pkts,
		sizeof(bs_sta->stats->num_tx_pkts));
	memcpy(sta_stats->num_rx_pkts, &bs_sta->stats->num_rx_pkts,
		sizeof(bs_sta->stats->num_rx_pkts));
	sta_stats->avg_tx_pkt_size = bs_sta->stats->avg_tx_pkt_size;
	sta_stats->avg_rx_pkt_size = bs_sta->stats->avg_rx_pkt_size;
	sta_stats->avg_tx_iat_us = bs_sta->stats->avg_tx_iat_us;
	sta_stats->avg_rx_iat_us = bs_sta->stats->avg_rx_iat_us;
	sta_stats->avg_tx_jitter_us = bs_sta->stats->avg_tx_jitter_us;
	sta_stats->avg_rx_jitter_us = bs_sta->stats->avg_rx_jitter_us;

#ifdef CONFIG_MORSE_RC
	memset(&tx_mcs_info, 0, sizeof(tx_mcs_info));
	memset(&rx_mcs_info, 0, sizeof(rx_mcs_info));

	find_max_mcs_info(bs_sta->stats, true, &tx_mcs_info);
	find_max_mcs_info(bs_sta->stats, false, &rx_mcs_info);
	tx_rate = READ_ONCE(msta->last_tx_rate);

	sta_stats->avg_tx_mcs_info.mcs = tx_mcs_info.mcs;
	sta_stats->avg_tx_mcs_info.bw = tx_mcs_info.bw;
	sta_stats->avg_tx_mcs_info.short_gi = tx_rate.guard;
	sta_stats->avg_rx_mcs_info.mcs = rx_mcs_info.mcs;
	sta_stats->avg_rx_mcs_info.bw = rx_mcs_info.bw;
	sta_stats->last_tx_rate_kbps =
	    BPS_TO_KBPS(mmrc_calculate_theoretical_throughput(tx_rate));
	if (msta->last_rx.is_data_set) {
		struct morse_skb_rx_status *status = &msta->last_rx.data_status;
		struct mmrc_rate rx_rate = {};

		rx_rate.guard = morse_ratecode_sgi_get(status->morse_ratecode);
		rx_rate.flags = morse_ratecode_rts_get(status->morse_ratecode);
		rx_rate.rate = morse_ratecode_mcs_index_get(status->morse_ratecode);
		rx_rate.ss = morse_ratecode_nss_index_get(status->morse_ratecode);
		rx_rate.bw = morse_ratecode_bw_index_get(status->morse_ratecode);

		sta_stats->last_rx_rate_kbps =
			BPS_TO_KBPS(mmrc_calculate_theoretical_throughput(rx_rate));
		sta_stats->avg_rx_mcs_info.short_gi = rx_rate.guard;
	}
#endif
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
		sta_stats->num_tx_retries += bs_sta->stats->num_tx_retries[ac];
		sta_stats->num_rx_retries += bs_sta->stats->num_rx_retries[ac];
	}
	now = ktime_get_ns();
	elapsed_ns = now - bs_sta->stats->last_reset_time;
	do_div(elapsed_ns, 1000);
	sta_stats->monitor_window_us = elapsed_ns;
	memset(bs_sta->stats, 0, partial_stats_size);
	bs_sta->stats->last_reset_time = now;
	next_hist_reset = bs_sta->stats->hist_last_reset_jiffies +
			     msecs_to_jiffies(TX_RX_HIST_RESET_INTVL_SECS);
	if (time_after(jiffies, next_hist_reset)) {
#ifdef CONFIG_MORSE_RC
		memset(&bs_sta->stats->tx_mcs_hist, 0, sizeof(bs_sta->stats->tx_mcs_hist));
		memset(&bs_sta->stats->rx_mcs_hist, 0, sizeof(bs_sta->stats->rx_mcs_hist));
#endif
		bs_sta->stats->hist_last_reset_jiffies = jiffies;
	}
	sta_stats->raw_priority = msta->raw_priority;
	iter_data->next_sta_entry = NEXT_STA_ENTRY_PTR(sta_entry, true);
	iter_data->evt_data_len += sizeof(struct morse_sta_entry);
}

/**
 * morse_bss_stats_timer_cb() - BSS stats timer callback
 *
 * @t: BSS Stats context
 */
#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
static void morse_bss_stats_timer_cb(unsigned long addr)
#else
static void morse_bss_stats_timer_cb(struct timer_list *t)
#endif
{
#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
	struct morse_bss_stats_context *bss_stats = (struct morse_bss_stats_context *)addr;
#else
	struct morse_bss_stats_context *bss_stats = TIMER_TO_OBJ(bss_stats, t, timer);
#endif
	struct morse_vif *mors_vif = container_of(bss_stats, struct morse_vif, bss_stats);
	struct morse_ap *ap = mors_vif->ap;
	struct sta_stats_iter_data iter_data;
	struct morse *mors = morse_vif_to_morse(mors_vif);
	u32 monitor_window_ms = bss_stats->config ? bss_stats->config->monitor_window_ms :
				DEFAULT_BSS_STATS_MONITOR_WINDOW_MS;
	size_t evt_data_len;
	struct list_head *pos;
	int ret;

	/* No STAs associated yet */
	if (!ap || !ap->num_stas)
		goto exit;

	iter_data.num_stas_alloc = ap->num_stas;
	iter_data.vif = morse_vif_to_ieee80211_vif(mors_vif);
	evt_data_len = sizeof(struct morse_evt_bss_stats) +
		(iter_data.num_stas_alloc * sizeof(struct morse_sta_entry));

	iter_data.evt_data = kzalloc(evt_data_len, GFP_ATOMIC);
	if (!iter_data.evt_data) {
		MORSE_ERR(mors, "Memory allocation for station stats failed\n");
		goto exit;
	}

	iter_data.next_sta_entry = iter_data.evt_data->data;
	iter_data.evt_data_len = sizeof(struct morse_evt_bss_stats);

	spin_lock_bh(&bss_stats->lock);
	list_for_each(pos, &bss_stats->stas) {
		struct morse_bss_stats_sta *sta_entry =
			container_of(pos, struct morse_bss_stats_sta, list);
		struct morse_sta *msta = container_of(sta_entry, struct morse_sta, bss_stats_sta);

		sta_entry->last_update = jiffies;

		prepare_sta_stats(&iter_data, msta);
	}
	spin_unlock_bh(&bss_stats->lock);

	ret = morse_vendor_send_bss_stats_event(morse_vif_to_ieee80211_vif(mors_vif),
						iter_data.evt_data, iter_data.evt_data_len);
	if (ret)
		MORSE_ERR(mors, "Failed to send station stats event :%d\n", ret);
	kfree(iter_data.evt_data);

exit:
	mod_timer(&bss_stats->timer, jiffies + msecs_to_jiffies(monitor_window_ms));
}

void morse_bss_stats_update_tx(struct ieee80211_vif *vif, struct sk_buff *skb,
				struct ieee80211_sta *sta, struct morse_skb_tx_status *tx_status,
				int tx_attempts)
{
	struct morse_sta *msta;
	struct morse_vif *mors_vif = ieee80211_vif_to_morse_vif((struct ieee80211_vif *)vif);
	struct morse_bss_stats_context *bss_stats = &mors_vif->bss_stats;
	struct morse *mors;
	struct morse_sta_stats *entry;
	struct ieee80211_tx_info *txi;
	struct mmrc_rate tx_rate;
	size_t len;
	u16 tid;
	int ac;
	__le16 fc;
	u64 now_us, iat_us, jitter_us;

	if (!skb)
		return;

	fc = ((struct ieee80211_hdr *)skb->data)->frame_control;
	/* Check for data packets */
	if (!sta || !ieee80211_is_data_qos(fc))
		return;

	msta = (struct morse_sta *)sta->drv_priv;
	mors = morse_vif_to_morse(mors_vif);

	if (!morse_bss_stats_is_enabled(mors_vif) && !morse_sta_debugfs_set(msta))
		return;

	/* Use skb->priority for TID — set by mac80211 before S1G conversion */
	tid = skb->priority & IEEE80211_QOS_CTL_TID_MASK;
	ac = dot11_tid_to_ac(tid);
	if (ac >= IEEE80211_NUM_ACS) {
		MORSE_ERR(mors, "%s: Invalid AC:%d TID:%d\n", __func__, ac, tid);
		MORSE_WARN_ON(FEATURE_ID_DEFAULT, 1);
		return;
	}
	len = skb->len;
	txi = IEEE80211_SKB_CB(skb);

	entry = msta->bss_stats_sta.stats;
	if (!entry)
		return;

	spin_lock_bh(&bss_stats->lock);

	entry->num_tx_bytes[ac] += len;
	entry->num_tx_pkts[ac]++;
	entry->num_tx_retries[ac] += tx_attempts - 1;
	if ((le32_to_cpu(tx_status->flags) & MORSE_TX_STATUS_FLAGS_NO_ACK) &&
	    !(txi->flags & IEEE80211_TX_CTL_NO_ACK))
		entry->num_tx_dropped[ac]++;

	entry->avg_tx_pkt_size = ema_update_u32(entry->avg_tx_pkt_size, len);
	now_us = div_u64(ktime_get_ns(), 1000);
	if (entry->num_tx_pkts[ac] > 1) {
		/* Calculate Inter-Packet Arrival Time (IAT) in microseconds */
		iat_us = now_us - entry->last_tx_timestamp_us;
		jitter_us = (iat_us > entry->last_tx_iat_us) ?
						(iat_us - entry->last_tx_iat_us) :
						(entry->last_tx_iat_us - iat_us);
		entry->avg_tx_jitter_us = ema_update_u32(entry->avg_tx_jitter_us, jitter_us);
		entry->last_tx_iat_us = iat_us;
		entry->avg_tx_iat_us = ema_update_u32(entry->avg_tx_iat_us, iat_us);
	}
	entry->last_tx_timestamp_us = now_us;
#ifdef CONFIG_MORSE_RC
	tx_rate = READ_ONCE(msta->last_tx_rate);
	if (mmrc_rate_is_valid(&tx_rate, msta->rc.tb ? &msta->rc.tb->caps : NULL))
		entry->tx_mcs_hist.h[tx_rate.rate][tx_rate.bw]++;
#endif

	spin_unlock_bh(&bss_stats->lock);
}

void morse_bss_stats_update_rx(struct ieee80211_vif *vif, struct sk_buff *skb,
				 struct ieee80211_sta *sta, struct morse_skb_rx_status *rx_status)
{
	struct morse_sta *msta = (struct morse_sta *)sta->drv_priv;
	struct morse_vif *mors_vif = ieee80211_vif_to_morse_vif(vif);
	struct morse *mors = morse_vif_to_morse(mors_vif);
	struct morse_bss_stats_context *bss_stats = &mors_vif->bss_stats;
	struct morse_sta_stats *entry;
	struct mmrc_rate rx_rate;
	size_t len;
	u16 tid;
	int ac;
	__le16 fc;
	u64 iat_us, jitter_us;

	if (!morse_bss_stats_is_enabled(mors_vif) && !morse_sta_debugfs_set(msta))
		return;

	fc = ((struct ieee80211_hdr *)skb->data)->frame_control;
	if (!ieee80211_is_data_qos(fc) ||
		is_multicast_ether_addr(((struct ieee80211_hdr *)skb->data)->addr1))
		return;

	tid = ieee80211_get_tid((struct ieee80211_hdr *)skb->data);
	ac = dot11_tid_to_ac(tid);
	if (ac >= IEEE80211_NUM_ACS) {
		MORSE_ERR(mors, "%s: Invalid AC:%d TID:%d\n", __func__, ac, tid);
		MORSE_WARN_ON(FEATURE_ID_DEFAULT, 1);
		return;
	}

	len = skb->len;

	entry = msta->bss_stats_sta.stats;
	if (!entry)
		return;

	spin_lock_bh(&bss_stats->lock);

	entry->num_rx_bytes[ac] += len;
	entry->num_rx_pkts[ac]++;
	if (le16_to_cpu(fc) & IEEE80211_FCTL_RETRY)
		entry->num_rx_retries[ac]++;

	entry->avg_rx_pkt_size = ema_update_u32(entry->avg_rx_pkt_size, len);
	if (entry->num_rx_pkts[ac] > 1) {
		iat_us = le64_to_cpu(rx_status->rx_timestamp_us) - entry->last_rx_timestamp_us;
		jitter_us = (iat_us > entry->last_rx_iat_us) ?
				(iat_us - entry->last_rx_iat_us) :
				(entry->last_rx_iat_us - iat_us);
		entry->last_rx_iat_us = iat_us;
		entry->avg_rx_iat_us = ema_update_u32(entry->avg_rx_iat_us, iat_us);
		entry->avg_rx_jitter_us = ema_update_u32(entry->avg_rx_jitter_us, jitter_us);
	}
	entry->last_rx_timestamp_us = le64_to_cpu(rx_status->rx_timestamp_us);
#ifdef CONFIG_MORSE_RC
	rx_rate.rate = morse_ratecode_mcs_index_get(rx_status->morse_ratecode);
	rx_rate.bw = morse_ratecode_bw_index_get(rx_status->morse_ratecode);
	if (mmrc_rate_is_valid(&rx_rate, msta->rc.tb ? &msta->rc.tb->caps : NULL))
		entry->rx_mcs_hist.h[rx_rate.rate][rx_rate.bw]++;
	else
		MORSE_ERR_RATELIMITED(mors, "%s: Invalid Rx bw:%u mcs:%u\n",
				      __func__, rx_rate.bw, rx_rate.rate);
#endif

	spin_unlock_bh(&bss_stats->lock);
}

/**
 * morse_bss_stats_remove_sta() - Remove STA from BSS stats list
 *
 * @vif: pointer to ieee80211_vif
 * @sta: pointer to ieee80211_sta
 */
static void morse_bss_stats_remove_sta(struct ieee80211_vif *vif, struct ieee80211_sta *sta)
{
	struct morse_sta *msta = (struct morse_sta *)sta->drv_priv;
	struct morse_vif *mors_vif = ieee80211_vif_to_morse_vif(vif);
	struct morse_bss_stats_context *bss_stats;

	if (!mors_vif)
		return;

	bss_stats = &mors_vif->bss_stats;
	spin_lock_bh(&bss_stats->lock);
	if (msta->bss_stats_sta.stats) {
		if (morse_bss_stats_has_peer_list(mors_vif))
			list_del_init(&msta->bss_stats_sta.list);
		kfree(msta->bss_stats_sta.stats);
		msta->bss_stats_sta.stats = NULL;
	}
	spin_unlock_bh(&bss_stats->lock);
}

/**
 * morse_bss_stats_add_sta() - Add STA to BSS stats list
 *
 * @vif: pointer to ieee80211_vif
 * @sta: pointer to ieee80211_sta
 *
 * Return: 0 if command was processed successfully, otherwise error code
 */
static int morse_bss_stats_add_sta(struct ieee80211_vif *vif, struct ieee80211_sta *sta)
{
	struct morse_sta *msta = (struct morse_sta *)sta->drv_priv;
	struct morse_vif *mors_vif = ieee80211_vif_to_morse_vif(vif);
	struct morse_bss_stats_context *bss_stats;
	struct morse_sta_stats *stats;
	u64 now;

	if (!mors_vif)
		return -EINVAL;

	stats = kzalloc(sizeof(*stats), GFP_KERNEL);
	if (!stats)
		return -ENOMEM;

	now = ktime_get_ns();
	bss_stats = &mors_vif->bss_stats;

	spin_lock_bh(&bss_stats->lock);

	kfree(msta->bss_stats_sta.stats);
	msta->bss_stats_sta.stats = stats;
	msta->bss_stats_sta.last_update = jiffies;
	stats->last_reset_time = now;
	stats->hist_last_reset_jiffies = jiffies;

	if (morse_bss_stats_has_peer_list(mors_vif))
		list_add(&msta->bss_stats_sta.list, &bss_stats->stas);

	spin_unlock_bh(&bss_stats->lock);

	return 0;
}

void morse_bss_stats_update_sta_state(struct morse *mors,
			      struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			      enum ieee80211_sta_state old_state,
			      enum ieee80211_sta_state new_state)
{
	struct morse_sta *msta = (struct morse_sta *)sta->drv_priv;

	/* Update Morse BSS Stats STA list */
	if (old_state < new_state && new_state == IEEE80211_STA_ASSOC) {
		/* Newly associated, add to BSS stats list */
		morse_bss_stats_add_sta(vif, sta);
	} else if (old_state > new_state &&
		   (old_state == IEEE80211_STA_ASSOC || old_state == IEEE80211_STA_AUTH)) {
		/* Lost or failed association; remove from list */
		morse_bss_stats_remove_sta(vif, sta);
	} else if (old_state < new_state &&
		   old_state == IEEE80211_STA_NONE &&
		   msta->bss_stats_sta.list.prev) {
		/* Special case for driver warning issue causing a sta to be left on the list */
		MORSE_INFO(mors, "Remove stale sta from BSS stats list\n");
		morse_bss_stats_remove_sta(vif, sta);
	}
}

/**
 * @brief Checks if bss stats can be enbaled based on the satisfying conditions.
 *
 * @mors_vif:	Morse VIF.
 * @bss_stats:	BSS stats struct.
 *
 * @return 0 on success, else error code
 */
static bool morse_bss_stats_can_be_enabled(struct morse_vif *mors_vif)
{
	struct morse_raw *raw = &mors_vif->ap->raw;

	/* List of conditions at which bss stats can be enabled. */
	return (raw && !morse_raw_has_static_config(raw));
}

/**
 * @brief Removes all the stations from the BSS stats list.
 *
 * @mors_vif:	Morse VIF.
 * @bss_stats:	BSS stats struct.
 *
 * @return 0 on success, else error code
 */
static int morse_bss_stats_remove_all(struct morse_vif *mors_vif,
				struct morse_bss_stats_context *bss_stats)
{
	struct morse_bss_stats_sta *bs_sta, *temp;
	struct morse_sta *msta;

	list_for_each_entry_safe(bs_sta, temp, &bss_stats->stas, list) {
		msta = container_of(bs_sta, struct morse_sta, bss_stats_sta);
		morse_bss_stats_remove_sta(morse_vif_to_ieee80211_vif(mors_vif),
				morse_sta_to_ieee80211_sta(msta));
	}

	return 0;
}

void morse_bss_stats_reconfig(struct morse *mors, struct morse_vif *mors_vif,
			      const struct morse_persistent_vif_configs *mors_vif_conf)
{
	struct morse_bss_stats_context *bss_stats;
	struct morse_bss_stats_config *bss_stats_conf = NULL;

	lockdep_assert_held(&mors->persistent_vif_config.lock);

	if (!mors_vif_conf || !mors_vif->ap)
		return;

	bss_stats = &mors_vif->bss_stats;
	bss_stats_conf = (struct morse_bss_stats_config *)&mors_vif_conf->bss_stats_conf;

	if (!bss_stats_conf)
		return;

	bss_stats->config = bss_stats_conf;
	bss_stats->config->paused = bss_stats_conf->enabled;
	morse_bss_stats_resume(mors_vif);
}

int morse_bss_stats_pause(struct morse_vif *mors_vif)
{
	struct morse_bss_stats_context *bss_stats;
	struct morse_bss_stats_config *bss_stats_conf;
	struct morse *mors;

	if (!mors_vif || !mors_vif->ap)
		return -ENOTSUPP;

	mors = morse_vif_to_morse(mors_vif);
	bss_stats = &mors_vif->bss_stats;
	bss_stats_conf = bss_stats->config;

	if (!bss_stats_conf)
		return -EINVAL;

	if (!bss_stats_conf->enabled || bss_stats_conf->paused) {
		MORSE_DBG(mors, "%s: BSS stats not enabled or already paused %d, %d\n",
				__func__, bss_stats_conf->enabled, bss_stats_conf->paused);
		return -EINVAL;
	}

	/* disable and stop the stats timer */
	bss_stats_conf->paused = true;
	DEL_TIMER_SYNC(&bss_stats->timer);

	return 0;
}

int morse_bss_stats_resume(struct morse_vif *mors_vif)
{
	struct morse_bss_stats_context *bss_stats;
	struct morse_bss_stats_config *bss_stats_conf;
	struct morse *mors;

	if (!mors_vif || !mors_vif->ap)
		return -ENOTSUPP;

	mors = morse_vif_to_morse(mors_vif);
	bss_stats = &mors_vif->bss_stats;
	bss_stats_conf = bss_stats->config;

	if (!bss_stats_conf || !bss_stats_conf->enabled)
		return -EINVAL;

	if (!bss_stats_conf->paused) {
		MORSE_DBG(mors, "%s: BSS Stats already resumed\n", __func__);
		return -EINVAL;
	}

	if (!bss_stats_conf->monitor_window_ms) {
		MORSE_ERR(mors, "%s: Resume failed. Monitor window is not configured\n", __func__);
		return -EINVAL;
	}
	/* enable and restart the stats timer */
	bss_stats_conf->paused = false;
	mod_timer(&bss_stats->timer,
			jiffies + msecs_to_jiffies(bss_stats_conf->monitor_window_ms));

	return 0;
}

int morse_cmd_process_bss_stats_conf(struct morse *mors, struct morse_vif *mors_vif,
			struct morse_cmd_req_config_bss_stats *config)
{
	int ret = 0;
	struct morse_bss_stats_config *bss_stats_conf;
	struct morse_persistent_vif_configs *mors_vif_conf;
	struct ieee80211_vif *vif = morse_vif_to_ieee80211_vif(mors_vif);
	struct morse_bss_stats_context *bss_stats = &mors_vif->bss_stats;

	mutex_lock(&mors->persistent_vif_config.lock);

	mors_vif_conf = morse_get_vif_conf_from_addr(mors, vif->addr);
	if (!mors_vif_conf) {
		ret = -ENXIO;
		goto exit;
	}

	bss_stats_conf = &mors_vif_conf->bss_stats_conf;

	if (le32_to_cpu(config->monitor_window_ms) < MIN_BSS_STATS_MONITOR_WINDOW_MS ||
		le32_to_cpu(config->monitor_window_ms) > MAX_BSS_STATS_MONITOR_WINDOW_MS) {
		ret = -EINVAL;
		goto exit;
	}

	bss_stats_conf->monitor_window_ms = config->enable ?
			le32_to_cpu(config->monitor_window_ms) : 0;

	if (!morse_bss_stats_can_be_enabled(mors_vif))
		goto exit;

	bss_stats_conf->enabled = config->enable;
	bss_stats_conf->paused = !config->enable;

	if (config->enable)
		mod_timer(&bss_stats->timer,
			jiffies + msecs_to_jiffies(bss_stats_conf->monitor_window_ms));
	else
		DEL_TIMER_SYNC(&bss_stats->timer);

	bss_stats->config = bss_stats_conf;

exit:
	mutex_unlock(&mors->persistent_vif_config.lock);
	return ret;
}

bool morse_bss_stats_is_enabled(struct morse_vif *mors_vif)
{
	return mors_vif && mors_vif->bss_stats.config &&
		mors_vif->bss_stats.config->enabled;
}

int morse_bss_stats_init(struct morse_vif *mors_vif)
{
	struct morse_bss_stats_context *bss_stats;
	struct morse *mors;

	if (!mors_vif)
		return -EINVAL;

	mors = morse_vif_to_morse(mors_vif);
	bss_stats = &mors_vif->bss_stats;

	memset(bss_stats, 0, sizeof(*bss_stats));

	spin_lock_init(&bss_stats->lock);
	INIT_LIST_HEAD(&bss_stats->stas);
	bss_stats->config = NULL;
	bss_stats->mors = mors;
	bss_stats->mors_vif = mors_vif;

	if (morse_vif_to_ieee80211_vif(mors_vif)->type == NL80211_IFTYPE_AP) {
#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
		init_timer(&bss_stats->timer);
		bss_stats->timer.data = (unsigned long)bss_stats;
		bss_stats->timer.function = morse_bss_stats_timer_cb;
		add_timer(&bss_stats->timer);
#else
		timer_setup(&bss_stats->timer, morse_bss_stats_timer_cb, 0);
#endif
	}

	return 0;
}

void morse_bss_stats_deinit(struct morse_vif *mors_vif)
{
	struct morse_bss_stats_context *bss_stats;

	if (!mors_vif)
		return;

	bss_stats = &mors_vif->bss_stats;
	if (morse_vif_to_ieee80211_vif(mors_vif)->type == NL80211_IFTYPE_AP)
		DEL_TIMER_SYNC(&bss_stats->timer);
	morse_bss_stats_remove_all(mors_vif, bss_stats);
}
