/*
 * Copyright 2017-2023 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */

#include <linux/types.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/ktime.h>
#include <linux/skbuff.h>
#include <linux/jiffies.h>

#include "morse.h"
#include "debug.h"
#include "skbq.h"
#include "fno.h"
#include "mac.h"
#include "command.h"
#include "skb_header.h"
#include "ipmon.h"
#include "wiphy.h"
#include "bus.h"
#include "trace.h"

static u32 tx_queued_lifetime_ms __read_mostly = (1000);
module_param(tx_queued_lifetime_ms, uint, 0644);
MODULE_PARM_DESC(tx_queued_lifetime_ms,
		 "Maximum lifetime (ms) for queued Tx packets before dropping");

static u32 tx_status_lifetime_ms __read_mostly = (15 * 1000);
module_param(tx_status_lifetime_ms, uint, 0644);
MODULE_PARM_DESC(tx_status_lifetime_ms,
		 "Maximum lifetime (ms) for pending Tx packets before considered dropped");

u32 morse_skbq_tx_status_lifetime_ms(void)
{
	return tx_status_lifetime_ms;
}

#define MORSE_SKB_DBG(_m, _f, _a...)		morse_dbg(FEATURE_ID_SKB, _m, _f, ##_a)
#define MORSE_SKB_INFO(_m, _f, _a...)		morse_info(FEATURE_ID_SKB, _m, _f, ##_a)
#define MORSE_SKB_WARN(_m, _f, _a...)		morse_warn(FEATURE_ID_SKB, _m, _f, ##_a)
#define MORSE_SKB_ERR(_m, _f, _a...)		morse_err(FEATURE_ID_SKB, _m, _f, ##_a)
#define MORSE_SKB_ERR_RATELIMITED(_m, _f, _a...) \
	morse_err_ratelimited(FEATURE_ID_SKB, _m, _f, ##_a)

/**
 * Private driver data stored in skb control buffer
 */
struct morse_tx_status_drv_data {
	/**
	 * Time (in jiffies) when this packet has spent too long in the pending queue
	 * waiting for a Tx status notification from the firmware and should be considered as lost.
	 * Valid only after the packet has been handed to the chip and is awaiting tx_status.
	 */
	unsigned long tx_status_expiry;
};

/**
 * Private driver data stored in ieee80211_tx_info::driver_data
 */
struct morse_tx_drv_data {
	/* Tracks whether the SKB originated from mac80211. */
	bool mac80211_owned;
};

static inline struct morse_tx_status_drv_data *__get_tx_status_driver_data(struct sk_buff *skb);
static inline struct morse_tx_drv_data *__get_tx_driver_data(struct sk_buff *skb);
static bool morse_skb_is_mac80211_owned(struct sk_buff *skb, enum morse_skb_channel channel);
static bool morse_tx_channel_reports_to_mac80211(enum morse_skb_channel channel);

static void morse_skbq_tx_finish(struct morse_skbq *mq, struct sk_buff *skb,
				 struct morse_skb_tx_status *tx_sts);

static struct sk_buff *__skbq_get_pending_by_id(struct morse *mors,
						struct morse_skbq *mq,
						u32 pkt_id);

#ifndef CONFIG_MORSE_RC
/**
 * translate morse_skb_tx_status to mac80211 tx status control values
 */
static void
morse_skb_tx_status_to_tx_control(struct morse *mors, struct sk_buff *skb,
				  struct morse_skb_tx_status *tx_sts, struct ieee80211_tx_info *txi)
{
	struct ieee80211_sta *sta;
	struct ieee80211_vif *vif;
	struct morse_sta *msta = NULL;
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct ieee80211_tx_rate *r = &txi->status.rates[0];
	int i, count = min_t(int, MORSE_SKB_MAX_RATES, IEEE80211_TX_MAX_RATES);
	/* There will always be at least one rate tried. */
	unsigned int last_i = 0;

	/* Must be held while finding and dereferencing sta */
	rcu_read_lock();
	vif = txi->control.vif ? txi->control.vif : morse_get_vif_from_tx_status(mors, tx_sts);
	sta = ieee80211_find_sta(vif, hdr->addr1);
	if (sta)
		msta = (struct morse_sta *)sta->drv_priv;

	ieee80211_tx_info_clear_status(txi);
	if (!(tx_sts->flags & MORSE_TX_STATUS_FLAGS_NO_ACK))
		if (!(txi->flags & IEEE80211_TX_CTL_NO_ACK))
			txi->flags |= IEEE80211_TX_STAT_ACK;

	if (tx_sts->flags & MORSE_TX_STATUS_FLAGS_PS_FILTERED) {
		mors->debug.page_stats.tx_ps_filtered++;
		txi->flags |= IEEE80211_TX_STAT_TX_FILTERED;

		MORSE_SKB_DBG(mors, "from_chip ps filtered [sn:%d]%s\n",
			      IEEE80211_SEQ_TO_SN(hdr->seq_ctrl),
			      !!(txi->flags & IEEE80211_TX_INTFL_RETRIED) ?
				" mac80211 will drop" : "");

		/* Clear TX CTL AMPDU flag so that this frame gets rescheduled in
		 * ieee80211_handle_filtered_frame(). This flag will get set
		 * again by mac80211's tx path on rescheduling.
		 */
		txi->flags &= ~IEEE80211_TX_CTL_AMPDU;
		if (msta && !msta->tx_ps_filter_en) {
			MORSE_SKB_DBG(mors, "TX ps filter set sta[%pM],[sn:%d]\n",
				      msta->addr, IEEE80211_SEQ_TO_SN(hdr->seq_ctrl));
			msta->tx_ps_filter_en = true;
		}
	}

	/* Inform mac80211 that the SP (elicited by a PS-Poll or u-APSD) is over */
	if (sta && (txi->flags & IEEE80211_TX_STATUS_EOSP)) {
		txi->flags &= ~IEEE80211_TX_STATUS_EOSP;
		ieee80211_sta_eosp(sta);
	}

	rcu_read_unlock();

	for (i = 0; i < count; i++) {
		if (tx_sts->rates[i].count > 0) {
			u8 mcs_index =
			    morse_ratecode_mcs_index_get(tx_sts->rates[i].morse_ratecode);

			last_i = i;
			r[i].count = tx_sts->rates[i].count;

			/* Update MCS0/10 failure stats. */
			if (mcs_index == 0)
				mors->debug.mcs_stats_tbl.mcs0.tx_fail += tx_sts->rates[i].count;
			if (mcs_index == 10)
				mors->debug.mcs_stats_tbl.mcs10.tx_fail += tx_sts->rates[i].count;
		} else {
			r[i].idx = -1;
		}
	}

	/* Check if the last attempt was successful and if it was MCS0/10. */
	if (tx_sts->rates[last_i].count > 0) {
		u8 mcs_index = morse_ratecode_mcs_index_get(tx_sts->rates[i].morse_ratecode);

		if (mcs_index == 0) {
			mors->debug.mcs_stats_tbl.mcs0.tx_success++;
			mors->debug.mcs_stats_tbl.mcs0.tx_fail--;
		} else if (mcs_index == 10) {
			mors->debug.mcs_stats_tbl.mcs10.tx_success++;
			mors->debug.mcs_stats_tbl.mcs10.tx_fail--;
		}
	}
}
#endif /* CONFIG_MORSE_RC */

static inline u32 __morse_skbq_space(const struct morse_skbq *mq)
{
	return MORSE_SKBQ_SIZE - mq->bytes;
}

static bool morse_tx_channel_reports_to_mac80211(enum morse_skb_channel channel)
{
	return (channel == MORSE_SKB_CHAN_DATA ||
		channel == MORSE_SKB_CHAN_MGMT ||
		channel == MORSE_SKB_CHAN_BEACON);
}

/**
 * morse_tx_complete_or_free() - Report Tx status or drop the SKB
 * @mors: Morse device
 * @skb: SKB to complete or free
 * @channel: MORSE_SKB_CHAN_* channel for this SKB
 * @strip_hdr: true if the Morse header must be removed before reporting
 */
static void morse_tx_complete_or_free(struct morse *mors, struct sk_buff *skb,
				      enum morse_skb_channel channel, bool strip_hdr)
{
	/* fullmac or driver owned skb, don't pass to mac80211 */
	if (is_fullmac_mode() || !morse_skb_is_mac80211_owned(skb, channel)) {
		dev_kfree_skb_any(skb);
		return;
	}

	/* If we had prepended a Morse header, remove before returning to mac80211 */
	if (strip_hdr)
		morse_skb_remove_hdr_after_sent_to_chip(skb);

	ieee80211_free_txskb(mors->hw, skb);
}

static void __morse_skbq_update_group(struct morse_skbq *mq,
				      struct sk_buff_head *queue,
				      struct sk_buff *skb,
				      bool is_put)
{
	int count = 0;
	int bytes = 0;

	if (!mq || !mq->group)
		return;

	if (queue == &mq->skbq) {
		if (is_put) {
			count = atomic_inc_return(&mq->group->queued);
			bytes = atomic_add_return(skb->len, &mq->group->bytes);
		} else {
			count = atomic_dec_return(&mq->group->queued);
			bytes = atomic_sub_return(skb->len, &mq->group->bytes);
		}
	} else if (queue == &mq->pending) {
		if (is_put)
			count = atomic_inc_return(&mq->group->waiting_on_report);
		else
			count = atomic_dec_return(&mq->group->waiting_on_report);
	} else {
		/* This queue does not belong to mq */
		MORSE_WARN_ON_ONCE(FEATURE_ID_SKB, 1);
	}

	MORSE_WARN_ON_ONCE(FEATURE_ID_SKB, count < 0);
	MORSE_WARN_ON_ONCE(FEATURE_ID_SKB, bytes < 0);
}

/**
 * morse_flush_txskb() - Flush a Tx SKB from a morse queue
 * @mors: Morse device
 * @skb: SKB to flush
 */
static void morse_flush_txskb(struct morse *mors, struct sk_buff *skb)
{
	const struct morse_buff_skb_header *hdr = (struct morse_buff_skb_header *)skb->data;

	morse_tx_complete_or_free(mors, skb, hdr->channel, true);
}

/*
 * Remove an SKB from a morse queue.
 * This function MUST be used to remove SKBs from a morse queue.
 */
static void __morse_skbq_unlink(struct morse_skbq *mq, struct sk_buff_head *queue,
				struct sk_buff *skb)
{
	/* Keep track of the size of the Tx queue, but not the pending queue */
	if (queue == &mq->skbq) {
		MORSE_WARN_ON(FEATURE_ID_SKB, skb->len > mq->bytes);
		mq->bytes -= min(skb->len, mq->bytes);
	}

	__skb_unlink(skb, queue);
	__morse_skbq_update_group(mq, queue, skb, false);
}

/*
 * Put an SKB onto a morse skb or pending queue.
 * This function MUST be used to put SKBs on a morse queue.
 */
static int __morse_skbq_put(struct morse_skbq *mq, struct sk_buff_head *queue,
			    struct sk_buff *skb, bool queue_at_head, struct sk_buff *queue_before)
{
	/* Limit the size of the Tx queue, but not the pending queue */
	if (queue == &mq->skbq) {
		if (skb->len > __morse_skbq_space(mq)) {
			MORSE_SKB_INFO(mq->mors, "Morse SKBQ out of memory %d:%d:%d\n",
				       skb->len, __morse_skbq_space(mq), mq->bytes);
			return -ENOMEM;
		}
		mq->bytes += skb->len;
	}

	if (queue_before)
		__skb_queue_before(queue, queue_before, skb);
	else if (queue_at_head)
		__skb_queue_head(queue, skb);
	else
		__skb_queue_tail(queue, skb);

	__morse_skbq_update_group(mq, queue, skb, true);
	return 0;
}

static __le32 __morse_skbq_set_pkt_id(struct morse_skbq *mq, struct sk_buff *skb)
{
	struct morse_buff_skb_header *hdr = (struct morse_buff_skb_header *)skb->data;

	hdr->u.tx_info.pkt_id = cpu_to_le32(mq->pkt_seq++);

	return hdr->u.tx_info.pkt_id;
}

static struct morse_skbq *__morse_skbq_match_tx_status_to_skbq(struct morse *mors,
						       const struct morse_skb_tx_status *tx_sts)
{
	struct morse_skbq *mq = NULL;

	/* Commands complete via a response, never a TX status */
	if (tx_sts->channel != MORSE_SKB_CHAN_COMMAND)
		mq = morse_chip_if_tx_q(mors, tx_sts->channel, dot11_tid_to_ac(tx_sts->tid));

	if (!mq && mors->chip_if)
		MORSE_SKB_ERR(mors, "unexpected channel on reported tx status [%d]\n",
			      tx_sts->channel);

	return mq;
}

static void morse_skbq_tx_finish_fullmac(struct morse_skbq *mq, struct sk_buff *skb,
					  struct morse_skb_tx_status *tx_sts)
{
	struct morse *mors = mq->mors;
	struct morse_vif *mors_vif = morse_wiphy_get_sta_vif(mors);
	struct wireless_dev *wdev = &mors_vif->wdev;
	u32 cookie = le32_to_cpu(tx_sts->pkt_id);
	bool acked = !(le32_to_cpu(tx_sts->flags) & MORSE_TX_STATUS_FLAGS_NO_ACK);

	switch (tx_sts->channel) {
	case MORSE_SKB_CHAN_MGMT:
		cfg80211_mgmt_tx_status(wdev, cookie, skb->data, skb->len, acked, GFP_ATOMIC);
		break;
	case MORSE_SKB_CHAN_WIPHY:
		/* No extra handling required. */
		break;
	default:
		MORSE_WARN_ON_ONCE(FEATURE_ID_DEFAULT, 1);
	}

	morse_mac_skb_free(mors, skb);
}

static void insert_pending_skb_to_skbq(struct morse_skbq *mq,
				       struct sk_buff *skb, __le32 insertion_id)
{
	int ret;
	struct sk_buff *pfirst, *pnext;
	struct sk_buff *queue_before = NULL;
	struct morse_buff_skb_header *mhdr;
	struct sk_buff *tail = skb_peek_tail(&mq->skbq);

	/* Remove it from the pending list */
	__morse_skbq_unlink(mq, &mq->pending, skb);

	if (!tail)
		goto put; /* List is empty */

	/* Check if it should just be inserted on to the end */
	mhdr = (struct morse_buff_skb_header *)tail->data;
	MORSE_WARN_ON(FEATURE_ID_SKB, insertion_id == mhdr->u.tx_info.pkt_id);
	if (le32_to_cpu(insertion_id) >= le32_to_cpu(mhdr->u.tx_info.pkt_id))
		goto put;

	/* Otherwise, re-insert to correct spot in skbq */
	skb_queue_walk_safe(&mq->skbq, pfirst, pnext) {
		mhdr = (struct morse_buff_skb_header *)pfirst->data;

		MORSE_WARN_ON(FEATURE_ID_SKB, insertion_id == mhdr->u.tx_info.pkt_id);
		if (le32_to_cpu(insertion_id) <= le32_to_cpu(mhdr->u.tx_info.pkt_id)) {
			queue_before = pfirst;
			goto put;
		}
	}

	/* Shouldn't get to here */
	MORSE_WARN_ON_ONCE(FEATURE_ID_DEFAULT, 1);
	goto drop;

put:
	ret = __morse_skbq_put(mq, &mq->skbq, skb, false, queue_before);
	if (ret == 0)
		return;

drop:
	/* The SKB is on no list now. Report it as dropped so it is not lost. */
	morse_flush_txskb(mq->mors, skb);
	mq->mors->debug.page_stats.tx_status_dropped++;
}

static void morse_skbq_sta_eosp(struct morse *mors, struct sk_buff *skb)
{
	struct ieee80211_vif *vif;
	struct ieee80211_tx_info *txi = IEEE80211_SKB_CB(skb);
	struct morse_buff_skb_header *hdr = (struct morse_buff_skb_header *)skb->data;

	vif = (txi->control.vif) ? txi->control.vif :
	    morse_get_vif_from_vif_id(mors, MORSE_TX_CONF_FLAGS_VIF_ID_GET
				      (le32_to_cpu(hdr->u.tx_info.flags)));
	morse_skb_remove_hdr_after_sent_to_chip(skb);

	/* If this frame is the last frame in a PS-Poll or u-APSD SP,
	 * then mac80211 must be informed that the SP is now over.
	 */
	if (txi->flags & IEEE80211_TX_STATUS_EOSP) {
		struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
		struct ieee80211_sta *sta;

		if (vif) {
			/* Must be held while finding and dereferencing sta */
			rcu_read_lock();
			sta = ieee80211_find_sta(vif, hdr->addr1);
			if (sta)
				ieee80211_sta_eosp(sta);
			rcu_read_unlock();
		}
	}
}

static void __skbq_drop_pending_skb(struct morse_skbq *mq, struct sk_buff *skb)
{
	struct morse_buff_skb_header *hdr = (struct morse_buff_skb_header *)skb->data;

	trace_skbq_drop_pending_skb(hdr->channel, le32_to_cpu(hdr->u.tx_info.pkt_id));
	__morse_skbq_unlink(mq, &mq->pending, skb);

	if (is_fullmac_mode()) {
		struct morse_vif *mors_vif = morse_wiphy_get_sta_vif(mq->mors);
		struct wireless_dev *wdev = &mors_vif->wdev;

		if (hdr->channel == MORSE_SKB_CHAN_MGMT) {
			u32 cookie = le32_to_cpu(hdr->u.tx_info.pkt_id);

			cfg80211_mgmt_tx_status(wdev, cookie, skb->data, skb->len,
						false, GFP_KERNEL);
		}
		dev_kfree_skb_any(skb);
	} else {
		morse_skbq_sta_eosp(mq->mors, skb);
		/* Morse SKB header is already removed */
		morse_tx_complete_or_free(mq->mors, skb, hdr->channel, false);
	}
	mq->mors->debug.page_stats.tx_status_dropped++;
}

static bool tx_skb_is_ps_filtered(struct morse_skbq *mq, struct sk_buff *skb,
				  struct morse_skb_tx_status *tx_sts)
{
	struct ieee80211_vif *vif = NULL;
	bool supports_ps_filter;

	MORSE_WARN_ON_ONCE(FEATURE_ID_DEFAULT,
			   !(le32_to_cpu(tx_sts->flags) & MORSE_TX_STATUS_FLAGS_PS_FILTERED));

	if (is_fullmac_mode()) {
		supports_ps_filter = morse_wiphy_get_sta_vif(mq->mors)->supports_ps_filter;
	} else if (is_fno_mode()) {
		/* FNO has no mac80211 vif of its own, but the chip is always in STA role,
		 * which always supports PS filtering.
		 */
		supports_ps_filter = true;
	} else {
		struct ieee80211_tx_info *txi = IEEE80211_SKB_CB(skb);
		struct morse_vif *mors_vif;

		vif = txi->control.vif ?
		    txi->control.vif : morse_get_vif_from_tx_status(mq->mors, tx_sts);
		mors_vif = ieee80211_vif_to_morse_vif(vif);
		supports_ps_filter = mors_vif->supports_ps_filter;
	}

	if (!supports_ps_filter) {
		/* Do not rebuffer invalid pages, or on VIFs that do not support
		 * PS filtering.
		 */
		__skbq_drop_pending_skb(mq, skb);
		return true;
	}

	/* mac80211 handles per-station re-buffering in AP mode */
	if (vif && vif->type != NL80211_IFTYPE_STATION)
		return false;

	MORSE_WARN_ON_ONCE(FEATURE_ID_DEFAULT, tx_sts->channel != MORSE_SKB_CHAN_DATA);

	/* In STA mode, the driver re-buffers internally as mac80211 does not
	 * support this.
	 */
	insert_pending_skb_to_skbq(mq, skb, tx_sts->pkt_id);
	return true;
}

static void morse_skbq_tx_status_process(struct morse *mors, struct sk_buff *skb)
{
	int i;
	struct morse_skb_tx_status *tx_sts = (struct morse_skb_tx_status *)skb->data;
	int count = skb->len / sizeof(*tx_sts);

	for (i = 0; i < count; tx_sts++, i++) {
		struct sk_buff *tx_skb;
		struct morse_skbq *mq = __morse_skbq_match_tx_status_to_skbq(mors, tx_sts);
		bool is_ps_filtered = (le32_to_cpu(tx_sts->flags) &
								MORSE_TX_STATUS_FLAGS_PS_FILTERED);

		if (!mq) {
			MORSE_SKB_DBG(mors, "No pending skbq match found [pktid:%d chan:%d]\n",
				      tx_sts->pkt_id, tx_sts->channel);
			trace_skbq_tx_status_unknown_channel(tx_sts->channel,
							     le32_to_cpu(tx_sts->pkt_id));
			continue;
		}

		spin_lock_bh(&mq->lock);
		tx_skb = __skbq_get_pending_by_id(mors, mq, le32_to_cpu(tx_sts->pkt_id));
		if (!tx_skb) {
			MORSE_SKB_DBG(mors, "No pending pkt match found [pktid:%d chan:%d]\n",
				      tx_sts->pkt_id, tx_sts->channel);
			spin_unlock_bh(&mq->lock);
			continue;
		}

		if (le32_to_cpu(tx_sts->flags) & MORSE_TX_STATUS_PAGE_INVALID) {
			/* Drop invalid SKBs */
			mors->debug.page_stats.tx_status_page_invalid++;
			__skbq_drop_pending_skb(mq, tx_skb);
			spin_unlock_bh(&mq->lock);
			continue;
		}

		if (le32_to_cpu(tx_sts->flags) & MORSE_TX_STATUS_DUTY_CYCLE_CANT_SEND) {
			/* Drop SKBs that can't be sent due to duty cycle restrictions  */
			mors->debug.page_stats.tx_status_duty_cycle_cant_send++;
			__skbq_drop_pending_skb(mq, tx_skb);
			spin_unlock_bh(&mq->lock);
			continue;
		}

		if (is_ps_filtered && tx_skb_is_ps_filtered(mq, tx_skb, tx_sts)) {
			/* Has been consumed by tx_skb_is_ps_filtered */
			spin_unlock_bh(&mq->lock);
			continue;
		}

		morse_skb_remove_hdr_after_sent_to_chip(tx_skb);

		/* Unlock before mac80211/cfg80211 callbacks as these may re-enter the TX path */
		__morse_skbq_unlink(mq, &mq->pending, tx_skb);
		spin_unlock_bh(&mq->lock);
		if (is_fullmac_mode())
			morse_skbq_tx_finish_fullmac(mq, tx_skb, tx_sts);
		else if (is_fno_mode())
			/*In FNO it's MORSE_SKB_CHAN_WIPHY, so we can just drop it here.*/
			morse_mac_skb_free(mq->mors, tx_skb);
		else
			morse_skbq_tx_finish(mq, tx_skb, tx_sts);
	}
}

static void morse_skbq_deq_all(struct morse_skbq *mq, struct sk_buff_head *skbq)
{
	struct sk_buff *pfirst, *pnext;

	spin_lock_bh(&mq->lock);
	skb_queue_walk_safe(&mq->skbq, pfirst, pnext) {
		__morse_skbq_unlink(mq, &mq->skbq, pfirst);
		__skb_queue_tail(skbq, pfirst);
	}
	spin_unlock_bh(&mq->lock);
}

static bool morse_skbq_nonempty(struct morse_skbq *mq)
{
	bool has_items;

	spin_lock_bh(&mq->lock);
	has_items = !skb_queue_empty(&mq->skbq);
	spin_unlock_bh(&mq->lock);

	return has_items;
}

static void morse_skbq_dispatch_work(struct work_struct *dispatch_work)
{
	struct morse_skbq *mq = container_of(dispatch_work, struct morse_skbq,
					     dispatch_work);
	struct morse *mors = mq->mors;
	struct morse_buff_skb_header *hdr;
	struct sk_buff_head skbq;
	struct sk_buff *pfirst, *pnext;
	bool tx_sts_seen __maybe_unused = false;
	u8 channel;

	__skb_queue_head_init(&skbq);

	morse_skbq_deq_all(mq, &skbq);

	skb_queue_walk_safe(&skbq, pfirst, pnext) {
		__skb_unlink(pfirst, &skbq);
		/* Header endianness has already be adjusted */
		hdr = (struct morse_buff_skb_header *)pfirst->data;
		channel = hdr->channel;
		/* Remove morse header and padding */
		__skb_pull(pfirst, sizeof(*hdr) + hdr->offset);

		switch (channel) {
		case MORSE_SKB_CHAN_COMMAND:
			/* Commands/Events */
			morse_cmd_resp_process(mors, pfirst);
			break;
		case MORSE_SKB_CHAN_TX_STATUS:
			tx_sts_seen = true;
			morse_skbq_tx_status_process(mors, pfirst);
			fallthrough;
		case MORSE_SKB_CHAN_LOOPBACK:
			dev_kfree_skb_any(pfirst);
			break;
		case MORSE_SKB_CHAN_WIPHY:
			if (is_fno_mode()) {
				morse_fno_data_rx(mors, pfirst);
				break;
			}
			morse_wiphy_rx(mors, pfirst);
			break;
		case MORSE_SKB_CHAN_MMAGIC:
			morse_fno_mmagic_rx(mors, pfirst);
			break;
		case MORSE_SKB_CHAN_MGMT:
			if (is_fullmac_mode()) {
				morse_wiphy_rx_mgmt(mors, pfirst, &hdr->u.rx_status);
				break;
			}
			fallthrough;
		default:
			morse_mac_skb_recv(mors, pfirst, &hdr->u.rx_status);
			break;
		}

		trace_rx_processed(channel);
	}

#ifdef MORSE_AQL_SUPPORTED
	if (tx_sts_seen)
		morse_chip_if_may_wake_tx_queues(mors);
#endif

	/* Check if more RX was queued since the initial dequeue and processing of mq */
	if (morse_skbq_nonempty(mq))
		queue_work(mors->net_wq, &mq->dispatch_work);
}

void morse_skb_remove_hdr_after_sent_to_chip(struct sk_buff *skb)
{
	skb_pull(skb, sizeof(struct morse_buff_skb_header) +
		((struct morse_buff_skb_header *)skb->data)->offset);
}

int morse_skbq_put(struct morse_skbq *mq, struct sk_buff *skb)
{
	int ret;

	spin_lock_bh(&mq->lock);
	ret = __morse_skbq_put(mq, &mq->skbq, skb, false, NULL);
	spin_unlock_bh(&mq->lock);
	return ret;
}

/**
 * Set an expiry time for selected Tx frames
 */
static void set_queued_tx_skb_expiry(struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct ieee80211_tx_info *txi = IEEE80211_SKB_CB(skb);

	if (ieee80211_is_probe_req(hdr->frame_control) ||
	    ieee80211_is_probe_resp(hdr->frame_control) ||
	    ieee80211_is_auth(hdr->frame_control)) {
		/* This field is used for other purposes in mac80211 but cannot be referenced
		 * again, so it is safe to repurpose.
		 */
		txi->control.enqueue_time = (u32)jiffies;
	} else {
		txi->control.enqueue_time = 0;
	}
}

/**
 * Has the packet spent too long waiting to be sent?
 */
static bool has_queued_tx_skb_expired(struct sk_buff *skb)
{
	struct ieee80211_tx_info *txi = IEEE80211_SKB_CB(skb);

	if (txi->control.enqueue_time > 0) {
		u32 expiry_time =
			txi->control.enqueue_time + msecs_to_jiffies(tx_queued_lifetime_ms);

		return (s32)((u32)jiffies - expiry_time) > 0;
	}

	return false;
}

/*
 * Drop selected frames (those with an expiry time set) that could not be sent within a reasonable
 * timeframe due to congestion. These would only be rejected or ignored by the peer, so are
 * only contributing to the problem.
 */
void morse_skbq_purge_aged(struct morse *mors, struct morse_skbq *mq)
{
	int dropped = 0;
	struct sk_buff *pfirst;
	struct sk_buff *pnext;

	spin_lock_bh(&mq->lock);

	skb_queue_walk_safe(&mq->skbq, pfirst, pnext) {
		if (!has_queued_tx_skb_expired(pfirst))
			break;
		__morse_skbq_unlink(mq, &mq->skbq, pfirst);
		morse_flush_txskb(mq->mors, pfirst);
		dropped++;
	}

	spin_unlock_bh(&mq->lock);

	mors->debug.page_stats.tx_aged_out += dropped;
}

void morse_skbq_purge_unqueued(struct morse *mors, struct sk_buff_head *skbq)
{
	struct sk_buff *skb;

	while ((skb = __skb_dequeue(skbq)))
		morse_flush_txskb(mors, skb);
}

int morse_skbq_purge(struct morse_skbq *mq, struct sk_buff_head *skbq)
{
	struct sk_buff *skb;
	int cnt = 0;

	if (mq) {
		spin_lock_bh(&mq->lock);
		while ((skb = skb_peek(skbq))) {
			__morse_skbq_unlink(mq, skbq, skb);
			morse_flush_txskb(mq->mors, skb);
			cnt++;
		}
		spin_unlock_bh(&mq->lock);
	} else {
		while ((skb = __skb_dequeue(skbq))) {
			dev_kfree_skb_any(skb);
			cnt++;
		}
	}

	return cnt;
}

int morse_skbq_enq(struct morse_skbq *mq, struct sk_buff_head *skbq)
{
	int size, count = 0;
	struct sk_buff *pfirst, *pnext;

	spin_lock_bh(&mq->lock);
	size = __morse_skbq_space(mq);
	skb_queue_walk_safe(skbq, pfirst, pnext) {
		if (pfirst->len > size)
			break;
		__skb_unlink(pfirst, skbq);
		__morse_skbq_put(mq, &mq->skbq, pfirst, false, NULL);
		count += pfirst->len;
		size -= pfirst->len;
	}
	spin_unlock_bh(&mq->lock);
	return count;
}

/* Remove given number of items from the head of the queue. */
int morse_skbq_deq_num_items(struct morse_skbq *mq, struct sk_buff_head *skbq, int num_items)
{
	int count = 0;
	struct sk_buff *pfirst, *pnext;

	spin_lock_bh(&mq->lock);
	skb_queue_walk_safe(&mq->skbq, pfirst, pnext) {
		if (count >= num_items)
			break;
		__morse_skbq_unlink(mq, &mq->skbq, pfirst);
		__skb_queue_tail(skbq, pfirst);
		++count;
	}
	spin_unlock_bh(&mq->lock);
	return count;
}

int morse_skbq_enq_prepend(struct morse_skbq *mq, struct sk_buff_head *skbq)
{
	int size, count = 0;
	struct sk_buff *pfirst, *pnext;

	spin_lock_bh(&mq->lock);
	size = __morse_skbq_space(mq);

	/*
	 * We are doing a reverse walk here to ensure the order remains the same.
	 * This means the last member of the queue goes in, on top of the queue first
	 * and gets pushed down as more members get added to the top of the queue.
	 */
	skb_queue_reverse_walk_safe(skbq, pfirst, pnext) {
		if (pfirst->len > size)
			break;
		__skb_unlink(pfirst, skbq);
		__morse_skbq_put(mq, &mq->skbq, pfirst, true, NULL);
		count += pfirst->len;
		size -= pfirst->len;
	}
	spin_unlock_bh(&mq->lock);
	return count;
}

void morse_skbq_show(const struct morse_skbq *mq, struct seq_file *file)
{
	seq_printf(file, "pkts:%d skbq:%d pending:%d\n",
		   mq->skbq.qlen, mq->bytes, mq->pending.qlen);
}

static int morse_skbq_tx(struct morse_skbq *mq, struct sk_buff *skb, u8 channel)
{
	struct morse *mors = mq->mors;
	__le32 pkt_id;
	int rc;

	/* TODO data Alignment */
	spin_lock_bh(&mq->lock);
	rc = __morse_skbq_put(mq, &mq->skbq, skb, false, NULL);
	if (rc) {
		MORSE_SKB_ERR(mors, "skb put chan %d failed (%d)\n", channel, rc);
		if (channel == MORSE_SKB_CHAN_DATA) {
			u16 queue = skb_get_queue_mapping(skb);

			MORSE_SKB_ERR(mors, "skb put queue %d status %d\n",
				      queue, ieee80211_queue_stopped(mors->hw, queue));
		}
	}

	/* Fill packet ID in TX info */
	pkt_id = __morse_skbq_set_pkt_id(mq, skb);
	trace_skbq_new_tx(channel, le32_to_cpu(pkt_id));
	(void)pkt_id;
	spin_unlock_bh(&mq->lock);

#ifdef CONFIG_MORSE_IPMON
	{
		struct morse_buff_skb_header *hdr = (struct morse_buff_skb_header *)skb->data;
		static u64 time_start;

		if (channel == MORSE_SKB_CHAN_DATA)
			morse_ipmon(&time_start, skb, skb->data + sizeof(*hdr),
				    le16_to_cpu(hdr->len), IPMON_LOC_CLIENT_DRV2,
				    mors->debug.page_stats.queue_stop);
	}
#endif

	switch (channel) {
	case MORSE_SKB_CHAN_DATA:
	case MORSE_SKB_CHAN_WIPHY:
	case MORSE_SKB_CHAN_LOOPBACK:
	case MORSE_SKB_CHAN_DATA_NOACK:
		if (morse_is_data_tx_allowed(mors)) {
			set_bit(MORSE_TX_DATA_PEND, &mors->chip_if->event_flags);
			queue_work(mors->chip_wq, &mors->chip_if_work);
		}
		break;
	case MORSE_SKB_CHAN_MGMT:
		set_bit(MORSE_TX_MGMT_PEND, &mors->chip_if->event_flags);
		queue_work(mors->chip_wq, &mors->chip_if_work);
		break;
	case MORSE_SKB_CHAN_BEACON:
		set_bit(MORSE_TX_BEACON_PEND, &mors->chip_if->event_flags);
		queue_work(mors->chip_wq, &mors->chip_if_work);
		break;
	/* MMAGIC replaces host commands in FNO mode */
	case MORSE_SKB_CHAN_MMAGIC:
	case MORSE_SKB_CHAN_COMMAND:
		set_bit(MORSE_TX_COMMAND_PEND, &mors->chip_if->event_flags);
		queue_work(mors->chip_wq, &mors->chip_if_work);
		break;
	default:
		MORSE_SKB_ERR(mors, "Invalid SKB channel: %d\n", channel);
		break;
	}

	return rc;
}

/**
 * Get tx_status driver data from skb control buffer
 */
static inline struct morse_tx_status_drv_data *__get_tx_status_driver_data(struct sk_buff *skb)
{
	struct ieee80211_tx_info *tx_info = IEEE80211_SKB_CB(skb);

	BUILD_BUG_ON(sizeof(struct morse_tx_status_drv_data) >
		     sizeof(tx_info->status.status_driver_data));
	return (struct morse_tx_status_drv_data *)&tx_info->status.status_driver_data[0];
}

static struct morse_tx_drv_data *__get_tx_driver_data(struct sk_buff *skb)
{
	struct ieee80211_tx_info *tx_info = IEEE80211_SKB_CB(skb);

	BUILD_BUG_ON(sizeof(struct morse_tx_drv_data) > sizeof(tx_info->driver_data));
	return (struct morse_tx_drv_data *)tx_info->driver_data;
}

void morse_skbq_set_mac80211_owned(struct sk_buff *skb, bool mac80211_owned)
{
	struct morse_tx_drv_data *info = __get_tx_driver_data(skb);

	info->mac80211_owned = mac80211_owned;
}

static bool morse_skb_is_mac80211_owned(struct sk_buff *skb, enum morse_skb_channel channel)
{
	struct morse_tx_drv_data *info;

	/* Command/WIPHY/loopback frames may use driver_data for other metadata. */
	if (!morse_tx_channel_reports_to_mac80211(channel))
		return false;

	info = __get_tx_driver_data(skb);
	return info->mac80211_owned;
}

/**
 * Move the skb to the pending queue, and take a timestamp of when we have waited too long for a
 * tx_status from the chip.
 */
static inline void __skbq_tx_move_to_pending(struct morse_skbq *mq, struct sk_buff *skb)
{
	struct morse_tx_status_drv_data *pend_info = __get_tx_status_driver_data(skb);

	/* Use coarse as we care more about this function being fast than being ms accurate.
	 */
	pend_info->tx_status_expiry = jiffies + msecs_to_jiffies(tx_status_lifetime_ms);
	__morse_skbq_put(mq, &mq->pending, skb, false, NULL);
}

/**
 * Has the packet spent too long in the pending queue waiting for a tx_status?
 */
static inline bool __has_pending_tx_skb_timed_out(struct sk_buff *skb)
{
	struct morse_tx_status_drv_data *info = __get_tx_status_driver_data(skb);

	/* If our timestamp value is in the past then we have timed out. */
	return time_is_before_jiffies(info->tx_status_expiry);
}

int morse_skbq_tx_complete(struct morse_skbq *mq, struct sk_buff_head *skbq)
{
	u8 channel;
	__le32 pkt_id;
	bool skb_awaits_tx_status = false;
	struct morse *mors = mq->mors;
	struct sk_buff *pfirst, *pnext;
	struct sk_buff *peek = skb_peek(skbq);
	struct morse_buff_skb_header *hdr;
	const bool fw_reports_bcn_tx_status =
		mors->firmware_flags & MORSE_FW_FLAGS_REPORTS_TX_BEACON_COMPLETION;

	if (!peek)
		return 0;

	/* Move sent packets to pending list waiting for feedback */
	spin_lock_bh(&mq->lock);
	skb_queue_walk_safe(skbq, pfirst, pnext) {
		__skb_unlink(pfirst, skbq);
		hdr = (struct morse_buff_skb_header *)pfirst->data;
		channel = hdr->channel;
		pkt_id = hdr->u.tx_info.pkt_id;

		trace_skbq_tx_complete(channel, le32_to_cpu(pkt_id));
		(void)pkt_id;

		/* If firmware doesn't give status on beacons
		 * just free them, otherwise queue and wait for response.
		 */
		switch (channel) {
		case MORSE_SKB_CHAN_MMAGIC:
			dev_kfree_skb_any(pfirst);
			break;
		case MORSE_SKB_CHAN_BEACON:
			if (fw_reports_bcn_tx_status) {
				__skbq_tx_move_to_pending(mq, pfirst);
				trace_skbq_await_tx_status(channel, le32_to_cpu(pkt_id));
				skb_awaits_tx_status = true;
				break;
			}
			/* If the FW doesnt give statuses on beacon's, then mark them as done */
			morse_skb_remove_hdr_after_sent_to_chip(pfirst);
			morse_mac_ecsa_beacon_tx_done(mors, pfirst);
			fallthrough;
		case MORSE_SKB_CHAN_LOOPBACK:
			dev_kfree_skb_any(pfirst);
			break;
		case MORSE_SKB_CHAN_WIPHY:
			if (!(mors->firmware_flags & MORSE_FW_FLAGS_SUPPORT_FULLMAC_REPORT)) {
				dev_kfree_skb_any(pfirst);
				break;
			}
			fallthrough;
		default:
			if (le32_to_cpu(hdr->u.tx_info.flags) & MORSE_TX_STATUS_FLAGS_NO_REPORT) {
				dev_kfree_skb_any(pfirst);
			} else {
				/* SKB has been given to the chip. Store the time and queue
				 * the skb onto the pending queue while we wait for the tx_status
				 */
				__skbq_tx_move_to_pending(mq, pfirst);
				trace_skbq_await_tx_status(channel, le32_to_cpu(pkt_id));
				skb_awaits_tx_status = true;
			}
			break;
		}
	}
	spin_unlock_bh(&mq->lock);

	if (skb_awaits_tx_status) {
		spin_lock_bh(&mors->stale_status.lock);

		/* Only arm if not already pending - prevent continuous TX (e.g. beacons) from
		 * perpetually deferring the deadline for older stuck frames.
		 */
		if (mors->stale_status.enabled && !timer_pending(&mors->stale_status.timer))
			mod_timer(&mors->stale_status.timer, jiffies +
				  msecs_to_jiffies(tx_status_lifetime_ms));

		spin_unlock_bh(&mors->stale_status.lock);
	}

	return 0;
}

/* Returns the first SKB in the pending list.
 * Should usually be matched against a TX_STATUS packet or a response
 * for command. Note: skb->data points to SKB header, user should skip
 * header and look for his own data.
 */
struct sk_buff *morse_skbq_tx_pending(struct morse_skbq *mq)
{
	struct sk_buff *pfirst;

	spin_lock_bh(&mq->lock);
	pfirst = skb_peek(&mq->pending);
	spin_unlock_bh(&mq->lock);
	return pfirst;
}

/* Get a pending frame by its ID. This will also drop frames with
 * older packet ids that are in the list
 */
static struct sk_buff *__skbq_get_pending_by_id(struct morse *mors,
						struct morse_skbq *mq,
						u32 pkt_id)
{
	struct sk_buff *pfirst, *pnext;
	struct sk_buff *ret = NULL;

	/* Move sent packets to pending list waiting for feedback */
	skb_queue_walk_safe(&mq->pending, pfirst, pnext) {
		struct morse_buff_skb_header *hdr;

		hdr = (struct morse_buff_skb_header *)pfirst->data;
		if (le32_to_cpu(hdr->u.tx_info.pkt_id) == pkt_id) {
			ret = pfirst;
			break;

		} else if (le32_to_cpu(hdr->u.tx_info.pkt_id) < pkt_id &&
					__has_pending_tx_skb_timed_out(pfirst)) {
			MORSE_SKB_DBG(mors,
				      "%s: pending TX SKB timed out [id:%d,chan:%d] (curr:%d)\n",
				      __func__, hdr->u.tx_info.pkt_id, hdr->channel, pkt_id);
			trace_skbq_drop_stale_tx_status(hdr->channel,
							le32_to_cpu(hdr->u.tx_info.pkt_id));

			__skbq_drop_pending_skb(mq, pfirst);
			mq->mors->debug.page_stats.tx_status_flushed++;
		}
	}

	return ret;
}

int morse_skbq_check_for_stale_tx(struct morse *mors, struct morse_skbq *mq)
{
	int flushed = 0;
	struct sk_buff *pfirst;
	struct sk_buff *pnext;

	if (mq->pending.qlen == 0)
		return 0;

	/* Move sent packets to pending list waiting for feedback */
	spin_lock_bh(&mq->lock);
	skb_queue_walk_safe(&mq->pending, pfirst, pnext) {
		struct morse_buff_skb_header *hdr = (struct morse_buff_skb_header *)pfirst->data;

		if (__has_pending_tx_skb_timed_out(pfirst)) {
			MORSE_SKB_DBG(mors, "%s: TX SKB timed out [id:%d,chan:%d]\n",
				      __func__, hdr->u.tx_info.pkt_id, hdr->channel);
			trace_skbq_drop_stale_tx_status(hdr->channel,
							le32_to_cpu(hdr->u.tx_info.pkt_id));

			__skbq_drop_pending_skb(mq, pfirst);
			mq->mors->debug.page_stats.tx_status_flushed++;
			flushed++;
		}
	}
	spin_unlock_bh(&mq->lock);

	return flushed;
}

/* Convert QoS NULL functions indicating PM set to NULL function.
 * This is a workaround a Linux bug where only a check on null functions
 * is used to start power management. This was fixed in v5.5 and later.
 * For v5.5 and later kernels this function shouldn't be called.
 */
static void __skbq_qosnullfunc_to_nullfunc(struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le16 fc = hdr->frame_control;

	if (ieee80211_is_qos_nullfunc(fc) && ieee80211_has_pm(fc)) {
		fc &= ~(cpu_to_le16(IEEE80211_STYPE_QOS_NULLFUNC));
		fc |= cpu_to_le16(IEEE80211_STYPE_NULLFUNC);
		hdr->frame_control = fc;
	}
}

void morse_skbq_cmd_finish(struct morse_skbq *mq, struct sk_buff *skb)
{
	struct morse *mors = mq->mors;

	if (mq->pending.qlen > 0) {
		__morse_skbq_unlink(mq, &mq->pending, skb);
		dev_kfree_skb(skb);
	} else if (mq->skbq.qlen > 0) {
		/* Command was probably timed out before being sent */
		MORSE_SKB_INFO(mors, "Command pending queue empty. Removing from SKBQ.\n");
		__morse_skbq_unlink(mq, &mq->skbq, skb);
		dev_kfree_skb(skb);
	} else {
		MORSE_SKB_INFO(mors, "Command Q not found\n");
	}
}

struct morse_skbq_mon_ent {
	u8 sa[ETH_ALEN];
	u8 da[ETH_ALEN];
	u32 tot_sent;
	u32 qsize_cur;
	u32 qsize_max;
};

struct morse_skbq_mon_tbl {
	struct morse_skbq_mon_ent ent_all;
	struct morse_skbq_mon_ent ent_mcast;
	struct morse_skbq_mon_ent ent[8];
} *morse_skbq_mon;

/**
 * Dump the Per-station SKB queue monitor table
 * On first call the table is allocated.
 * On subsequent calls, the data is printed and the contents of the table are cleared.
 */
void morse_skbq_mon_dump(struct morse *mors, struct seq_file *file)
{
	struct morse_skbq_mon_ent *ent;
	int i;

	if (!morse_skbq_mon) {
		morse_skbq_mon = kcalloc(1, sizeof(*morse_skbq_mon), GFP_KERNEL);
		seq_puts(file, "Initialised per-station SKB queue monitoring\n");
		return;
	}

	seq_puts(file, "Idx Source            Dest              Total    Q Size   Max Size\n");

	for (i = 0; i < ARRAY_SIZE(morse_skbq_mon->ent); i++) {
		ent = &morse_skbq_mon->ent[i];
		if (is_zero_ether_addr(ent->sa))
			break;
		seq_printf(file, "%3d %pM %pM %-8d %-8d %-8d\n",
			   i, ent->sa, ent->da, ent->tot_sent, ent->qsize_cur, ent->qsize_max);
	}

	ent = &morse_skbq_mon->ent_mcast;
	seq_printf(file, "%3s %-35s %-8d %-8d %-8d\n",
		   "-", "Multicast/Broadcast", ent->tot_sent, ent->qsize_cur, ent->qsize_max);

	ent = &morse_skbq_mon->ent_all;
	seq_printf(file, "%3s %-35s %-8d %-8d %-8d\n",
		   "-", "All Tx", ent->tot_sent, ent->qsize_cur, ent->qsize_max);

	/* reset the table */
	memset(morse_skbq_mon, 0, sizeof(*morse_skbq_mon));
}

/**
 * Get a per-STA queue monitor entry for a src/dst pair.
 *
 * @skb - SKB
 * @add - if true, create a new entry if not found
 */
static struct morse_skbq_mon_ent *morse_skbq_mon_get(struct morse *mors,
						     struct sk_buff *skb, bool add)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)(skb->data);
	u8 *sa = ieee80211_get_SA(hdr);
	u8 *da = ieee80211_get_DA(hdr);
	struct morse_skbq_mon_ent *ent;
	int i;

	if (hdr->frame_control == cpu_to_le16(0xaa)) {
		/* Header has not been stripped */
		hdr = (struct ieee80211_hdr *)(skb->data + sizeof(struct morse_buff_skb_header));
		sa = ieee80211_get_SA(hdr);
		da = ieee80211_get_DA(hdr);
	}

	if (is_zero_ether_addr(sa) || is_zero_ether_addr(da))
		return NULL;

	if (is_multicast_ether_addr(da))
		return &morse_skbq_mon->ent_mcast;

	for (i = 0; i < ARRAY_SIZE(morse_skbq_mon->ent); i++) {
		ent = &morse_skbq_mon->ent[i];
		if (memcmp(sa, ent->sa, ETH_ALEN) == 0 && memcmp(da, ent->da, ETH_ALEN) == 0)
			return ent;
		if (is_zero_ether_addr(ent->sa)) {
			if (!add)
				break;
			/* Not found - add entry */
			memcpy(&ent->sa[0], sa, ETH_ALEN);
			memcpy(&ent->da[0], da, ETH_ALEN);
			ent->tot_sent = 0;
			ent->qsize_cur = 0;
			ent->qsize_max = 0;
			MORSE_SKB_INFO(mors, "%s: add i=%d [%pM->%pM]\n", __func__, i, sa, da);
			return ent;
		}
	}

	MORSE_SKB_INFO(mors, "%s: [%pM %pM] NOT found\n", __func__, sa, da);

	return NULL;
}

/**
 * Increment or decrement a per-STA queue monitor entry for a src/dst pair.
 *
 * @skb - SKB
 * @incr - increment if true (sending Tx frame to firmware), decrement if false (Tx done)
 */
static void morse_skbq_mon_adjust(struct morse *mors, struct sk_buff *skb, bool incr)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct morse_skbq_mon_ent *ent;
	struct morse_skbq_mon_ent *ent_all = &morse_skbq_mon->ent_all;

	if (!ieee80211_is_data(hdr->frame_control))
		return;

	ent = morse_skbq_mon_get(mors, skb, incr);
	if (!ent)
		return;

	if (incr) {
		ent->tot_sent++;
		ent_all->tot_sent++;
		ent->qsize_cur++;
		ent_all->qsize_cur++;
		if (ent->qsize_max < ent->qsize_cur)
			ent->qsize_max = ent->qsize_cur;
		if (ent_all->qsize_max < ent_all->qsize_cur)
			ent_all->qsize_max = ent_all->qsize_cur;
	} else {
		if (ent->qsize_cur == 0 || ent_all->qsize_cur == 0) {
			MORSE_SKB_ERR(mors,
				      "%s: [%pM %pM] Unexpected ctr %d/%d %d/%d %d/%d\n",
				      __func__, ent->sa, ent->da,
				      ent->qsize_cur, ent_all->qsize_cur,
				      ent->tot_sent, ent_all->tot_sent,
				      ent->qsize_max, ent_all->qsize_max);
			return;
		}
		ent->qsize_cur--;
		ent_all->qsize_cur--;
	}
}

#ifndef CONFIG_MORSE_RC
static void morse_skbq_tx_status_fill(struct morse *mors,
				      struct sk_buff *skb, struct morse_skb_tx_status *tx_sts)
{
	struct ieee80211_tx_info *txi = IEEE80211_SKB_CB(skb);

	/* Originally we were checking for the IEEE80211_TX_CTL_REQ_TX_STATUS
	 * flag but, for now to use minstrel, we have to provide
	 * a TX status otherwise it won't work
	 */
	/* TODO: replace fake tx status */
	if (tx_sts) {
		morse_skb_tx_status_to_tx_control(mors, skb, tx_sts, txi);

#if defined(CONFIG_MORSE_DEBUGFS) && defined(CONFIG_MORSE_DEBUG_TXSTATUS)
		morse_debug_log_tx_status(mors, tx_sts);
#endif
	} else {
		ieee80211_tx_info_clear_status(txi);

		txi->control.rates[0].count = 1;
		txi->control.rates[1].idx = -1;
		if (!(txi->flags & IEEE80211_TX_CTL_NO_ACK))
			txi->flags |= IEEE80211_TX_STAT_ACK;
	}

	/* single packet per A-MPDU (for now) */
	if (txi->flags & IEEE80211_TX_CTL_AMPDU) {
		txi->flags |= IEEE80211_TX_STAT_AMPDU;
		txi->status.ampdu_len = 1;
		txi->status.ampdu_ack_len = txi->flags & IEEE80211_TX_STAT_ACK ? 1 : 0;
	}
}
#endif /* CONFIG_MORSE_RC */

/* TX status/Response received remove packet from pending TX finish */
static void morse_skbq_tx_finish(struct morse_skbq *mq, struct sk_buff *skb,
				 struct morse_skb_tx_status *tx_sts)
{
	struct morse *mors = mq->mors;

	if (morse_skbq_mon)
		morse_skbq_mon_adjust(mors, skb, 0);

	/* Workaround Linux */
	__skbq_qosnullfunc_to_nullfunc(skb);

	if (mors->monitor_mode) {
		dev_kfree_skb(skb);
	} else {
		struct ieee80211_vif *vif;
		struct ieee80211_tx_info *txi;
		struct ieee80211_hdr *hdr;
		struct ieee80211_sta *sta;
		int tx_attempts;

		txi = IEEE80211_SKB_CB(skb);
		hdr = (struct ieee80211_hdr *)skb->data;
		tx_attempts = morse_mac_get_tx_attempts(mors, tx_sts);

		trace_skbq_tx_status_finish(tx_sts->channel, le32_to_cpu(tx_sts->pkt_id));

		/* Must be held while finding and dereferencing sta */
		rcu_read_lock();

		vif = txi->control.vif ? txi->control.vif :
				morse_get_vif_from_tx_status(mors, tx_sts);

		if (morse_dot11ah_is_pv1_qos_data(le16_to_cpu(hdr->frame_control)))
			sta = morse_pv1_find_sta(vif, (struct dot11ah_mac_pv1_hdr *)hdr);
		else
			sta = ieee80211_find_sta(vif, hdr->addr1);

		morse_mac_process_tx_finish(mors, skb);
#ifdef CONFIG_MORSE_RC
		morse_rc_sta_feedback_rates(mors, skb, sta, tx_sts);
#else
		morse_skbq_tx_status_fill(mors, skb, tx_sts);
#endif
		morse_bss_stats_update_tx(vif, skb, sta, tx_sts, tx_attempts);
		MORSE_IEEE80211_TX_STATUS(mors->hw, skb);
		rcu_read_unlock();
	}
}

int morse_skbq_tx_flush(struct morse_skbq *mq)
{
	struct sk_buff *pfirst, *pnext;
	int cnt = 0;

	spin_lock_bh(&mq->lock);

	skb_queue_walk_safe(&mq->pending, pfirst, pnext) {
		cnt++;
		__morse_skbq_unlink(mq, &mq->pending, pfirst);
		morse_flush_txskb(mq->mors, pfirst);
	}

	skb_queue_walk_safe(&mq->skbq, pfirst, pnext) {
		cnt++;
		__morse_skbq_unlink(mq, &mq->skbq, pfirst);
		morse_flush_txskb(mq->mors, pfirst);
	}

	spin_unlock_bh(&mq->lock);

	return cnt;
}

void morse_skbq_init(struct morse *mors, struct morse_skbq *mq, struct morse_skbq_group_info *group)
{
	spin_lock_init(&mq->lock);
	__skb_queue_head_init(&mq->skbq);
	__skb_queue_head_init(&mq->pending);
	mq->mors = mors;
	mq->bytes = 0;
	mq->pkt_seq = 0;
	mq->group = group;
	INIT_WORK(&mq->dispatch_work, morse_skbq_dispatch_work);
}

void morse_skbq_finish(struct morse_skbq *mq)
{
	if (mq->bytes > 0)
		MORSE_SKB_INFO(mq->mors, "Purging a non empty MorseQ. Dropping data!");

	/* Clean up link to chip_if. */
	cancel_work_sync(&mq->dispatch_work);
	morse_skbq_purge(mq, &mq->skbq);
	morse_skbq_purge(mq, &mq->pending);
}

u32 morse_skbq_count(struct morse_skbq *mq)
{
	u32 count = 0;

	spin_lock_bh(&mq->lock);
	count += mq->skbq.qlen;
	spin_unlock_bh(&mq->lock);
	return count;
}

u32 morse_skbq_pending_count(struct morse_skbq *mq)
{
	u32 count;

	spin_lock_bh(&mq->lock);
	count = mq->pending.qlen;
	spin_unlock_bh(&mq->lock);
	return count;
}

u32 morse_skbq_space(struct morse_skbq *mq)
{
	u32 space;

	spin_lock_bh(&mq->lock);
	space = __morse_skbq_space(mq);
	spin_unlock_bh(&mq->lock);

	return space;
}

/* memory size assumed enough for header */
static void morse_skb_header_put(const struct morse_buff_skb_header *hdr, u8 *buf)
{
	struct morse_buff_skb_header *buf_hdr = (struct morse_buff_skb_header *)buf;

	memcpy(buf_hdr, hdr, sizeof(*hdr));
}

struct sk_buff *morse_skbq_alloc_skb(struct morse_skbq *mq, unsigned int length)
{
	size_t offset = (length & 0x03) ? (4 - (unsigned long)(length & 3)) : 0;
	int tx_headroom = sizeof(struct morse_buff_skb_header) +
			mq->mors->extra_tx_offset + mq->mors->bus_ops->bulk_alignment;
	int skb_len = tx_headroom + length + offset;
	struct sk_buff *skb;

	skb = dev_alloc_skb(skb_len);
	if (!skb)
		return NULL;
	skb_reserve(skb, tx_headroom);
	skb_put(skb, length);
	return skb;
}

int morse_skbq_skb_tx(struct morse_skbq *mq, struct sk_buff **skb_orig,
		      const union morse_skb_hdr_info *info,
		      enum morse_skb_channel channel)
{
	struct morse_buff_skb_header hdr;
	struct morse *mors;
	size_t end_of_skb_pad;
	struct sk_buff *skb = *skb_orig;
	int ret = 0;
	u8 *aligned_head;
	u8 *data;
	bool is_cmd_channel;

	WARN_ON(!mq);

	if (!skb)
		return -EINVAL;

	mors = mq->mors;

	if (!morse_hw_is_on(mors)) {
		morse_tx_complete_or_free(mors, skb, channel, false);
		return -ENODEV;
	}

	if (!morse_hw_headless_is_off(mors)) {
		morse_tx_complete_or_free(mors, skb, channel, false);
		return -EPERM;
	}

	is_cmd_channel = channel == MORSE_SKB_CHAN_COMMAND;
	if (channel == MORSE_SKB_CHAN_MMAGIC)
		is_cmd_channel = true;

	if (is_cmd_channel) {
		if (test_bit(MORSE_STATE_FLAG_HOST_TO_CHIP_CMD_BLOCKED, &mors->state_flags)) {
			morse_tx_complete_or_free(mors, skb, channel, false);
			return -EPERM;
		}
	} else {
		/* All other channels that go through morse_skbq_skb_tx are for TX */
		if (test_bit(MORSE_STATE_FLAG_HOST_TO_CHIP_TX_BLOCKED, &mors->state_flags)) {
			morse_tx_complete_or_free(mors, skb, channel, false);
			return -EPERM;
		}

		/* Only commands are allowed in failsafe mode */
		if (mors->firmware_flags & MORSE_FW_FLAGS_FAILSAFE_MODE) {
			morse_tx_complete_or_free(mors, skb, channel, false);
			return -EPERM;
		}
	}

	set_queued_tx_skb_expiry(skb);

	if (morse_skbq_mon)
		morse_skbq_mon_adjust(mors, skb, 1);

	data = skb->data;
	aligned_head = align_down((data - sizeof(hdr) - mors->extra_tx_offset),
				  mors->bus_ops->bulk_alignment);
	hdr.sync = MORSE_SKB_HEADER_SYNC;
	hdr.channel = channel;
	hdr.len = cpu_to_le16(skb->len);
	hdr.offset = data - (aligned_head + sizeof(hdr));
	hdr.checksum_upper = 0;
	hdr.checksum_lower = 0;
	if (info)
		hdr.u = *info;
	else
		memset(&hdr.u, 0, sizeof(hdr.u));

	skb_push(skb, data - aligned_head);
	morse_skb_header_put(&hdr, skb->data);

	end_of_skb_pad = (skb->len & 0x03) ? (4 - (unsigned long)(skb->len & 3)) : 0;
	if (end_of_skb_pad && skb_pad(skb, end_of_skb_pad)) {
		/* skb_pad() has freed the skb. */
		MORSE_SKB_ERR_RATELIMITED(mors,
					  "%s: Unaligned SKB without tailroom to extend\n",
					  __func__);
		return -EINVAL;
	}

	ret = morse_skbq_tx(mq, skb, channel);
	if (ret) {
		MORSE_SKB_ERR(mors, "morse_skbq_tx fail: %d\n", ret);
		morse_tx_complete_or_free(mors, skb, channel, true);
	}
	return ret;
}

bool morse_validate_skb_checksum(u8 *data)
{
	struct morse_buff_skb_header *skb_hdr = (struct morse_buff_skb_header *)data;
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)(data + sizeof(*skb_hdr));
	u16 len = le16_to_cpu(skb_hdr->len) + sizeof(*skb_hdr);
	u32 *data_to_xor = (u32 *)data;
	u32 header_xor = (le16_to_cpu(skb_hdr->checksum_upper) << 8) | (skb_hdr->checksum_lower);
	u32 xor = 0;
	int i;

	/*
	 * For data frames the calculate the xor for skb header, mac header and ccmp header. For all
	 * other channel the xor is calculated for the full skb.
	 */

	if (skb_hdr->channel == MORSE_SKB_CHAN_DATA &&
	    (ieee80211_is_data(hdr->frame_control) ||
		 ieee80211_is_data_qos(hdr->frame_control) ||
		 morse_dot11ah_is_pv1_qos_data(le16_to_cpu(hdr->frame_control)))) {
		u16 data_len = sizeof(*skb_hdr) + QOS_HDR_SIZE + IEEE80211_CCMP_HDR_LEN;

		len = min(len, data_len);
		len = ROUND_DOWN_TO_WORD(len);
	}

	skb_hdr->checksum_upper = 0;
	skb_hdr->checksum_lower = 0;

	for (i = 0; i < len; i += 4) {
		xor ^= *data_to_xor;
		data_to_xor++;
	}
	xor = xor & 0x00FFFFFF;

	return xor == header_xor;
}

#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
static void morse_skbq_stale_tx_status_timer(unsigned long addr)
{
	struct morse *mors = (struct morse *)addr;
#else
static void morse_skbq_stale_tx_status_timer(struct timer_list *t)
{
	struct morse *mors = TIMER_TO_OBJ(mors, t, stale_status.timer);
#endif

	if (!mors || !mors->stale_status.enabled)
		return;

	spin_lock_bh(&mors->stale_status.lock);

	if (morse_chip_if_skbs_awaiting_tx_status(mors))
		queue_work(mors->net_wq, &mors->tx_stale_work);

	spin_unlock_bh(&mors->stale_status.lock);
}

int morse_skbq_stale_tx_status_timer_init(struct morse *mors)
{
	MORSE_WARN_ON(FEATURE_ID_DEFAULT, mors->stale_status.enabled);

	spin_lock_init(&mors->stale_status.lock);

	mors->stale_status.enabled = true;

#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
	init_timer(&mors->stale_status.timer);
	mors->stale_status.timer.data = (unsigned long)mors;
	mors->stale_status.timer.function = morse_skbq_stale_tx_status_timer;
	add_timer(&mors->stale_status.timer);
#else
	timer_setup(&mors->stale_status.timer, morse_skbq_stale_tx_status_timer, 0);
#endif

	return 0;
}

int morse_skbq_stale_tx_status_timer_finish(struct morse *mors)
{
	if (!mors->stale_status.enabled)
		return 0;

	mors->stale_status.enabled = false;

	DEL_TIMER_SYNC(&mors->stale_status.timer);

	return 0;
}
