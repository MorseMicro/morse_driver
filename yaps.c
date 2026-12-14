/*
 * Copyright 2022-2023 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */
#include <linux/gpio.h>
#include <linux/random.h>
#include <linux/timer.h>

#include "morse.h"
#include "debug.h"
#include "yaps.h"
#include "skb_header.h"
#include "ps.h"
#include "bus.h"
#include "command.h"
#include "skbq.h"
#include "yaps_hw.h"

#define BENCHMARK_PKT_LEN		(1496)
#define BENCHMARK_WAIT_MS		(5000)

/* This is a fail safe timeout */
#define CHIP_FULL_RECOVERY_TIMEOUT_MS 30

/* Defined as the most number of MPDUs per AMPDU */
#ifndef MAX_PKTS_PER_TX_TXN
#define MAX_PKTS_PER_TX_TXN	16
#endif

/* 2 full AMPDUs (and also more than the number of RX pages in chip) */
#ifndef MAX_PKTS_PER_RX_TXN
#define MAX_PKTS_PER_RX_TXN	32
#endif

#define MORSE_YAPS_DBG(_m, _f, _a...)		morse_dbg(FEATURE_ID_YAPS, _m, _f, ##_a)
#define MORSE_YAPS_INFO(_m, _f, _a...)		morse_info(FEATURE_ID_YAPS, _m, _f, ##_a)
#define MORSE_YAPS_WARN(_m, _f, _a...)		morse_warn(FEATURE_ID_YAPS, _m, _f, ##_a)
#define MORSE_YAPS_ERR(_m, _f, _a...)		morse_err(FEATURE_ID_YAPS, _m, _f, ##_a)

#define MORSE_YAPS_DBG_RATELIMITED(_m, _f, _a...)		\
	morse_dbg_ratelimited(FEATURE_ID_YAPS, _m, _f, ##_a)

/* Used to communicate with lower yaps_hw layer */
static struct morse_yaps_pkt to_chip_pkts[MAX_PKTS_PER_TX_TXN];
static struct morse_yaps_pkt from_chip_pkts[MAX_PKTS_PER_RX_TXN];

static int yaps_irq_handler(struct morse *mors, u32 status)
{
	if (test_bit(MORSE_INT_YAPS_FC_PKT_WAITING_IRQN, (unsigned long *)&status))
		set_bit(MORSE_RX_PEND, &mors->chip_if->event_flags);

	if (test_bit(MORSE_INT_YAPS_FC_PACKET_FREED_UP_IRQN, (unsigned long *)&status)) {
		/* No need for the timer anymore */
		DEL_TIMER_SYNC(&mors->chip_if->yaps->chip_queue_full.timer);
		set_bit(MORSE_TX_PACKET_FREED_UP_PEND, &mors->chip_if->event_flags);
	}

	queue_work(mors->chip_wq, &mors->chip_if_work);
	return 0;
}

static int morse_hw_restarted(struct morse *mors)
{
	int ret = 0;
	int err = 0;

	ret = morse_hw_enable_stop_notifications(mors, true);
	if (ret) {
		MORSE_ERR(mors, "%s: morse_hw_enable_stop_notifications failed: %d\n",
			__func__, ret);
		err = ret;
	}

	ret = morse_hw_headless_done_irq_enable(mors, false);
	if (ret) {
		MORSE_ERR(mors, "%s: morse_hw_headless_done_irq_enable failed: %d\n",
			__func__, ret);
		err = ret;
	}

	ret = morse_hw_enable_traffic_control_interrupts(mors, true);
	if (ret) {
		MORSE_ERR(mors, "%s: morse_hw_enable_traffic_control_interrupts failed: %d\n",
			__func__, ret);
		err = ret;
	}

	return err;
}

const struct chip_if_ops morse_yaps_ops = {
	.init = morse_yaps_hw_init,
	.hw_restarted = morse_hw_restarted,
	.finish = morse_yaps_hw_finish,
	.chip_if_handle_irq = yaps_irq_handler
};

static int morse_yaps_read_pkt(struct morse_yaps *yaps, struct sk_buff *skb)
{
	struct morse *mors = yaps->mors;
	struct sk_buff_head skbq;
	struct morse_skbq *mq = NULL;
	struct morse_buff_skb_header *hdr;
	int skb_bytes_remaining;
	int skb_len;
	int ret = 0;

	if (!skb) {
		ret = -EINVAL;
		goto exit_return_page;
	}

	__skb_queue_head_init(&skbq);

	hdr = (struct morse_buff_skb_header *)skb->data;

	/* Validate header */
	if (hdr->sync != 0xAA) {
		MORSE_YAPS_ERR(mors, "%s sync value error [0xAA:%d], hdr.len %d\n",
			       __func__, hdr->sync, hdr->len);
		ret = -EIO;
		goto exit_return_page;
	}

	if (yaps->mors->chip_if->validate_skb_checksum && !morse_validate_skb_checksum(skb->data)) {
		mors->debug.page_stats.invalid_checksum++;
		MORSE_YAPS_DBG(yaps->mors, "SKB checksum is invalid hdr:[c:%02X s:%02X len:%d]",
			       hdr->channel, hdr->sync, hdr->len);

		/* Pass the data to mac80211 if tx status. It has been observed the tput drops if
		 * a corrupted tx status is dropped.
		 */
		if (hdr->channel != MORSE_SKB_CHAN_TX_STATUS) {
			ret = -EIO;
			goto exit;
		}
		mors->debug.page_stats.invalid_tx_status_checksum++;
	}

	/* Get correct skbq for the data based on the declared channel */
	switch (hdr->channel) {
	case MORSE_SKB_CHAN_DATA:
	case MORSE_SKB_CHAN_NDP_FRAMES:
	case MORSE_SKB_CHAN_TX_STATUS:
	case MORSE_SKB_CHAN_DATA_NOACK:
	case MORSE_SKB_CHAN_BEACON:
	case MORSE_SKB_CHAN_MGMT:
	case MORSE_SKB_CHAN_WIPHY:
	case MORSE_SKB_CHAN_LOOPBACK:
		mq = morse_chip_if_rx_data_q(mors);
		break;
	/* MMAGIC replaces host commands in FNO mode */
	case MORSE_SKB_CHAN_MMAGIC:
	case MORSE_SKB_CHAN_COMMAND:
		mq = morse_chip_if_rx_cmd_q(mors);
		break;
	default:
		MORSE_YAPS_ERR(mors, "channel value error [%d]\n", hdr->channel);
		ret = -EIO;
		goto exit_return_page;
	}

	/* Check there is room in the skbq */
	skb_len = sizeof(*hdr) + hdr->offset + le16_to_cpu(hdr->len);
	skb_bytes_remaining = morse_skbq_space(mq);

	if (hdr->channel == MORSE_SKB_CHAN_LOOPBACK)
		atomic_inc(&yaps->benchmark_cnt_fc);

	/* if skb queue full, don't read */
	if (skb_len > skb_bytes_remaining) {
		MORSE_YAPS_ERR(mors, "Page will not fit in SKBQ, dropping - len %d remain %d\n",
			       skb_len, skb_bytes_remaining);
		ret = -ENOMEM;
		/* Queue work to clear backlog */
		queue_work(mors->net_wq, &mq->dispatch_work);
		goto exit_return_page;
	}

	skb_trim(skb, skb_len);
	__skb_queue_tail(&skbq, skb);

	if (skbq.qlen)
		morse_skbq_enq(mq, &skbq);

	/* push packets up in a different context */
	queue_work(mors->net_wq, &mq->dispatch_work);

	goto exit;

exit_return_page:
	if (ret && mq) {
		MORSE_YAPS_ERR(mors, "%s failed %d\n", __func__, ret);
		morse_skbq_purge(mq, &skbq);
		goto exit;
	}

exit:
	if (ret && skb)
		dev_kfree_skb(skb);

	return ret;
}

static int morse_yaps_tx(struct morse_yaps *yaps, struct morse_skbq *mq)
{
	int ret = 0;
	int num_items = 0;
	int tc_pkt_idx = 0;
	int num_pkts_sent = 0;
	int i;
	struct sk_buff *skb;
	struct sk_buff_head skbq_to_send;
	struct sk_buff_head skbq_sent;
	struct sk_buff_head skbq_failed;
	struct sk_buff *pfirst, *pnext;
	struct morse *mors = yaps->mors;
	struct morse_buff_skb_header *hdr;

	/* Check there is something on the queue */
	spin_lock_bh(&mq->lock);
	skb = skb_peek(&mq->skbq);
	spin_unlock_bh(&mq->lock);
	if (!skb)
		return 0;

	__skb_queue_head_init(&skbq_to_send);
	__skb_queue_head_init(&skbq_sent);
	__skb_queue_head_init(&skbq_failed);

	if (mq == morse_chip_if_cmd_q(mors))
		/* Purge timed-out commands (this should not happen) */
		morse_skbq_purge(mq, &mq->pending);
	else if (mq == morse_chip_if_mgmt_q(mors) && mq->skbq.qlen > 0)
		/* Purge old mgmt frames that have not been sent due to congestion */
		morse_skbq_purge_aged(mors, mq);

	/* We should replace MAX_PKTS_PER_TX_TXN with some heuristic that takes
	 * into account free space in the queue and free pages in the pool
	 */
	num_items = morse_skbq_deq_num_items(mq, &skbq_to_send, MAX_PKTS_PER_TX_TXN);

	skb_queue_walk_safe(&skbq_to_send, pfirst, pnext) {
		enum morse_yaps_to_chip_q tc_queue;

		hdr = (struct morse_buff_skb_header *)pfirst->data;
		switch (hdr->channel) {
		case MORSE_SKB_CHAN_COMMAND:
		/* MMAGIC replaces host commands in FNO mode */
		case MORSE_SKB_CHAN_MMAGIC:
			tc_queue = MORSE_YAPS_CMD_Q;
			break;
		case MORSE_SKB_CHAN_BEACON:
			tc_queue = MORSE_YAPS_BEACON_Q;
			break;
		case MORSE_SKB_CHAN_MGMT:
			tc_queue = MORSE_YAPS_MGMT_Q;
			break;
		default:
			tc_queue = MORSE_YAPS_TX_Q;
			break;
		}
		to_chip_pkts[tc_pkt_idx].tc_queue = tc_queue;
		to_chip_pkts[tc_pkt_idx].skb = pfirst;
		tc_pkt_idx++;
	}

	ret = yaps->ops->write_pkts(yaps, to_chip_pkts, tc_pkt_idx, &num_pkts_sent);

	/* Move sent packets to done queue and update stats */
	for (i = 0; i < num_pkts_sent; ++i) {
		switch (to_chip_pkts[i].tc_queue) {
		case MORSE_YAPS_CMD_Q:
			mors->debug.page_stats.cmd_tx++;
			break;
		case MORSE_YAPS_BEACON_Q:
			mors->debug.page_stats.bcn_tx++;
			break;
		case MORSE_YAPS_MGMT_Q:
			mors->debug.page_stats.mgmt_tx++;
			break;
		default:
			mors->debug.page_stats.data_tx++;
			break;
		}
		pfirst = __skb_dequeue(&skbq_to_send);
		hdr = (struct morse_buff_skb_header *)pfirst->data;
		if (hdr->channel == MORSE_SKB_CHAN_LOOPBACK)
			atomic_inc(&yaps->benchmark_cnt_tc);
		__skb_queue_tail(&skbq_sent, pfirst);
	}

	for (i = num_pkts_sent; i < num_items; ++i) {
		mors->debug.page_stats.no_page++;
		pfirst = __skb_dequeue(&skbq_to_send);
		__skb_queue_tail(&skbq_failed, pfirst);
	}

	if (skbq_failed.qlen > 0) {
		morse_skbq_enq_prepend(mq, &skbq_failed);

		/* queue full, cant requeue */
		mors->debug.page_stats.write_fail += skbq_failed.qlen;
		if (skbq_failed.qlen > 0) {
			MORSE_YAPS_WARN(mors, "cant requeue failed pkts, skbq full, purging\n");
			morse_skbq_purge_unqueued(mors, &skbq_failed);
		}
	}

	if (skbq_sent.qlen > 0)
		morse_skbq_tx_complete(mq, &skbq_sent);

	return ret;
}

/* Returns true if there are TX data pages waiting to be sent */
static bool morse_yaps_tx_data_handler(struct morse_yaps *yaps)
{
	s16 aci;
	u32 count = 0;
	struct morse *mors = yaps->mors;

	for (aci = IEEE80211_AC_VO; aci < IEEE80211_NUM_ACS; aci++) {
		struct morse_skbq *data_q = morse_chip_if_data_q(mors, aci);

		if (!morse_is_data_tx_allowed(mors))
			break;

		yaps->chip_queue_full.is_full = morse_yaps_tx(yaps, data_q);
		count += morse_skbq_count(data_q);

		if (yaps->chip_queue_full.is_full)
			break;
	}

	/* Data has potentially been transmitted from the data SKBQs.
	 * If the mac80211 TX data Qs were previously stopped,
	 * now would be a good time to check if they can be started again.
	 */
	morse_chip_if_may_wake_tx_queues(mors);

	return (count > 0) && morse_is_data_tx_allowed(mors);
}

/* Returns true if there are commands waiting to be sent */
static bool morse_yaps_tx_cmd_handler(struct morse_yaps *yaps)
{
	struct morse_skbq *cmd_q = morse_chip_if_cmd_q(yaps->mors);

	morse_yaps_tx(yaps, cmd_q);

	return (morse_skbq_count(cmd_q) > 0);
}

static bool morse_yaps_tx_beacon_handler(struct morse_yaps *yaps)
{
	struct morse_skbq *beacon_q = morse_chip_if_beacon_q(yaps->mors);

	morse_yaps_tx(yaps, beacon_q);

	return (morse_skbq_count(beacon_q) > 0);
}

static bool morse_yaps_tx_mgmt_handler(struct morse_yaps *yaps)
{
	struct morse_skbq *mgmt_q = morse_chip_if_mgmt_q(yaps->mors);

	morse_yaps_tx(yaps, mgmt_q);

	return (morse_skbq_count(mgmt_q) > 0);
}

/* Returns true if there are populated RX pages left in the device */
static bool morse_yaps_rx_handler(struct morse_yaps *yaps)
{
	int ret = 0;
	int i;
	int num_pks_received;

	ret =
	    yaps->ops->read_pkts(yaps, from_chip_pkts, ARRAY_SIZE(from_chip_pkts),
				 &num_pks_received);
	if (ret && ret != -EAGAIN) {
		MORSE_YAPS_ERR(yaps->mors, "YAPS read_pkts fail: %d", ret);
		goto exit;
	}

	if (num_pks_received == 0)
		yaps->mors->debug.page_stats.rx_empty++;

	for (i = 0; i < num_pks_received; ++i) {
		morse_yaps_read_pkt(yaps, from_chip_pkts[i].skb);
		from_chip_pkts[i].skb = NULL;
	}

exit:
	if (ret == -ENOMEM || ret == -EAGAIN)
		return true;
	else
		return false;
}

void morse_yaps_work(struct work_struct *work)
{
	struct morse *mors = container_of(work,
					  struct morse, chip_if_work);
	int ps_bus_timeout_ms = 0;
	unsigned long *flags = &mors->chip_if->event_flags;
	unsigned long tmp_flags;
	struct morse_yaps *yaps = mors->chip_if->yaps;

	/* Don't attempt to interact with device once it becomes unresponsive */
	if (!morse_hw_is_on(mors))
		return;

	if (!*flags)
		return;

	/* Once the system starts suspend process, prevent chip communication */
	if (test_bit(MORSE_STATE_FLAG_SYSTEM_IN_SUSPEND, &mors->state_flags))
		goto exit;

	/* Ensure chip is awake while communicating with it */
	morse_ps_wakers_inc(mors);
	morse_ps_force_eval(mors);

	if (yaps->ops->update_status(yaps))
		goto exit;

	/* Handle any populated RX pages from chip first to
	 * avoid dropping pkts due to full on-chip buffers.
	 * Check if all pages were removed, set event flags if not.
	 */
	if (test_and_clear_bit(MORSE_RX_PEND, flags)) {
		struct morse_skbq *rx_data_q = morse_chip_if_rx_data_q(mors);
		int buffered = rx_data_q->skbq.qlen;

		if (morse_yaps_rx_handler(yaps))
			set_bit(MORSE_RX_PEND, flags);

		if (rx_data_q->skbq.qlen > buffered)
			ps_bus_timeout_ms = max(ps_bus_timeout_ms,
						mors_ps_get_net_timeout_ms(mors));
	}

	/* TX any commands before considering data */
	if (test_and_clear_bit(MORSE_TX_COMMAND_PEND, flags)) {
		if (morse_yaps_tx_cmd_handler(yaps))
			set_bit(MORSE_TX_COMMAND_PEND, flags);
	}

	/* TX beacons before considering mgmt/data */
	if (test_and_clear_bit(MORSE_TX_BEACON_PEND, flags)) {
		if (morse_yaps_tx_beacon_handler(yaps))
			set_bit(MORSE_TX_BEACON_PEND, flags);
	}

	/* TX mgmt before considering data */
	if (test_and_clear_bit(MORSE_TX_MGMT_PEND, flags)) {
		ps_bus_timeout_ms = max(ps_bus_timeout_ms, mors_ps_get_net_timeout_ms(mors));
		if (morse_yaps_tx_mgmt_handler(yaps))
			set_bit(MORSE_TX_MGMT_PEND, flags);
	}

	/* Handle chip queue status */
	if (test_and_clear_bit(MORSE_TX_PACKET_FREED_UP_PEND, flags))
		yaps->chip_queue_full.is_full = false;

	/* Check to see if the queue is full or
	 * long enough has past since the queue was full
	 */
	if (yaps->chip_queue_full.is_full &&
	    time_before(jiffies, yaps->chip_queue_full.retry_expiry))
		goto check_requeue;

	/* Finally TX any data */
	if (test_and_clear_bit(MORSE_TX_DATA_PEND, flags)) {
		ps_bus_timeout_ms = max(ps_bus_timeout_ms, mors_ps_get_net_timeout_ms(mors));
		if (morse_yaps_tx_data_handler(yaps))
			set_bit(MORSE_TX_DATA_PEND, flags);

		if (yaps->chip_queue_full.is_full) {
			yaps->chip_queue_full.retry_expiry =
			    jiffies + msecs_to_jiffies(CHIP_FULL_RECOVERY_TIMEOUT_MS);
			mod_timer(&yaps->chip_queue_full.timer, yaps->chip_queue_full.retry_expiry);
		}
	}

	if (test_and_clear_bit(MORSE_UPDATE_HW_CLOCK_REFERENCE, flags)) {
		morse_claim_bus(mors);
		morse_hw_clock_update(mors);
		morse_release_bus(mors);
	}

check_requeue:
	if (ps_bus_timeout_ms)
		morse_ps_bus_activity(mors, ps_bus_timeout_ms);

	/* Don't requeue work if we are shutting down. */
	if (yaps->finish)
		goto exit;

	/* Evaluate all events except MORSE_TX_DATA_PEND in case data tx queue is full */
	tmp_flags = yaps->chip_queue_full.is_full ? *flags & ~BIT(MORSE_TX_DATA_PEND) : *flags;
	if (tmp_flags) {
		queue_work(mors->chip_wq, &mors->chip_if_work);
		goto exit;
	}

	yaps->ops->update_status(yaps);

	/* Evaluate all events except MORSE_TX_DATA_PEND in case data tx queue is full */
	tmp_flags = yaps->chip_queue_full.is_full ? *flags & ~BIT(MORSE_TX_DATA_PEND) : *flags;
	if (tmp_flags) {
		queue_work(mors->chip_wq, &mors->chip_if_work);
		goto exit;
	}
exit:
	morse_ps_wakers_dec(mors);
	morse_ps_force_eval(mors);
}

#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
static void morse_tx_chip_full_timer(unsigned long addr)
{
	struct morse_yaps *yaps = (struct morse_yaps *)addr;
#else
static void morse_tx_chip_full_timer(struct timer_list *t)
{
	struct morse_yaps *yaps = TIMER_TO_OBJ(yaps, t, chip_queue_full.timer);
#endif

	if (!yaps || !yaps->mors)
		return;

	/* Haven't received anything from the chip indicating the queue might have room */
	queue_work(yaps->mors->chip_wq, &yaps->mors->chip_if_work);
}

static int morse_tx_chip_full_timer_init(struct morse_yaps *yaps)
{
#if KERNEL_VERSION(4, 15, 0) > LINUX_VERSION_CODE
	init_timer(&yaps->chip_queue_full.timer);
	yaps->chip_queue_full.timer.data = (unsigned long)yaps;
	yaps->chip_queue_full.timer.function = morse_tx_chip_full_timer;
	add_timer(&yaps->chip_queue_full.timer);
#else
	timer_setup(&yaps->chip_queue_full.timer, morse_tx_chip_full_timer, 0);
#endif

	return 0;
}

static int morse_tx_chip_full_timer_finish(struct morse_yaps *yaps)
{
	DEL_TIMER_SYNC(&yaps->chip_queue_full.timer);

	return 0;
}

int morse_yaps_init(struct morse *mors, struct morse_yaps *yaps)
{
	yaps->mors = mors;
	mors->chip_if->active_chip_if = MORSE_CHIP_IF_YAPS;

	morse_tx_chip_full_timer_init(yaps);

	return 0;
}

void morse_yaps_finish(struct morse_yaps *yaps)
{
	yaps->finish = true;

	morse_tx_chip_full_timer_finish(yaps);
}

void morse_yaps_show(struct morse_yaps *yaps, struct seq_file *file)
{
	yaps->ops->show(yaps, file);
}

int morse_yaps_benchmark(struct morse *mors, struct seq_file *file)
{
	int rc = 0;
	const int pkt_len = BENCHMARK_PKT_LEN + sizeof(struct morse_buff_skb_header);
	struct sk_buff *skb;
	struct morse_yaps *yaps = mors->chip_if->yaps;
	union morse_skb_hdr_info skb_hdr_info = { 0 };
	struct morse_skbq *mq = morse_chip_if_data_q(mors, IEEE80211_AC_VO);
	unsigned long start_time, end_time, max_time;
	unsigned long time_taken_sec, time_taken_msec;
	char *body = kmalloc(BENCHMARK_PKT_LEN, GFP_KERNEL);
	int fc_cnt, tc_cnt;

	if (!body)
		return -EFAULT;

#if KERNEL_VERSION(4, 10, 0) <= LINUX_VERSION_CODE
	get_random_bytes_wait(body, BENCHMARK_PKT_LEN);
#endif

	/* Kick off sending benchmark results */
	atomic_set(&yaps->benchmark_cnt_tc, 0);
	atomic_set(&yaps->benchmark_cnt_fc, 0);
	start_time = jiffies;
	max_time = start_time + msecs_to_jiffies(BENCHMARK_WAIT_MS);
	while (time_before(jiffies, max_time)) {
		skb = morse_skbq_alloc_skb(mq, BENCHMARK_PKT_LEN);
		if (!skb)
			goto exit;
		memcpy(skb->data, body, BENCHMARK_PKT_LEN);
		skb_set_queue_mapping(skb, IEEE80211_AC_VO);

		/* Wait for space and don't hold the spinlock too much */
		while (morse_skbq_space(mq) < (2 * pkt_len) && time_before(jiffies, max_time))
			usleep_range(5000, 6000);

		rc = morse_skbq_skb_tx(mq, &skb, &skb_hdr_info, MORSE_SKB_CHAN_LOOPBACK);
	}

	end_time = jiffies;
	fc_cnt = atomic_read(&yaps->benchmark_cnt_fc);
	tc_cnt = atomic_read(&yaps->benchmark_cnt_tc);

	if (tc_cnt == 0) {
		seq_printf(file, "error %d running benchmark\n", rc);
		seq_printf(file, "bytes sent %d\n", tc_cnt);
		seq_printf(file, "bytes received %d\n", fc_cnt);
		goto exit;
	}

	time_taken_msec = jiffies_to_msecs(end_time - start_time);
	time_taken_sec = time_taken_msec / 1000;
	seq_printf(file, "time taken (ms): %ld\n", time_taken_msec);
	seq_puts(file, "to chip:\n");
	seq_printf(file, "\tpackets per sec: %ld\n", tc_cnt / time_taken_sec);
	seq_printf(file, "\tgoodput (kbit): %ld\n",
		   (tc_cnt * BENCHMARK_PKT_LEN * 8) / time_taken_msec);

	seq_puts(file, "from chip:\n");
	seq_printf(file, "\tpackets per sec: %ld\n", fc_cnt / time_taken_sec);
	seq_printf(file, "\tgoodput (kbit): %ld\n",
		   (fc_cnt * BENCHMARK_PKT_LEN * 8) / time_taken_msec);

	seq_puts(file, "combined:\n");
	seq_printf(file, "\tpackets per sec: %ld\n", (tc_cnt + fc_cnt) / time_taken_sec);
	seq_printf(file, "\tgoodput (kbit): %ld\n",
		   ((tc_cnt + fc_cnt) * BENCHMARK_PKT_LEN * 8) / time_taken_msec);

exit:
	kfree(body);
	return 0;
}
