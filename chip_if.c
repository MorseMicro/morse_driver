/*
 * Copyright 2026 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */

#include <linux/seq_file.h>
#include <linux/if_ether.h>

#include "morse.h"
#include "debug.h"
#include "chip_if.h"
#include "skbq.h"
#include "trace.h"
#include "mac.h"
#include "wiphy.h"
#include "fno.h"

/* Enable/Disable avoid buffer bloating */
static uint max_txq_len __read_mostly = 32;
module_param(max_txq_len, uint, 0644);
MODULE_PARM_DESC(max_txq_len, "Maximum number of queued TX packets");

static uint skbq_refill_margin __read_mostly = 8;
module_param(skbq_refill_margin, uint, 0644);
MODULE_PARM_DESC(skbq_refill_margin, "Refill margin below max_txq_len");

void morse_chip_if_skbqs_init(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int i;

	morse_skbq_init(mors, &chip_if->from_chip.data_q, NULL);
	morse_skbq_init(mors, &chip_if->from_chip.cmd_q, NULL);
	morse_skbq_init(mors, &chip_if->to_chip.beacon_q, NULL);
	morse_skbq_init(mors, &chip_if->to_chip.mgmt_q, NULL);
	morse_skbq_init(mors, &chip_if->to_chip.cmd_q, NULL);
	/* Information for AC Data Qs are tracked in aggregate */
	atomic_set(&chip_if->to_chip.data.info.queued, 0);
	atomic_set(&chip_if->to_chip.data.info.waiting_on_report, 0);
	atomic_set(&chip_if->to_chip.data.info.bytes, 0);
	spin_lock_init(&chip_if->to_chip.data.txq_eval_lock);
	for (i = 0; i < ARRAY_SIZE(chip_if->to_chip.data.qs); i++)
		morse_skbq_init(mors, &chip_if->to_chip.data.qs[i], &chip_if->to_chip.data.info);
}

void morse_chip_if_skbqs_finish(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int i;

	if (!chip_if)
		return;

	morse_skbq_finish(&chip_if->to_chip.beacon_q);
	morse_skbq_finish(&chip_if->to_chip.mgmt_q);
	morse_skbq_finish(&chip_if->to_chip.cmd_q);
	for (i = 0; i < ARRAY_SIZE(chip_if->to_chip.data.qs); i++)
		morse_skbq_finish(&chip_if->to_chip.data.qs[i]);

	morse_skbq_finish(&chip_if->from_chip.data_q);
	morse_skbq_finish(&chip_if->from_chip.cmd_q);
}

void morse_chip_if_skbqs_show(struct morse *mors, struct seq_file *file)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int i;

	if (!chip_if)
		return;

	seq_puts(file, "to_chip:\n");
	for (i = 0; i < ARRAY_SIZE(chip_if->to_chip.data.qs); i++) {
		seq_printf(file, " data[%d] ", i);
		morse_skbq_show(&chip_if->to_chip.data.qs[i], file);
	}
	seq_puts(file, " beacon  ");
	morse_skbq_show(&chip_if->to_chip.beacon_q, file);
	seq_puts(file, " mgmt    ");
	morse_skbq_show(&chip_if->to_chip.mgmt_q, file);
	seq_puts(file, " cmd     ");
	morse_skbq_show(&chip_if->to_chip.cmd_q, file);

	seq_puts(file, "from_chip:\n");
	seq_puts(file, " data    ");
	morse_skbq_show(&chip_if->from_chip.data_q, file);
	seq_puts(file, " cmd     ");
	morse_skbq_show(&chip_if->from_chip.cmd_q, file);
}

struct morse_skbq *morse_chip_if_data_q(struct morse *mors, int aci)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;

	if (!chip_if)
		return NULL;

	/* Also rejects TX_Q_NO_ACI */
	if (aci < 0 || aci >= ARRAY_SIZE(chip_if->to_chip.data.qs))
		return NULL;

	return &chip_if->to_chip.data.qs[aci];
}

struct morse_skbq *morse_chip_if_cmd_q(struct morse *mors)
{
	return mors->chip_if ? &mors->chip_if->to_chip.cmd_q : NULL;
}

struct morse_skbq *morse_chip_if_beacon_q(struct morse *mors)
{
	return mors->chip_if ? &mors->chip_if->to_chip.beacon_q : NULL;
}

struct morse_skbq *morse_chip_if_mgmt_q(struct morse *mors)
{
	return mors->chip_if ? &mors->chip_if->to_chip.mgmt_q : NULL;
}

struct morse_skbq *morse_chip_if_rx_data_q(struct morse *mors)
{
	return mors->chip_if ? &mors->chip_if->from_chip.data_q : NULL;
}

struct morse_skbq *morse_chip_if_rx_cmd_q(struct morse *mors)
{
	return mors->chip_if ? &mors->chip_if->from_chip.cmd_q : NULL;
}

struct morse_skbq *morse_chip_if_tx_q(struct morse *mors, enum morse_skb_channel channel,
				      int aci)
{
	switch (channel) {
	case MORSE_SKB_CHAN_DATA:
	case MORSE_SKB_CHAN_WIPHY:
	case MORSE_SKB_CHAN_LOOPBACK:
	case MORSE_SKB_CHAN_DATA_NOACK:
		return morse_chip_if_data_q(mors, aci);
	case MORSE_SKB_CHAN_MGMT:
		return morse_chip_if_mgmt_q(mors);
	case MORSE_SKB_CHAN_BEACON:
		return morse_chip_if_beacon_q(mors);
	case MORSE_SKB_CHAN_COMMAND:
		return morse_chip_if_cmd_q(mors);
	default:
		return NULL;
	}
}

int morse_chip_if_skbs_awaiting_enqueue(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int count = 0;

	if (!chip_if)
		return 0;

	count += chip_if->to_chip.beacon_q.skbq.qlen;
	count += chip_if->to_chip.mgmt_q.skbq.qlen;
	count += chip_if->to_chip.cmd_q.skbq.qlen;

	if (morse_is_data_tx_allowed(mors))
		count += atomic_read(&chip_if->to_chip.data.info.queued);

	return count;
}

int morse_chip_if_skbs_awaiting_tx_status(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int count = 0;

	if (!chip_if)
		return 0;

	count += chip_if->to_chip.beacon_q.pending.qlen;
	count += chip_if->to_chip.mgmt_q.pending.qlen;
	count += chip_if->to_chip.cmd_q.pending.qlen;
	count += atomic_read(&chip_if->to_chip.data.info.waiting_on_report);

	return count;
}

void morse_chip_if_flush_tx_data(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int i;

	if (!chip_if)
		return;

	morse_skbq_tx_flush(&chip_if->to_chip.beacon_q);
	morse_skbq_tx_flush(&chip_if->to_chip.mgmt_q);
	for (i = 0; i < ARRAY_SIZE(chip_if->to_chip.data.qs); i++)
		morse_skbq_tx_flush(&chip_if->to_chip.data.qs[i]);
}

void morse_chip_if_flush_cmds(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;

	if (!chip_if)
		return;

	morse_skbq_tx_flush(&chip_if->to_chip.cmd_q);
	morse_skbq_tx_flush(&chip_if->from_chip.cmd_q);
}

void morse_chip_if_set_max_skb_txq_len(int new_max_txq_len)
{
	/* Max skb TX queue length is already higher than updated value. */
	if (max_txq_len > new_max_txq_len)
		return;

	max_txq_len = new_max_txq_len;
}

/* Free bytes in the data TX budget, which is one SKBQ's worth across all data queues */
static u32 data_tx_space(struct morse_chip_if_state *chip_if)
{
	int bytes = atomic_read(&chip_if->to_chip.data.info.bytes);

	return bytes < MORSE_SKBQ_SIZE ? MORSE_SKBQ_SIZE - bytes : 0;
}

static bool data_tx_over_threshold(struct morse_chip_if_state *chip_if)
{
	if (!max_txq_len)
		return data_tx_space(chip_if) <= 2 * 1024;

	return atomic_read(&chip_if->to_chip.data.info.queued) >= max_txq_len;
}

static bool data_tx_under_threshold(struct morse_chip_if_state *chip_if)
{
	WARN_ON_ONCE(max_txq_len && skbq_refill_margin >= max_txq_len);

	if (!max_txq_len)
		return data_tx_space(chip_if) >= 5 * 1024;

	return atomic_read(&chip_if->to_chip.data.info.queued) < (max_txq_len - skbq_refill_margin);
}

int morse_chip_if_data_tx_budget(struct morse *mors)
{
	int waiting_in_host;
	int waiting_in_hw;
	int budget;
	struct morse_chip_if_state *chip_if = mors->chip_if;

	if (!chip_if)
		return 0;

	if (!max_txq_len)
		return data_tx_space(chip_if) / ETH_DATA_LEN;

	waiting_in_host = atomic_read(&chip_if->to_chip.data.info.queued);
	waiting_in_hw = atomic_read(&chip_if->to_chip.data.info.waiting_on_report);
	budget = max_txq_len - waiting_in_host;

	if (mors->mlme.aql) {
		/* Under AQL, keep the backlog in mac80211 where AQL and airtime fairness
		 * manage it. Allow at most two full aggregates in the HW and one waiting
		 * in the host.
		 */
		static const int max_frames_in_host = 16;
		static const int max_frames_in_hw = 32;

		/* Under AQL the budget never exceeds max_frames_in_host, so a
		 * larger margin would stop the driver ever waking the queues.
		 */
		MORSE_WARN_ON_ONCE(FEATURE_ID_DEFAULT, skbq_refill_margin >= max_frames_in_host);

		budget = min(budget, max_frames_in_host - waiting_in_host);
		budget = min(budget, max_frames_in_host + max_frames_in_hw -
			     waiting_in_host - waiting_in_hw);
	}

	return max(budget, 0);
}

void morse_chip_if_may_stop_tx_queues(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;

	if (!chip_if)
		return;

	spin_lock_bh(&chip_if->to_chip.data.txq_eval_lock);

	if (!data_tx_over_threshold(chip_if))
		goto exit;

	if (is_fullmac_mode())
		morse_wiphy_stop_tx_queues(mors);
	else if (is_fno_mode())
		morse_fno_stop_tx_queues(mors);
	else
		morse_mac_stop_tx_queues(mors);
exit:
	spin_unlock_bh(&chip_if->to_chip.data.txq_eval_lock);
}

void morse_chip_if_may_wake_tx_queues(struct morse *mors)
{
	struct morse_chip_if_state *chip_if = mors->chip_if;

	if (!chip_if)
		return;

	spin_lock_bh(&chip_if->to_chip.data.txq_eval_lock);

	if (!data_tx_under_threshold(chip_if))
		goto exit;

	if (mors->mlme.aql && morse_chip_if_data_tx_budget(mors) < (int)skbq_refill_margin)
		goto exit;

	if (is_fullmac_mode())
		morse_wiphy_wake_tx_queues(mors);
	else if (is_fno_mode())
		morse_fno_wake_tx_queues(mors);
	else
		morse_mac_wake_tx_queues(mors);
exit:
	spin_unlock_bh(&chip_if->to_chip.data.txq_eval_lock);
}

void morse_chip_if_stale_tx_work(struct work_struct *work)
{
	struct morse *mors = container_of(work, struct morse, tx_stale_work);
	struct morse_chip_if_state *chip_if = mors->chip_if;
	int flushed = 0;
	int i;

	if (!chip_if || !mors->stale_status.enabled)
		return;

	flushed += morse_skbq_check_for_stale_tx(mors, &chip_if->to_chip.beacon_q);
	flushed += morse_skbq_check_for_stale_tx(mors, &chip_if->to_chip.mgmt_q);
	for (i = 0; i < ARRAY_SIZE(chip_if->to_chip.data.qs); i++)
		flushed += morse_skbq_check_for_stale_tx(mors, &chip_if->to_chip.data.qs[i]);

	if (flushed) {
#ifdef MORSE_AQL_SUPPORTED
		morse_chip_if_may_wake_tx_queues(mors);
#endif
		trace_chip_if_stale_tx_flushed(flushed);
		MORSE_DBG(mors, "%s: Flushed %d stale TX SKBs\n", __func__, flushed);
	}

	/* Re-arm if frames still pending - the timer was not re-armed by tx_complete because it
	 * was already running when those frames arrived, so we must schedule the next check here.
	 */
	if (morse_chip_if_skbs_awaiting_tx_status(mors) > 0) {
		spin_lock_bh(&mors->stale_status.lock);
		if (mors->stale_status.enabled)
			mod_timer(&mors->stale_status.timer,
				  jiffies + msecs_to_jiffies(morse_skbq_tx_status_lifetime_ms()));
		spin_unlock_bh(&mors->stale_status.lock);
	}
}
