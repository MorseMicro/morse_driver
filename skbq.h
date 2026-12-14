#ifndef _MORSE_SKBQ_H_
#define _MORSE_SKBQ_H_

/*
 * Copyright 2017-2022 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */
#include <linux/skbuff.h>
#include <linux/workqueue.h>

#include "skb_header.h"

/* Size of off-chip SKB queue */
#ifndef MORSE_SKBQ_SIZE
#define MORSE_SKBQ_SIZE			(4 * 128 * 1024)
#endif

struct morse;

/**
 * struct morse_skbq_group_info - Information shared by a group of SKBQs.
 *
 * Each member SKBQ updates these under its own lock. Readers may read them
 * without a lock.
 */
struct morse_skbq_group_info {
	/* Total number of SKBs queued across all member SKBQs */
	atomic_t queued;
	/* Total number of SKBs waiting on feedback from HW across all member SKBQs */
	atomic_t waiting_on_report;
	/* Total number of bytes stored across all member SKBQs */
	atomic_t bytes;
};

struct morse_skbq {
	/* Back reference to morse context struct */
	struct morse *mors;
	/* Lock for operating on this structure */
	spinlock_t lock;
	/* SKB sequence number used to match TX status reports from HW */
	u32 pkt_seq;
	/* Number of bytes stored in @skbq */
	u32 bytes;
	/* When set, this SKBQ is part of a group of SKBQs. Otherwise, NULL */
	struct morse_skbq_group_info *group;
	/* Queue of SKBs waiting on enqueue */
	struct sk_buff_head skbq;
	/* Queue of SKBs that have been sent to the HW but are pending feedback */
	struct sk_buff_head pending;
	/* Processes received SKBs on the host */
	struct work_struct dispatch_work;
};

/**
 * morse_skbq_purge() - Remove and free all entries in sk_buff_head queue.
 *
 * @mq The Morse SKBQ object. If non-null, the MQ will be locked prior
 *     to the purge.
 * @skbq The queue to purge.
 *
 * Return: Number of SKBs purged from the queue
 */
int morse_skbq_purge(struct morse_skbq *mq, struct sk_buff_head *skbq);

/**
 * morse_skbq_purge_unqueued() - Return TX SKBs that could not be written to the chip.
 *
 * The SKBs must still carry their Morse header and must not be on a Morse queue. mac80211
 * owned SKBs are reported as dropped to mac80211, other SKBs are freed.
 *
 * @mors: Morse device
 * @skbq: The local queue of failed SKBs to empty.
 */
void morse_skbq_purge_unqueued(struct morse *mors, struct sk_buff_head *skbq);
void morse_skbq_purge_aged(struct morse *mors, struct morse_skbq *mq);
u32 morse_skbq_space(struct morse_skbq *mq);
int morse_skbq_deq_num_items(struct morse_skbq *mq, struct sk_buff_head *skbq, int num_items);
struct sk_buff *morse_skbq_alloc_skb(struct morse_skbq *mq, unsigned int length);

/**
 * morse_skbq_set_mac80211_owned() - Mark SKB ownership for mac80211 completion handling
 * @skb: SKB to mark
 * @mac80211_owned: true if SKB is mac80211-originated
 *
 * This marker is consumed only for TX channels that report completion to mac80211
 * (data/mgmt/beacon). It must be set before calling morse_skbq_skb_tx().
 */
void morse_skbq_set_mac80211_owned(struct sk_buff *skb, bool mac80211_owned);

/**
 * morse_skbq_skb_tx() - Enqueue a skb to be passed to the chip on the given channel.
 * @mq: The Morse SKBQ.
 * @skb: The skb to enqueue.
 * @info: Per channel header information, copied into the skb header. May be NULL to zero it.
 *        The arm of the union that is populated must match @channel.
 * @channel: The skb channel. Indicates to the chip how to treat this packet.
 *
 * The skb is always consumed by this function, even if an error occurs.
 *
 * Return: error code on failure.
 */
int morse_skbq_skb_tx(struct morse_skbq *mq, struct sk_buff **skb_orig,
		      const union morse_skb_hdr_info *info,
		      enum morse_skb_channel channel);

int morse_skbq_put(struct morse_skbq *mq, struct sk_buff *skb);
int morse_skbq_enq(struct morse_skbq *mq, struct sk_buff_head *skbq);
int morse_skbq_enq_prepend(struct morse_skbq *mq, struct sk_buff_head *skbq);
int morse_skbq_tx_complete(struct morse_skbq *mq, struct sk_buff_head *skbq);
struct sk_buff *morse_skbq_tx_pending(struct morse_skbq *mq);
void morse_skbq_show(const struct morse_skbq *mq, struct seq_file *file);
void morse_skbq_init(struct morse *mors, struct morse_skbq *mq,
		     struct morse_skbq_group_info *group);
void morse_skbq_finish(struct morse_skbq *mq);
void morse_skb_remove_hdr_after_sent_to_chip(struct sk_buff *skb);

void morse_skbq_mon_dump(struct morse *mors, struct seq_file *file);

/**
 * morse_skbq_cmd_finish() - Complete a command SKB: unlink from pending and free.
 * @mq  The command queue the SKB belongs to.
 * @skb The command SKB to complete.
 *
 * Context: The MQ lock (mq->lock) must be held by the caller.
 * Return: None.
 */
void morse_skbq_cmd_finish(struct morse_skbq *mq, struct sk_buff *skb);

/**
 * @brief Flush pending and in-flight tx SKBs from the queue.
 *
 * @param mq SKB queue
 *
 * @return number of elements flushed from the queue
 */
int morse_skbq_tx_flush(struct morse_skbq *mq);

/**
 * @brief For each pending SKB in the given SKBQ, check if its
 *        tx_status_lifetime has been reached. If so, remove it from the
 *        pending queue and free appropriately.
 *
 * @param mors  Morse context
 * @param mq    SKB queue
 *
 * @return number of pending tx statuses that got removed
 */
int morse_skbq_check_for_stale_tx(struct morse *mors, struct morse_skbq *mq);

/**
 * @brief Return the number of SKBs that are buffered.
 *
 * @param mq SKB queue.
 *
 * @return number of buffered SKBs
 */
u32 morse_skbq_count(struct morse_skbq *mq);

/**
 * morse_skbq_pending_count - Checks number of SKBs pending in the skb queue.
 *
 * @mq: SKB queue.
 *
 * Return: Number of skbs pending (awaiting tx status) in the queue.
 */
u32 morse_skbq_pending_count(struct morse_skbq *mq);

/**
 * @brief Verify checksum for the SKB to catch SDIO bus read errors.
 *
 * @param data The page containing the skb to verify the checksum
 *
 * @return true if the check matches the fw calculated checksum
 */
bool morse_validate_skb_checksum(u8 *data);

u32 morse_skbq_tx_status_lifetime_ms(void);

/**
 * morse_skbq_stale_tx_status_timer_init() - Initialise stale tx status timer.
 *
 * @mors: Morse device instance.
 *
 * @return 0 on success, else error.
 */
int morse_skbq_stale_tx_status_timer_init(struct morse *mors);

/**
 * morse_skbq_stale_tx_status_timer_finish() - Deinitialise stale tx status timer.
 *
 * @mors: Morse device instance.
 *
 * @return 0 on success, else error.
 */
int morse_skbq_stale_tx_status_timer_finish(struct morse *mors);

#endif /* !_MORSE_SKBQ_H_ */
