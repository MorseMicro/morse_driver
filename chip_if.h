/*
 * Copyright 2022 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */
#ifndef _MORSE_CHIP_IF_H_
#define _MORSE_CHIP_IF_H_

#include <net/mac80211.h>

#include "skbq.h"
#include "pageset.h"
#include "pager_hw.h"
#include "yaps.h"
#include "yaps_hw.h"

#define MORSE_PAGER_BYPASS_TX_STATUS_FIFO_DEPTH (4)
#define MORSE_PAGER_BYPASS_CMD_RESP_FIFO_DEPTH (2)

/** Value to use when ACI is not applicable to queue lookup */
#define TX_Q_NO_ACI (-1)

enum morse_chip_if {
	MORSE_CHIP_IF_PAGESET,
	MORSE_CHIP_IF_YAPS
};

/** Event flags for talking to chip interface from skbq or pager */
enum morse_chip_if_event_flags {
	MORSE_RX_PEND,
	MORSE_PAGE_RETURN_PEND,
	MORSE_TX_COMMAND_PEND,
	MORSE_TX_BEACON_PEND,
	MORSE_TX_MGMT_PEND,
	MORSE_TX_DATA_PEND,
	MORSE_TX_PACKET_FREED_UP_PEND,
	MORSE_UPDATE_HW_CLOCK_REFERENCE,
};

struct chip_if_ops {
	/**
	 * Initialises the chip interface
	 *
	 * @mors: Morse chip struct
	 *
	 * @return: Error code
	 */
	int (*init)(struct morse *mors);

	/**
	 * Initialises the chip interface after hardware restart
	 *
	 * @mors: Morse chip struct
	 *
	 * @return: Error code
	 */
	int (*hw_restarted)(struct morse *mors);

	/**
	 * Flush all buffers that may have been cached in the chip interface.
	 *
	 * @mors: Morse chip struct
	 */
	void (*flush_cache)(struct morse *mors);

	/**
	 * Cleans up chip interface.
	 *
	 * @mors: Morse chip struct
	 */
	void (*finish)(struct morse *mors);

	/**
	 * Prepare chip interface for Linux host suspend
	 *
	 * @mors: Morse chip struct
	 */
	void (*suspend)(struct morse *mors);

	/**
	 * Linux host has resumed from suspend. Pair with @ref suspend
	 *
	 * @mors: Morse chip struct
	 */
	void (*resume)(struct morse *mors);

	/**
	 * A callback that is called when a hostsync interrupt is raised
	 * @mors: Morse object
	 * @status: Hostsync interrupt register (bitmask of hostsync IRQs)
	 *
	 * @returns 0 if successful, otherwise error code
	 */
	int (*chip_if_handle_irq)(struct morse *mors, u32 status);
};

struct morse_chip_if_state {
	enum morse_chip_if active_chip_if;
	union {
		struct {
			int pager_count;
			struct morse_pager *pagers;
			int pageset_count;
			struct morse_pageset *pagesets;
			struct morse_pageset *to_chip_pageset;
			struct morse_pageset *from_chip_pageset;
			struct {
				struct {
					u32 location;
					DECLARE_KFIFO(to_process, u32,
						      MORSE_PAGER_BYPASS_TX_STATUS_FIFO_DEPTH);
				} tx_sts;
				struct {
					u32 location;
					DECLARE_KFIFO(to_process, u32,
						      MORSE_PAGER_BYPASS_CMD_RESP_FIFO_DEPTH);
				} cmd_resp;
			} bypass;
			struct morse_pager_pkt_memory pkt_memory;
			u32 headless_cfg_addr;
		};
		struct {
			struct morse_yaps *yaps;
		};
	};

	/**
	 * Host-side SKB staging queues. Valid for as long as
	 * the chip interface state exists: initialised by morse_chip_if_skbqs_init() right
	 * after allocation and finished by morse_chip_if_skbqs_finish() right before free.
	 */
	struct {
		struct {
			/* Serializes the evaluation TXQ flow control */
			spinlock_t txq_eval_lock;
			/* Totals across qs[] */
			struct morse_skbq_group_info info;
			/* Indexed by enum ieee80211_ac_numbers */
			struct morse_skbq qs[IEEE80211_NUM_ACS];
		} data;
		struct morse_skbq beacon_q;
		struct morse_skbq mgmt_q;
		struct morse_skbq cmd_q;
	} to_chip;
	struct {
		/* Data, management, beacon, tx status and loopback frames from the chip */
		struct morse_skbq data_q;
		/* Command responses and events from the chip */
		struct morse_skbq cmd_q;
	} from_chip;

	/* See enum morse_chip_if_event_flags for values */
	unsigned long event_flags;
	bool validate_skb_checksum;
};

struct morse_chip_if_host_table {
	u32 pager_count;
	struct morse_pager_hw_entry pager_table[];
} __packed;

/**
 * morse_chip_if_skbqs_init() - Initialise the host-side SKB queues in mors->chip_if.
 *
 * @mors: Morse chip struct
 */
void morse_chip_if_skbqs_init(struct morse *mors);

/**
 * morse_chip_if_skbqs_finish() - Purge and clean up the host-side SKB queues in mors->chip_if.
 *
 * @mors: Morse chip struct
 */
void morse_chip_if_skbqs_finish(struct morse *mors);

/**
 * morse_chip_if_skbqs_show() - Print the state of the host-side SKB queues to a file.
 *
 * @mors: Morse chip struct
 * @file: File to print to
 */
void morse_chip_if_skbqs_show(struct morse *mors, struct seq_file *file);

/*
 * Queue accessors. All return NULL when the chip interface state does not exist (before the
 * chip interface init op has run or after its finish op).
 */
struct morse_skbq *morse_chip_if_data_q(struct morse *mors, int aci);
struct morse_skbq *morse_chip_if_cmd_q(struct morse *mors);
struct morse_skbq *morse_chip_if_beacon_q(struct morse *mors);
struct morse_skbq *morse_chip_if_mgmt_q(struct morse *mors);
struct morse_skbq *morse_chip_if_rx_data_q(struct morse *mors);
struct morse_skbq *morse_chip_if_rx_cmd_q(struct morse *mors);

/**
 * morse_chip_if_tx_q() - Map a to-chip SKB channel to the queue that carries it.
 *
 * @mors: Morse chip struct
 * @channel: SKB channel of the frame
 * @aci: Access category for data channels, otherwise TX_Q_NO_ACI
 *
 * Return: The queue, or NULL if the chip interface state does not exist, the channel is not a
 *         to-chip channel, or @aci is out of range for a data channel.
 */
struct morse_skbq *morse_chip_if_tx_q(struct morse *mors, enum morse_skb_channel channel, int aci);

/**
 * morse_chip_if_skbs_awaiting_enqueue() - Count SKBs across all to-chip queues that are
 * waiting to be written to the chip. Data queues are excluded while data TX is blocked.
 *
 * @mors: Morse chip struct
 *
 * Return: Number of SKBs waiting to be queued, 0 if the chip interface is not up.
 */
int morse_chip_if_skbs_awaiting_enqueue(struct morse *mors);

/**
 * morse_chip_if_skbs_awaiting_tx_status() - Count SKBs across all to-chip queues that have
 * been written to the chip and are waiting for a TX status.
 *
 * @mors: Morse chip struct
 *
 * Return: Number of SKBs waiting on a tx status report, 0 if the chip interface is not up.
 */
int morse_chip_if_skbs_awaiting_tx_status(struct morse *mors);

/**
 * morse_chip_if_flush_tx_data() - Flush the to-chip beacon, management and data queues,
 * including SKBs awaiting a TX status.
 *
 * @mors: Morse chip struct
 */
void morse_chip_if_flush_tx_data(struct morse *mors);

/**
 * morse_chip_if_flush_cmds() - Flush the to-chip command queue and any command responses
 * still queued from the chip.
 *
 * @mors: Morse chip struct
 */
void morse_chip_if_flush_cmds(struct morse *mors);

/**
 * morse_chip_if_set_max_skb_txq_len() - Raise the data TX flow control threshold.
 *
 * @new_max_txq_len: New maximum number of queued data TX SKBs. Ignored if lower than the
 *                   current value.
 */
void morse_chip_if_set_max_skb_txq_len(int new_max_txq_len);

/**
 * morse_chip_if_may_stop_tx_queues() - Stop the TX data Qs if the to-chip data queues are
 * over threshold.
 *
 * The threshold applies to the total across all data queues: max_txq_len SKBs, or, with
 * max_txq_len set to 0, within 2 KiB of MORSE_SKBQ_SIZE bytes.
 *
 * @mors: Morse chip struct
 */
void morse_chip_if_may_stop_tx_queues(struct morse *mors);

/**
 * morse_chip_if_may_wake_tx_queues() - Wake the TX data Qs if the to-chip data queues are
 * below the refill threshold.
 *
 * The threshold applies to the total across all data queues: below
 * max_txq_len - skbq_refill_margin SKBs, or, with max_txq_len set to 0, at least 5 KiB below
 * MORSE_SKBQ_SIZE bytes.
 *
 * @mors: Morse chip struct
 */
void morse_chip_if_may_wake_tx_queues(struct morse *mors);

/**
 * morse_chip_if_data_tx_budget() - Number of data frames the network stack may queue right now.
 *
 * @mors: Morse context
 *
 * With max_txq_len set to 0 the budget is the free bytes in the data SKBQs divided by
 * ETH_DATA_LEN.
 *
 * Return: Number of data frames the network stack may queue, or 0 if there is no space.
 */
int morse_chip_if_data_tx_budget(struct morse *mors);

/**
 * morse_chip_if_stale_tx_work() - Work function for mors->tx_stale_work. Drops to-chip SKBs
 * whose TX status has been outstanding for longer than tx_status_lifetime_ms.
 *
 * @work: Pointer to mors->tx_stale_work
 */
void morse_chip_if_stale_tx_work(struct work_struct *work);

#endif /* !_MORSE_CHIP_IF_H_ */
