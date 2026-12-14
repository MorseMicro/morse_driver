#ifndef _MORSE_FNO_H_
#define _MORSE_FNO_H_

/**
 *  Copyright 2026 Morse Micro
 */

#include <linux/netdevice.h>

#include "morse.h"

/**
 * morse_fno_get_vif() - Return global FNO STA vif.
 *
 * Return: FNO STA vif, or NULL.
 */
struct morse_vif *morse_fno_get_vif(void);

/**
 * morse_fno_firmware_sync() - Check if the FNO firmware is correctly running.
 *
 * @mors: morse device instance.
 * @reset_fw: reset firmware before syncing.
 *
 * Return: 0 if success, else error.
 */
int morse_fno_firmware_sync(struct morse *mors, bool reset_fw);

/**
 * morse_fno_create() - Create morse device instance for FNO STA.
 *
 * @priv_size: extra size per structure to allocate
 *
 * Return: morse device instance.
 */
struct morse *morse_fno_create(size_t priv_size);

/**
 * morse_fno_destroy() - Destroy morse device instance allocated for FNO STA.
 *
 * @mors: morse device instance to destroy.
 */
void morse_fno_destroy(struct morse *mors);

/**
 * morse_fno_register() - Register ethernet interface for FNO.
 *
 * @mors: morse device instance.
 *
 * Return: 0 if success, else error.
 */
int morse_fno_register(struct morse *mors);

/**
 * morse_fno_deinit() - Deinitialise FNO interface.
 *
 * @mors: morse device instance.
 */
void morse_fno_deinit(struct morse *mors);

/**
 * morse_fno_stop_tx_queues() - Stop TX queue for the FNO interface.
 *
 * @mors: morse device instance.
 */
void morse_fno_stop_tx_queues(struct morse *mors);

/**
 * morse_fno_stop_tx_queues() - Resume TX queue for the FNO interface.
 *
 * @mors: morse device instance.
 */
void morse_fno_wake_tx_queues(struct morse *mors);

/**
 * morse_fno_restarted() - Notify FNO device that the device restarted.
 */
void morse_fno_restarted(struct morse *mors);

/**
 * morse_fno_status_notify() - Schedule a read of the chip's FNO status word
 *
 * @mors: morse device instance.
 */
void morse_fno_status_notify(struct morse *mors);

/**
 * morse_fno_cleanup_during_restart() - Cleanup some FNO specific states during restart.
 *
 * @mors: morse device instance.
 */
void morse_fno_cleanup_during_restart(struct morse *mors);

/**
 * morse_fno_mmagic_rx() - Deliver a chip to host mmagic message to userspace.
 * Multicasts the opaque payload to the generic netlink event group.
 *
 * @mors: morse device instance.
 * @skb: SKB whose data is the mmagic payload, morse header already stripped.
 */
void morse_fno_mmagic_rx(struct morse *mors, struct sk_buff *skb);

/**
 * morse_fno_data_rx() - Handle a received 802.3 data frame.
 *
 * @mors: morse device instance.
 * @skb: received skb, header/padding already stripped. Ownership is passed to this function.
 */
void morse_fno_data_rx(struct morse *mors, struct sk_buff *skb);

#endif	/* !_MORSE_FNO_H_ */
