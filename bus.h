#ifndef _MORSE_BUS_H_
#define _MORSE_BUS_H_

/*
 * Copyright 2017-2022 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */
#include <linux/skbuff.h>

#include "morse.h"
#include "debug.h"

/**
 * struct morse_bus_ops - bus callback operations.
 *
 * @morse_dm_write: direct memory write.
 * @morse_dm_read: direct memory read.
 * @morse_req32_write: word memory write.
 * @morse_reg32_read: word memory read.
 * @support_auto_recovery: whether auto recovery is supported.
 *
 * This structure provides an abstract interface towards the
 * bus specific driver. For control messages to common driver
 * will assure there is only one active transaction. Unless
 * indicated otherwise these callbacks are mandatory.
 */
struct morse_bus_ops {
	int (*dm_read)(struct morse *mors, u32 addr, u8 *data, int len);
	int (*dm_write)(struct morse *mors, u32 addr, const u8 *data, int len);
	int (*reg32_read)(struct morse *mors, u32 addr, u32 *data);
	int (*reg32_write)(struct morse *mors, u32 addr, u32 data);
	int (*request_mem_access)(struct morse *mors, u32 addr, int len);
	int (*skb_tx)(struct morse *mors, struct sk_buff *skb, u8 channel);
	int (*reset)(struct morse *mors);
	int (*config_pm_flags)(struct morse *mors);
	void (*set_bus_enable)(struct morse *mors, bool enable);
	void (*config_burst_mode)(struct morse *mors, bool enable_burst);
	void (*claim)(struct morse *mors);
	void (*set_irq)(struct morse *mors, bool enable);
	void (*release)(struct morse *mors);
	unsigned int bulk_alignment;
	bool support_auto_recovery;
};

/** Default TX alignment for bus's which don't care.
 *  mac80211 will give us SKBs aligned to the 2 byte boundary, so 2 is effectively a noop
 */
#define MORSE_DEFAULT_BULK_ALIGNMENT	(2)

/**
 * morse_dm_write() - Direct memory write to the chip.
 *
 * @mors: morse chip instance
 * @addr: chip address to write to
 * @data: buffer to write from
 * @len: number of bytes to write
 *
 * Return: 0 on success, else error code.
 */
int morse_dm_write(struct morse *mors, u32 addr, const u8 *data, int len);

/**
 * morse_dm_read() - Direct memory read from the chip.
 *
 * @mors: morse chip instance
 * @addr: chip address to read from
 * @data: buffer to read into
 * @len: number of bytes to read
 *
 * Return: 0 on success, else error code.
 */
int morse_dm_read(struct morse *mors, u32 addr, u8 *data, int len);

/**
 * morse_reg32_write() - Write a 32-bit word to a chip register.
 *
 * @mors: morse chip instance
 * @addr: chip address to write to
 * @data: value to write
 *
 * Return: 0 on success, else error code.
 */
int morse_reg32_write(struct morse *mors, u32 addr, u32 data);

/**
 * morse_reg32_read() - Read a 32-bit word from a chip register.
 *
 * @mors: morse chip instance
 * @addr: chip address to read from
 * @data: filled with the value read
 *
 * Return: 0 on success, else error code.
 */
int morse_reg32_read(struct morse *mors, u32 addr, u32 *data);

static inline void morse_set_bus_enable(struct morse *mors, bool enable)
{
	mors->bus_ops->set_bus_enable(mors, enable);
}

/**
 * morse_claim_bus() - Claim the underlying bus (SDIO/SPI/USB).
 * @mors: Global morse struct
 *
 * DO NOT perform recursive locking as underlying implementation disallows this.
 */
static inline void morse_claim_bus(struct morse *mors)
{
	mors->bus_ops->claim(mors);
}

static inline void morse_release_bus(struct morse *mors)
{
	mors->bus_ops->release(mors);
}

static inline int morse_bus_reset(struct morse *mors)
{
	return mors->bus_ops->reset(mors);
}

static inline void morse_bus_set_irq(struct morse *mors, bool enable)
{
	mors->bus_ops->set_irq(mors, enable);
}

int morse_bus_test(struct morse *mors, const char *bus_name);
void morse_bus_throughput_profiler(struct morse *mors);
void morse_bus_interrupt_profiler_irq(struct morse *mors);
int morse_skb_tx(struct morse *mors, struct sk_buff *skb, u8 channel);

enum morse_host_bus_type {
	MORSE_HOST_BUS_TYPE_SDIO,
	MORSE_HOST_BUS_TYPE_SPI,
	MORSE_HOST_BUS_TYPE_USB,
};

/**
 * morse_bus_set_auto_recovery() - Enable or disable bus auto recovery.
 * @mors: Global morse struct
 * @enable: Flag for enabling or disabling
 */
void morse_bus_set_auto_recovery(struct morse *mors, bool enable);

/**
 * morse_bus_get_auto_recovery - Get auto recovery state.
 * @mors: Global morse struct
 *
 * Return: True when auto recovery is enabled
 */
bool morse_bus_get_auto_recovery(struct morse *mors);

#endif /* !_MORSE_BUS_H_ */
