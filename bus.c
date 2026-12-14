/*
 * Copyright 2026 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 */

#include "bus.h"
#include "debug.h"
#include "morse.h"
#include "watchdog.h"

#define MORSE_BUS_ERROR_COUNT_TO_AUTO_RECOVERY (5)

/**
 * morse_bus_process_transaction_result() - Process the result of a bus transaction.
 *
 * @mors: morse chip instance
 * @ret: result of the bus transaction, 0 on success
 *
 * This functions process the return value of bus operations and increment the consecutive
 * bus error count if the return is an error. When a bus operation return success, the counter
 * is reset back to 0.
 *
 * Once the consecutive bus error count hit MORSE_BUS_ERROR_COUNT_TO_AUTO_RECOVERY, schedule a
 * driver restart work.
 */
static void morse_bus_process_transaction_result(struct morse *mors, int ret)
{
	if (!mors->recovery.bus_auto_recovery || !mors->bus_ops->support_auto_recovery)
		return;

	if (!ret) {
		mors->recovery.bus_error_count = 0;
		return;
	}

	mors->recovery.bus_error_count++;
	MORSE_DBG_RATELIMITED(mors, "Bus error (consecutive count %u)\n",
				mors->recovery.bus_error_count);

	if (mors->recovery.bus_error_count < MORSE_BUS_ERROR_COUNT_TO_AUTO_RECOVERY)
		return;

	MORSE_ERR(mors, "%s: %u consecutive bus errors, scheduling bus auto-recovery\n",
			__func__, mors->recovery.bus_error_count);
	mors->recovery.bus_error_count = 0;
	morse_watchdog_driver_restart(mors);
}

void morse_bus_set_auto_recovery(struct morse *mors, bool enable)
{
	MORSE_DBG(mors, "%s: bus auto recovery %d -> %d", __func__,
			mors->recovery.bus_auto_recovery, enable ? 1 : 0);
	mors->recovery.bus_auto_recovery = enable;
}

bool morse_bus_get_auto_recovery(struct morse *mors)
{
	return mors->recovery.bus_auto_recovery;
}

int morse_dm_write(struct morse *mors, u32 addr, const u8 *data, int len)
{
	int ret = mors->bus_ops->request_mem_access(mors, addr, len);

	if (ret == -EACCES)
		return ret;

	if (ret)
		goto exit;

	ret = mors->bus_ops->dm_write(mors, addr, data, len);

exit:
	morse_bus_process_transaction_result(mors, ret);
	return ret;
}

int morse_dm_read(struct morse *mors, u32 addr, u8 *data, int len)
{
	int ret = mors->bus_ops->request_mem_access(mors, addr, len);

	if (ret == -EACCES)
		return ret;

	if (ret)
		goto exit;

	ret = mors->bus_ops->dm_read(mors, addr, data, len);

exit:
	morse_bus_process_transaction_result(mors, ret);
	return ret;
}

int morse_reg32_write(struct morse *mors, u32 addr, u32 data)
{
	int ret = mors->bus_ops->request_mem_access(mors, addr, 4);

	if (ret == -EACCES)
		return ret;

	if (ret)
		goto exit;

	ret = mors->bus_ops->reg32_write(mors, addr, data);

exit:
	morse_bus_process_transaction_result(mors, ret);
	return ret;
}

int morse_reg32_read(struct morse *mors, u32 addr, u32 *data)
{
	int ret = mors->bus_ops->request_mem_access(mors, addr, 4);

	if (ret == -EACCES)
		return ret;

	if (ret)
		goto exit;

	ret = mors->bus_ops->reg32_read(mors, addr, data);

exit:
	morse_bus_process_transaction_result(mors, ret);
	return ret;
}
