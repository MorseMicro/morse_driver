/*
 * Copyright 2017-2024 Morse Micro
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#pragma once

#include "morse.h"

typedef int (*watchdog_callback_t)(struct morse *);

/**
 * morse_watchdog_init() - Initialize the driver's watchdog.
 *
 * @mors: morse chip instance
 */
int morse_watchdog_init(struct morse *mors);

/**
 * morse_watchdog_arm() - Enable the driver restart recovery flow.
 *
 * @mors: morse chip instance
 *
 * morse_watchdog_init() initialises the recovery work items but deliberately leaves the flow
 * disarmed. Only call this once probe has fully succeeded, so that a bus failure later in probe
 * (e.g. during hw attach or mac registration) cannot leave a driver restart queued against a
 * device that probe is about to tear down.
 */
void morse_watchdog_arm(struct morse *mors);

/**
 * morse_watchdog_disarm() - Disable the driver restart recovery flow.
 *
 * @mors: morse chip instance
 *
 * Call this first thing on driver removal, before any teardown. Removal cancels the driver
 * restart work and then keeps doing bus I/O (uaccess unregister, chip_if teardown, detach
 * trigger, bus release). Those transactions can fail, and without disarming they could queue a
 * fresh restart behind morse_mac_unregister()'s cancel_work_sync(), against a device that is
 * being freed.
 */
void morse_watchdog_disarm(struct morse *mors);

/**
 * morse_watchdog_cleanup() - Cancel an active watchdog timer and
 *                            release allocated memory.
 * @mors: The global morse config object
 *
 * Return 0 if success else error code
 */
int morse_watchdog_cleanup(struct morse *mors);

/**
 * morse_watchdog_start() - Start the watchdog timer
 *
 * @mors: The global morse config object
 *
 * Return 0 if success else error code
 */
int morse_watchdog_start(struct morse *mors);

/**
 * morse_watchdog_stop() - Stop an active watchdog timer
 *
 * @mors: The global morse config object
 *
 * Return 0 if success else error code
 */
int morse_watchdog_stop(struct morse *mors);

/**
 * morse_watchdog_refresh() - Restart a watchdog timer expiry (now + interval)
 *
 * @mors: The global morse config object
 *
 * Return 0 if success else error code
 */
int morse_watchdog_refresh(struct morse *mors);

/**
 * morse_watchdog_pause() - Temporarily pause the watchdog.
 *
 * @mors: The global morse config object
 *
 * This will suspend the watchdog timer until morse_watchdog_resume()
 * is invoked. There will be no further watchdog timeouts until the
 * watchdog is resumed. If the watchdog is stopped and restarted while
 * paused, it will still remain paused until resumed.
 *
 * Return 0 if success else error code
 */
int morse_watchdog_pause(struct morse *mors);

/**
 * morse_watchdog_resume() - Resume the watchdog, if it was paused.
 *
 * @mors: The global morse config object
 *
 * This will resume operation of the watchdog timer following
 * morse_watchdog_pause(). The watchdog timer will be scheduled
 * for (now + interval).
 *
 * Return 0 if success else error code
 */
int morse_watchdog_resume(struct morse *mors);

/**
 * morse_watchdog_get_interval() - Return a watchdog timeout interval in seconds
 *
 * @mors: The global morse config object
 *
 * Return interval (if greater than 0) else error code
 */
uint morse_watchdog_get_interval(struct morse *mors);

/**
 * morse_watchdog_restart_sync() - Restart the chip and wait for it to come back up.
 *
 * @mors: morse chip instance
 *
 * Reloads the firmware in the caller's context. The caller must hold @mors->lock. Use
 * morse_watchdog_driver_restart() unless the caller must wait for the restart to finish.
 *
 * Return: 0 on success, else a negative errno.
 */
int morse_watchdog_restart_sync(struct morse *mors);

/**
 * morse_watchdog_driver_restart() - Queue a driver restart.
 *
 * @mors: morse chip instance
 *
 * The restart is rejected, and nothing is queued, if recovery has not been armed by
 * morse_watchdog_arm(), or if a restart is already queued or running
 *
 * The `recovery.is_scheduled` is expected to be cleared:
 *   1. At the end of driver restart work when it recovered the driver
 *   2. After driver re-probe when driver restart work failed to recover and bus reset
 *      is scheduled instead.
 */
void morse_watchdog_driver_restart(struct morse *mors);

/**
 * morse_watchdog_health_check_finish() - Deinitialise the driver's healthcheck and watchdog.
 *
 * Calling this in mors->lock context may cause deadlock.
 *
 * @mors: morse chip instance
 */
void morse_watchdog_health_check_finish(struct morse *mors);
