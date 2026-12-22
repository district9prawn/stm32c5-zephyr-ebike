/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef APP_CYPHAL_SHELL_H_
#define APP_CYPHAL_SHELL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "canard.h"
#include "cyphal_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Configure Zephyr's dummy shell backend (plain ASCII, no VT100/colors/echo) and
 * start the lowest-priority shell command executor thread.
 */
int cyphal_shell_init(struct k_mutex *lock, struct k_sem *event_sem);

/**
 * Handle an incoming CanardTransferKindRequest on CYPHAL_SERVICE_SHELL (caller holds cyphal_lock).
 * If IDLE, latches the command (no queueing) and wakes the low-priority executor thread.
 * If EXECUTING or STREAMING, drops the command and enqueues at most 1 "busy\n" frame.
 */
void cyphal_shell_handle_request_locked(const struct CanardRxTransfer *transfer,
					struct CanardTxQueue *shell_txq,
					const struct CanardInstance *ins,
					CanardMicrosecond now_usec,
					uint64_t *shell_frames_expired);

/**
 * Feed the next <= 63 B single-frame output chunk into shell_txq with a fresh per-frame
 * deadline once the RT TX queue, shell TX queue, and shell hardware TX slot are all clear
 * (caller holds cyphal_lock). Transitions STREAMING -> IDLE after the EOF chunk completes.
 */
void cyphal_shell_feed_tx_locked(struct CanardTxQueue *shell_txq,
				 const struct CanardInstance *ins,
				 size_t rt_txq_size,
				 bool shell_hw_in_flight,
				 CanardMicrosecond now_usec,
				 uint64_t *shell_frames_expired);

/**
 * Notify the shell streamer that a queued frame was accepted into an FDCAN hardware TX slot
 * (caller holds cyphal_lock).
 */
void cyphal_shell_notify_hw_submitted_locked(const struct CanardMutableFrame *frame);

/**
 * Abort an active output stream cleanly back to IDLE if its queued streaming chunk expired
 * or failed before entering hardware (caller holds cyphal_lock).
 */
void cyphal_shell_check_abort_locked(const struct CanardTxQueue *shell_txq);

/**
 * Copy shell execution and streaming counters into *out (caller holds cyphal_lock).
 */
void cyphal_shell_get_stats_locked(struct cyphal_can_stats *out);

/**
 * Return true ifsh points to Zephyr's dummy shell backend instance.
 */
bool cyphal_shell_is_dummy_backend(const struct shell *sh);

#ifdef __cplusplus
}
#endif

#endif /* APP_CYPHAL_SHELL_H_ */
