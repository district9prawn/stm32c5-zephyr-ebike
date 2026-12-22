/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "cyphal_shell.h"

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_dummy.h>
#include <zephyr/sys/util.h>

#define CYPHAL_SHELL_EXEC_STACK_SIZE 2048U
#define CYPHAL_SHELL_EXEC_PRIORITY   K_LOWEST_APPLICATION_THREAD_PRIO

enum cyphal_shell_state {
	CYPHAL_SHELL_STATE_IDLE = 0,
	CYPHAL_SHELL_STATE_EXECUTING,
	CYPHAL_SHELL_STATE_STREAMING,
};

struct cyphal_shell_ctx {
	struct k_mutex *lock;
	struct k_sem *event_sem;
	const struct shell *sh_dummy;
	bool initialized;

	enum cyphal_shell_state state;

	/* Active single-slot command context (zero queueing) */
	CanardNodeID client_node_id;
	CanardTransferID req_tid;
	char cmd_buf[CYPHAL_SHELL_REQ_MAX_EXTENT + 1U];

	/* Active output stream referencing sh_dummy->buf while STREAMING */
	const char *stream_buf;
	size_t stream_len;
	size_t stream_offset;
	uint8_t stream_seq;
	int8_t stream_ret_code;
	bool stream_truncated;
	bool stream_eof_pushed;
	bool chunk_in_sw_queue;

	/* Monotonic response transfer-ID counter per remote client node-ID */
	uint8_t resp_tid[CANARD_NODE_ID_MAX + 1U];

	/* Observable diagnostics */
	uint32_t cmds_accepted;
	uint32_t cmds_busy_rejected;
	uint32_t tx_chunks_sent;
	uint32_t busy_replies_sent;
};

static struct cyphal_shell_ctx shell_ctx;
static K_SEM_DEFINE(shell_exec_sem, 0, 1);
static K_THREAD_STACK_DEFINE(shell_exec_stack, CYPHAL_SHELL_EXEC_STACK_SIZE);
static struct k_thread shell_exec_thread_data;

static inline int8_t clamp_ret_to_i8(int rc)
{
	if (rc > INT8_MAX) {
		return INT8_MAX;
	}
	if (rc < INT8_MIN) {
		return INT8_MIN;
	}
	return (int8_t)rc;
}

static int32_t push_response_chunk_locked(struct CanardTxQueue *shell_txq,
					  const struct CanardInstance *ins,
					  CanardNodeID dst_node_id,
					  CanardTransferID req_tid,
					  uint8_t flags,
					  uint8_t seq,
					  int8_t ret_code,
					  const char *text,
					  size_t text_len,
					  CanardMicrosecond now_usec,
					  uint32_t timeout_ms,
					  uint64_t *shell_frames_expired)
{
	uint8_t frame_buf[CYPHAL_SHELL_RESP_MAX_EXTENT];
	struct CanardTransferMetadata meta;
	struct CanardPayload payload;
	CanardMicrosecond deadline;
	int32_t res;

	if (dst_node_id > CANARD_NODE_ID_MAX || text_len > CYPHAL_SHELL_CHUNK_TEXT_MAX) {
		return -CANARD_ERROR_INVALID_ARGUMENT;
	}

	frame_buf[0] = (uint8_t)(req_tid & CANARD_TRANSFER_ID_MAX);
	frame_buf[1] = flags;
	frame_buf[2] = seq;
	frame_buf[3] = (uint8_t)ret_code;

	if (text_len > 0U && text != NULL) {
		memcpy(&frame_buf[CYPHAL_SHELL_HDR_SIZE], text, text_len);
	}

	meta.priority = CanardPriorityOptional;
	meta.transfer_kind = CanardTransferKindResponse;
	meta.port_id = CYPHAL_SERVICE_SHELL;
	meta.remote_node_id = dst_node_id;
	meta.transfer_id = shell_ctx.resp_tid[dst_node_id];

	payload.size = CYPHAL_SHELL_HDR_SIZE + text_len;
	payload.data = frame_buf;

	deadline = now_usec + ((CanardMicrosecond)timeout_ms * 1000ULL);

	res = canardTxPush(shell_txq,
			   ins,
			   deadline,
			   &meta,
			   payload,
			   now_usec,
			   shell_frames_expired);
	if (res > 0) {
		shell_ctx.resp_tid[dst_node_id] =
			(uint8_t)((shell_ctx.resp_tid[dst_node_id] + 1U) & CANARD_TRANSFER_ID_MAX);
	}

	return res;
}

static void cyphal_shell_exec_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		const char *out_buf = NULL;
		size_t out_len = 0U;
		int rc = 0;

		k_sem_take(&shell_exec_sem, K_FOREVER);

		/*
		 * Execute on this lowest-priority thread WITHOUT holding cyphal_lock so
		 * real-time CAN RX/TX, heartbeats, and "busy" replies are never blocked.
		 */
		shell_backend_dummy_clear_output(shell_ctx.sh_dummy);

		if (shell_ctx.cmd_buf[0] != '\0') {
			rc = shell_execute_cmd(shell_ctx.sh_dummy, shell_ctx.cmd_buf);
			out_buf = shell_backend_dummy_get_output(shell_ctx.sh_dummy, &out_len);
		}

		k_mutex_lock(shell_ctx.lock, K_FOREVER);
		shell_ctx.stream_buf = out_buf;
		shell_ctx.stream_len = out_len;
		shell_ctx.stream_offset = 0U;
		shell_ctx.stream_seq = 0U;
		shell_ctx.stream_ret_code = clamp_ret_to_i8(rc);
		shell_ctx.stream_truncated =
			(out_len >= (CONFIG_SHELL_BACKEND_DUMMY_BUF_SIZE - 1U));
		shell_ctx.stream_eof_pushed = false;
		shell_ctx.chunk_in_sw_queue = false;
		shell_ctx.state = CYPHAL_SHELL_STATE_STREAMING;
		k_mutex_unlock(shell_ctx.lock);

		/* Wake Cyphal transport worker to begin single-frame chunk streaming */
		k_sem_give(shell_ctx.event_sem);
	}
}

int cyphal_shell_init(struct k_mutex *lock, struct k_sem *event_sem)
{
	const struct shell *sh;

	if (lock == NULL || event_sem == NULL) {
		return -EINVAL;
	}

	if (shell_ctx.initialized) {
		return -EALREADY;
	}

	sh = shell_backend_dummy_get_ptr();
	if (sh == NULL) {
		return -ENODEV;
	}

	/* Strip interactive VT100 escape codes, colors, and echo for compact CAN-FD text */
	(void)shell_echo_set(sh, false);
	(void)shell_use_colors_set(sh, false);
	(void)shell_use_vt100_set(sh, false);
	shell_backend_dummy_clear_output(sh);

	memset(&shell_ctx, 0, sizeof(shell_ctx));
	shell_ctx.lock = lock;
	shell_ctx.event_sem = event_sem;
	shell_ctx.sh_dummy = sh;
	shell_ctx.state = CYPHAL_SHELL_STATE_IDLE;
	shell_ctx.initialized = true;

	k_thread_create(&shell_exec_thread_data,
			shell_exec_stack,
			K_THREAD_STACK_SIZEOF(shell_exec_stack),
			cyphal_shell_exec_entry,
			NULL, NULL, NULL,
			CYPHAL_SHELL_EXEC_PRIORITY,
			0,
			K_NO_WAIT);
	k_thread_name_set(&shell_exec_thread_data, "cyphal_shell");

	return 0;
}

void cyphal_shell_handle_request_locked(const struct CanardRxTransfer *transfer,
					struct CanardTxQueue *shell_txq,
					const struct CanardInstance *ins,
					CanardMicrosecond now_usec,
					uint64_t *shell_frames_expired)
{
	static const char busy_msg[] = "busy\n";
	const char *raw;
	size_t copy_len;

	if (!shell_ctx.initialized || transfer == NULL || shell_txq == NULL || ins == NULL) {
		return;
	}

	if (transfer->metadata.remote_node_id > CANARD_NODE_ID_MAX) {
		return;
	}

	/* Do not queue commands: reject immediately with at most 1 queued "busy" frame */
	if (shell_ctx.state != CYPHAL_SHELL_STATE_IDLE) {
		shell_ctx.cmds_busy_rejected++;

		if (shell_txq->size == 0U) {
			int32_t res = push_response_chunk_locked(
				shell_txq,
				ins,
				transfer->metadata.remote_node_id,
				transfer->metadata.transfer_id,
				(uint8_t)(CYPHAL_SHELL_FLAG_BUSY | CYPHAL_SHELL_FLAG_EOF),
				0U,
				clamp_ret_to_i8(-EBUSY),
				busy_msg,
				sizeof(busy_msg) - 1U,
				now_usec,
				CYPHAL_SHELL_BUSY_TIMEOUT_MS,
				shell_frames_expired);
			if (res > 0) {
				shell_ctx.busy_replies_sent++;
			}
		}
		return;
	}

	/* Latch incoming command string and strip trailing NUL/CR/LF characters */
	raw = (const char *)transfer->payload.data;
	copy_len = MIN(transfer->payload.size, (size_t)CYPHAL_SHELL_REQ_MAX_EXTENT);
	if (copy_len > 0U && raw != NULL) {
		memcpy(shell_ctx.cmd_buf, raw, copy_len);
	}
	shell_ctx.cmd_buf[copy_len] = '\0';

	while (copy_len > 0U) {
		char c = shell_ctx.cmd_buf[copy_len - 1U];

		if (c == '\0' || c == '\r' || c == '\n') {
			copy_len--;
			shell_ctx.cmd_buf[copy_len] = '\0';
		} else {
			break;
		}
	}

	shell_ctx.client_node_id = transfer->metadata.remote_node_id;
	shell_ctx.req_tid = transfer->metadata.transfer_id;
	shell_ctx.state = CYPHAL_SHELL_STATE_EXECUTING;
	shell_ctx.cmds_accepted++;

	k_sem_give(&shell_exec_sem);
}

void cyphal_shell_feed_tx_locked(struct CanardTxQueue *shell_txq,
				 const struct CanardInstance *ins,
				 size_t rt_txq_size,
				 bool shell_hw_in_flight,
				 CanardMicrosecond now_usec,
				 uint64_t *shell_frames_expired)
{
	size_t rem;
	size_t chunk_len;
	bool is_eof;
	uint8_t flags;
	int8_t ret_code;
	const char *chunk_ptr;
	int32_t res;

	if (!shell_ctx.initialized || shell_ctx.state != CYPHAL_SHELL_STATE_STREAMING) {
		return;
	}

	/* Wait until any pending frame in software and the 1 hardware TX slot have cleared */
	if (shell_txq->size > 0U || shell_hw_in_flight) {
		return;
	}

	/* If the EOF chunk already drained out of both software and hardware, unlock back to IDLE */
	if (shell_ctx.stream_eof_pushed) {
		shell_ctx.state = CYPHAL_SHELL_STATE_IDLE;
		return;
	}

	/* Strictly yield to the real-time sensor TX queue until it is completely empty */
	if (rt_txq_size > 0U) {
		return;
	}

	rem = (shell_ctx.stream_offset < shell_ctx.stream_len)
		      ? (shell_ctx.stream_len - shell_ctx.stream_offset)
		      : 0U;
	chunk_len = MIN(rem, (size_t)CYPHAL_SHELL_CHUNK_TEXT_MAX);
	is_eof = ((shell_ctx.stream_offset + chunk_len) >= shell_ctx.stream_len);

	flags = is_eof ? CYPHAL_SHELL_FLAG_EOF : 0U;
	if (is_eof && shell_ctx.stream_truncated) {
		flags |= CYPHAL_SHELL_FLAG_TRUNCATED;
	}
	ret_code = is_eof ? shell_ctx.stream_ret_code : 0;
	chunk_ptr = (chunk_len > 0U && shell_ctx.stream_buf != NULL)
			    ? &shell_ctx.stream_buf[shell_ctx.stream_offset]
			    : NULL;

	res = push_response_chunk_locked(shell_txq,
					 ins,
					 shell_ctx.client_node_id,
					 shell_ctx.req_tid,
					 flags,
					 shell_ctx.stream_seq,
					 ret_code,
					 chunk_ptr,
					 chunk_len,
					 now_usec,
					 CYPHAL_SHELL_CHUNK_TIMEOUT_MS,
					 shell_frames_expired);
	if (res > 0) {
		shell_ctx.stream_offset += chunk_len;
		shell_ctx.stream_seq++;
		shell_ctx.tx_chunks_sent++;
		shell_ctx.chunk_in_sw_queue = true;
		if (is_eof) {
			shell_ctx.stream_eof_pushed = true;
		}
	} else {
		/* Unrecoverable push error (e.g. OOM): release state machine back to IDLE */
		shell_ctx.state = CYPHAL_SHELL_STATE_IDLE;
	}
}

void cyphal_shell_notify_hw_submitted_locked(const struct CanardMutableFrame *frame)
{
	const uint8_t *bytes;

	if (!shell_ctx.initialized || frame == NULL || frame->payload.data == NULL) {
		return;
	}

	bytes = (const uint8_t *)frame->payload.data;
	if (frame->payload.size >= 2U && (bytes[1] & CYPHAL_SHELL_FLAG_BUSY) == 0U) {
		shell_ctx.chunk_in_sw_queue = false;
	}
}

void cyphal_shell_check_abort_locked(const struct CanardTxQueue *shell_txq)
{
	if (!shell_ctx.initialized || shell_txq == NULL) {
		return;
	}

	/*
	 * If a streaming chunk was in shell_txq and shell_txq is now empty without
	 * notify_hw_submitted clearing chunk_in_sw_queue, the chunk expired or failed.
	 */
	if (shell_ctx.chunk_in_sw_queue && shell_txq->size == 0U) {
		shell_ctx.chunk_in_sw_queue = false;
		shell_ctx.stream_eof_pushed = false;
		shell_ctx.state = CYPHAL_SHELL_STATE_IDLE;
	}
}

void cyphal_shell_get_stats_locked(struct cyphal_can_stats *out)
{
	if (out == NULL) {
		return;
	}

	out->shell_cmds_accepted = shell_ctx.cmds_accepted;
	out->shell_cmds_busy_rejected = shell_ctx.cmds_busy_rejected;
	out->shell_tx_chunks_sent = shell_ctx.tx_chunks_sent;
	out->shell_busy_replies_sent = shell_ctx.busy_replies_sent;
	out->shell_busy = (shell_ctx.state != CYPHAL_SHELL_STATE_IDLE);
}

bool cyphal_shell_is_dummy_backend(const struct shell *sh)
{
	return (sh != NULL) && (sh == shell_backend_dummy_get_ptr());
}
