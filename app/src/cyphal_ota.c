/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenCyphal dual-bank RWW firmware update client.
 *
 * Implements:
 *  - uavcan.node.ExecuteCommand.1.3 (Service-ID 435, COMMAND_BEGIN_SOFTWARE_UPDATE)
 *  - uavcan.file.Read.1.1 (Service-ID 408) sequential chunk downloader
 *  - Strict plan sequence: manifest validation -> erase inactive meta first ->
 *    erase inactive app pages -> aligned 16-byte RWW streaming (no double writes) ->
 *    readback vector + CRC32 check -> write meta + commit last -> revalidate -> swap.
 */

#include "cyphal_ota.h"
#include "boot_contract.h"
#include "boot_mgr.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>

#define CYPHAL_OTA_STACK_SIZE          3072U
#define CYPHAL_OTA_THREAD_PRIORITY     10
#define CYPHAL_OTA_READ_TIMEOUT_MS     1500U
#define CYPHAL_OTA_MAX_RETRIES         5U

static struct k_mutex *ota_cyphal_lock;
static struct k_sem *ota_cyphal_event_sem;
static struct CanardInstance *ota_canard_ins;
static struct CanardTxQueue *ota_tx_queue;
static uint64_t *ota_tx_expired;

static K_MUTEX_DEFINE(ota_state_lock);
static K_SEM_DEFINE(ota_start_sem, 0, 1);
static K_SEM_DEFINE(ota_read_resp_sem, 0, 1);

static K_THREAD_STACK_DEFINE(ota_thread_stack, CYPHAL_OTA_STACK_SIZE);
static struct k_thread ota_thread_data;

static bool ota_initialized;
static struct cyphal_ota_status ota_status;
static uint8_t ota_file_read_tid;

/* Pending uavcan.file.Read response handoff between Cyphal worker & OTA thread */
struct ota_read_capture {
	bool waiting;
	CanardNodeID expected_server;
	uint8_t expected_tid;
	uint16_t file_error;
	uint16_t data_len;
	uint8_t data[CYPHAL_OTA_FILE_CHUNK_MAX_BYTES];
};

static struct ota_read_capture read_cap;

static inline CanardMicrosecond ota_now_usec(void)
{
	return (CanardMicrosecond)k_ticks_to_us_floor64(k_uptime_ticks());
}

static void ota_set_state(enum cyphal_ota_state st, int err)
{
	k_mutex_lock(&ota_state_lock, K_FOREVER);
	ota_status.state = st;
	ota_status.last_error = err;
	k_mutex_unlock(&ota_state_lock);
}

/* --------------------------------------------------------------------------
 * uavcan.file.Read.1.1 Request/Response Helper
 * -------------------------------------------------------------------------- */

static int ota_file_read_chunk(CanardNodeID server_node_id,
			       const char *path,
			       uint64_t file_offset,
			       uint8_t *out_buf,
			       size_t out_cap,
			       size_t *out_len)
{
	uint8_t req_buf[6U + CYPHAL_OTA_PATH_MAX_LEN];
	size_t path_len = strlen(path);

	if ((path_len == 0U) || (path_len > CYPHAL_OTA_PATH_MAX_LEN)) {
		return -EINVAL;
	}

	/*
	 * uavcan.file.Read.Request.1.1 serialization:
	 *   bytes 0..4: uint40 offset (little-endian)
	 *   byte  5   : uint8 path.length
	 *   bytes 6.. : path UTF-8 bytes
	 */
	req_buf[0] = (uint8_t)(file_offset & 0xFFU);
	req_buf[1] = (uint8_t)((file_offset >> 8) & 0xFFU);
	req_buf[2] = (uint8_t)((file_offset >> 16) & 0xFFU);
	req_buf[3] = (uint8_t)((file_offset >> 24) & 0xFFU);
	req_buf[4] = (uint8_t)((file_offset >> 32) & 0xFFU);
	req_buf[5] = (uint8_t)path_len;
	memcpy(&req_buf[6], path, path_len);

	for (uint32_t attempt = 0U; attempt < CYPHAL_OTA_MAX_RETRIES; attempt++) {
		struct CanardTransferMetadata meta;
		struct CanardPayload payload;
		CanardMicrosecond now;
		int32_t push_res;
		uint8_t tid;

		boot_mgr_feed_watchdog();

		k_sem_reset(&ota_read_resp_sem);

		k_mutex_lock(ota_cyphal_lock, K_FOREVER);
		tid = ota_file_read_tid;
		ota_file_read_tid = (uint8_t)((ota_file_read_tid + 1U) & CANARD_TRANSFER_ID_MAX);

		read_cap.waiting = true;
		read_cap.expected_server = server_node_id;
		read_cap.expected_tid = tid;
		read_cap.file_error = 0xFFFFU;
		read_cap.data_len = 0U;

		now = ota_now_usec();
		meta.priority = CanardPrioritySlow;
		meta.transfer_kind = CanardTransferKindRequest;
		meta.port_id = CYPHAL_SERVICE_FILE_READ;
		meta.remote_node_id = server_node_id;
		meta.transfer_id = tid;

		payload.size = 6U + path_len;
		payload.data = req_buf;

		push_res = canardTxPush(ota_tx_queue,
					ota_canard_ins,
					now + ((CanardMicrosecond)CYPHAL_OTA_READ_TIMEOUT_MS * 1000ULL),
					&meta,
					payload,
					now,
					ota_tx_expired);
		k_mutex_unlock(ota_cyphal_lock);

		if (push_res <= 0) {
			k_mutex_lock(ota_cyphal_lock, K_FOREVER);
			read_cap.waiting = false;
			k_mutex_unlock(ota_cyphal_lock);
			return -ENOMEM;
		}

		k_sem_give(ota_cyphal_event_sem);

		if (k_sem_take(&ota_read_resp_sem, K_MSEC(CYPHAL_OTA_READ_TIMEOUT_MS)) == 0) {
			uint16_t ferr;
			uint16_t dlen;

			k_mutex_lock(ota_cyphal_lock, K_FOREVER);
			ferr = read_cap.file_error;
			dlen = read_cap.data_len;
			if ((ferr == 0U) && (dlen <= out_cap) && (dlen > 0U)) {
				memcpy(out_buf, read_cap.data, dlen);
			}
			k_mutex_unlock(ota_cyphal_lock);

			if (ferr != 0U) {
				return -EIO;
			}
			if (dlen > out_cap) {
				return -EMSGSIZE;
			}
			*out_len = dlen;
			return 0;
		}

		/* Timeout -> disarm capture and retry same file_offset without touching flash */
		k_mutex_lock(ota_cyphal_lock, K_FOREVER);
		read_cap.waiting = false;
		k_mutex_unlock(ota_cyphal_lock);

		k_mutex_lock(&ota_state_lock, K_FOREVER);
		ota_status.retries++;
		k_mutex_unlock(&ota_state_lock);
	}

	return -ETIMEDOUT;
}

static int ota_fetch_exact(CanardNodeID server_node_id,
			   const char *path,
			   uint64_t start_offset,
			   uint8_t *dst,
			   size_t len)
{
	size_t got_total = 0U;

	while (got_total < len) {
		size_t chunk_len = 0U;
		uint8_t chunk[CYPHAL_OTA_FILE_CHUNK_MAX_BYTES];
		size_t to_copy;
		int err;

		err = ota_file_read_chunk(server_node_id,
					  path,
					  start_offset + got_total,
					  chunk,
					  sizeof(chunk),
					  &chunk_len);
		if (err != 0) {
			return err;
		}
		if (chunk_len == 0U) {
			return -ENODATA; /* Unexpected EOF */
		}

		to_copy = MIN(chunk_len, len - got_total);
		memcpy(dst + got_total, chunk, to_copy);
		got_total += to_copy;
	}

	return 0;
}

static bool ota_validate_manifest(const struct boot_pkg_manifest *m)
{
	uint32_t crc;

	if ((m->magic != BOOT_PKG_MAGIC) ||
	    (m->format_version != BOOT_FORMAT_VERSION_1) ||
	    (m->target_id != BOOT_TARGET_ID_STM32C552) ||
	    (m->reserved != 0UL)) {
		return false;
	}

	if ((m->image_size < BOOT_APP_MIN_SIZE) ||
	    (m->image_size > BOOT_APP_MAX_SIZE)) {
		return false;
	}

	crc = boot_mgr_crc32(m, offsetof(struct boot_pkg_manifest, manifest_crc32));
	return crc == m->manifest_crc32;
}

/* --------------------------------------------------------------------------
 * Dedicated OTA Worker Thread
 * -------------------------------------------------------------------------- */

static void ota_run_update(CanardNodeID server_node_id, const char *path)
{
	struct boot_pkg_manifest manifest;
	uint8_t chunk_buf[CYPHAL_OTA_FILE_CHUNK_MAX_BYTES];
	uint8_t prog_buf[BOOT_WRITE_BLOCK_SIZE];
	size_t prog_fill = 0U;
	uint32_t flash_off = 0U;
	uint32_t received = 0U;
	int err;

	/* Step 1: Confirmed running image + motor inhibit + supply stability */
	if (!boot_mgr_is_active_confirmed()) {
		printf("OTA: rejected - active image is not CONFIRMED\n");
		ota_set_state(CYPHAL_OTA_FAILED, -EPERM);
		return;
	}

	boot_mgr_motor_inhibit_placeholder(true);

	if (!boot_mgr_supply_stable_placeholder()) {
		printf("OTA: rejected - supply voltage unstable\n");
		ota_set_state(CYPHAL_OTA_FAILED, -EAGAIN);
		return;
	}

	/* Fetch and validate 32-byte package manifest BEFORE erasing anything */
	ota_set_state(CYPHAL_OTA_FETCH_MANIFEST, 0);
	err = ota_fetch_exact(server_node_id, path, 0ULL,
			      (uint8_t *)&manifest, sizeof(manifest));
	if (err != 0) {
		printf("OTA: manifest read failed (%d)\n", err);
		ota_set_state(CYPHAL_OTA_FAILED, err);
		return;
	}

	if (!ota_validate_manifest(&manifest)) {
		printf("OTA: manifest invalid (magic=0x%08lx target=0x%08lx size=%lu)\n",
		       (unsigned long)manifest.magic,
		       (unsigned long)manifest.target_id,
		       (unsigned long)manifest.image_size);
		ota_set_state(CYPHAL_OTA_FAILED, -EINVAL);
		return;
	}

	k_mutex_lock(&ota_state_lock, K_FOREVER);
	ota_status.expected_size = manifest.image_size;
	ota_status.expected_crc32 = manifest.image_crc32;
	ota_status.fw_version = manifest.fw_version;
	ota_status.bytes_downloaded = 0U;
	k_mutex_unlock(&ota_state_lock);

	printf("OTA: manifest OK | ver=0x%08lx size=%lu crc=0x%08lx\n",
	       (unsigned long)manifest.fw_version,
	       (unsigned long)manifest.image_size,
	       (unsigned long)manifest.image_crc32);

	/* Step 2: Erase inactive metadata FIRST, then needed inactive app pages */
	ota_set_state(CYPHAL_OTA_ERASING, 0);
	err = boot_mgr_prepare_inactive_slot(manifest.image_size);
	if (err != 0) {
		printf("OTA: inactive slot erase failed (%d)\n", err);
		ota_set_state(CYPHAL_OTA_FAILED, err);
		return;
	}

	/*
	 * Step 3: Stream uavcan.file.Read chunks monotonically from offset 32.
	 * Retries happen inside ota_file_read_chunk() before touching flash, so
	 * no 16-byte ECC block is ever programmed twice.
	 */
	ota_set_state(CYPHAL_OTA_DOWNLOADING, 0);
	while (received < manifest.image_size) {
		size_t chunk_len = 0U;
		size_t pos = 0U;
		uint64_t file_off = (uint64_t)sizeof(manifest) + (uint64_t)received;

		err = ota_file_read_chunk(server_node_id,
					  path,
					  file_off,
					  chunk_buf,
					  sizeof(chunk_buf),
					  &chunk_len);
		if (err != 0) {
			printf("OTA: read failed at offset %lu (%d)\n",
			       (unsigned long)received, err);
			ota_set_state(CYPHAL_OTA_FAILED, err);
			return;
		}
		if (chunk_len == 0U) {
			printf("OTA: unexpected EOF at %lu / %lu\n",
			       (unsigned long)received,
			       (unsigned long)manifest.image_size);
			ota_set_state(CYPHAL_OTA_FAILED, -ENODATA);
			return;
		}
		if (chunk_len > (manifest.image_size - received)) {
			printf("OTA: file larger than manifest size (%lu)\n",
			       (unsigned long)manifest.image_size);
			ota_set_state(CYPHAL_OTA_FAILED, -EFBIG);
			return;
		}

		while (pos < chunk_len) {
			size_t take = MIN(BOOT_WRITE_BLOCK_SIZE - prog_fill, chunk_len - pos);

			memcpy(prog_buf + prog_fill, chunk_buf + pos, take);
			prog_fill += take;
			pos += take;

			if (prog_fill == BOOT_WRITE_BLOCK_SIZE) {
				err = boot_mgr_write_inactive_app(flash_off,
								  prog_buf,
								  BOOT_WRITE_BLOCK_SIZE);
				if (err != 0) {
					printf("OTA: flash write failed at +0x%lx (%d)\n",
					       (unsigned long)flash_off, err);
					ota_set_state(CYPHAL_OTA_FAILED, err);
					return;
				}
				flash_off += BOOT_WRITE_BLOCK_SIZE;
				prog_fill = 0U;
			}
		}

		received += (uint32_t)chunk_len;
		k_mutex_lock(&ota_state_lock, K_FOREVER);
		ota_status.bytes_downloaded = received;
		k_mutex_unlock(&ota_state_lock);
	}

	/* Pad ONLY the final partial 16-byte block with 0xFF */
	if (prog_fill > 0U) {
		memset(prog_buf + prog_fill, 0xFF, BOOT_WRITE_BLOCK_SIZE - prog_fill);
		err = boot_mgr_write_inactive_app(flash_off, prog_buf, BOOT_WRITE_BLOCK_SIZE);
		if (err != 0) {
			printf("OTA: final tail write failed (%d)\n", err);
			ota_set_state(CYPHAL_OTA_FAILED, err);
			return;
		}
	}

	/* Verify EOF immediately follows manifest.image_size */
	{
		size_t eof_len = 0U;

		err = ota_file_read_chunk(server_node_id,
					  path,
					  (uint64_t)sizeof(manifest) + (uint64_t)manifest.image_size,
					  chunk_buf,
					  sizeof(chunk_buf),
					  &eof_len);
		if ((err != 0) || (eof_len != 0U)) {
			printf("OTA: EOF verification failed (err=%d extra=%zu)\n", err, eof_len);
			ota_set_state(CYPHAL_OTA_FAILED, -EFBIG);
			return;
		}
	}

	/* Step 4: Readback verify inactive vectors + exact-length CRC32 */
	ota_set_state(CYPHAL_OTA_VERIFYING, 0);
	err = boot_mgr_verify_inactive_app(&manifest);
	if (err != 0) {
		ota_set_state(CYPHAL_OTA_FAILED, err);
		return;
	}

	/* Step 5: Write immutable metadata, commit marker LAST, and revalidate */
	ota_set_state(CYPHAL_OTA_COMMITTING, 0);
	err = boot_mgr_commit_inactive_metadata(&manifest);
	if (err != 0) {
		printf("OTA: metadata commit failed (%d)\n", err);
		ota_set_state(CYPHAL_OTA_FAILED, err);
		return;
	}

	/* Step 6: Request explicit bank swap and reset */
	ota_set_state(CYPHAL_OTA_SWAPPING, 0);
	err = boot_mgr_activate_inactive_and_reboot();
	printf("OTA: bank swap/reboot failed (%d)\n", err);
	ota_set_state(CYPHAL_OTA_FAILED, err);
}

static void ota_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		CanardNodeID server;
		char path_copy[CYPHAL_OTA_PATH_MAX_LEN + 1U];

		k_sem_take(&ota_start_sem, K_FOREVER);

		k_mutex_lock(&ota_state_lock, K_FOREVER);
		server = ota_status.server_node_id;
		memcpy(path_copy, ota_status.path, sizeof(path_copy));
		k_mutex_unlock(&ota_state_lock);

		ota_run_update(server, path_copy);
	}
}

/* --------------------------------------------------------------------------
 * Public API & Cyphal RX Dispatch Hooks
 * -------------------------------------------------------------------------- */

int cyphal_ota_init(struct k_mutex *lock,
		    struct k_sem *event_sem,
		    struct CanardInstance *ins,
		    struct CanardTxQueue *tx_queue,
		    uint64_t *tx_frames_expired)
{
	if (ota_initialized) {
		return 0;
	}
	if ((lock == NULL) || (event_sem == NULL) ||
	    (ins == NULL) || (tx_queue == NULL) || (tx_frames_expired == NULL)) {
		return -EINVAL;
	}

	ota_cyphal_lock = lock;
	ota_cyphal_event_sem = event_sem;
	ota_canard_ins = ins;
	ota_tx_queue = tx_queue;
	ota_tx_expired = tx_frames_expired;

	memset(&ota_status, 0, sizeof(ota_status));
	ota_status.state = CYPHAL_OTA_IDLE;

	k_thread_create(&ota_thread_data,
			ota_thread_stack,
			K_THREAD_STACK_SIZEOF(ota_thread_stack),
			ota_thread_entry,
			NULL, NULL, NULL,
			CYPHAL_OTA_THREAD_PRIORITY,
			0,
			K_NO_WAIT);
	k_thread_name_set(&ota_thread_data, "cyphal_ota");

	ota_initialized = true;
	return 0;
}

static bool ota_is_busy_locked(void)
{
	return (ota_status.state != CYPHAL_OTA_IDLE) &&
	       (ota_status.state != CYPHAL_OTA_FAILED);
}

int cyphal_ota_start_pull(CanardNodeID server_node_id, const char *path)
{
	size_t path_len;

	if (!ota_initialized || (path == NULL)) {
		return -EINVAL;
	}
	path_len = strlen(path);
	if ((path_len == 0U) || (path_len > CYPHAL_OTA_PATH_MAX_LEN)) {
		return -EINVAL;
	}
	if (!boot_mgr_is_active_confirmed()) {
		return -EPERM;
	}

	k_mutex_lock(&ota_state_lock, K_FOREVER);
	if (ota_is_busy_locked()) {
		k_mutex_unlock(&ota_state_lock);
		return -EBUSY;
	}

	memset(&ota_status, 0, sizeof(ota_status));
	ota_status.state = CYPHAL_OTA_FETCH_MANIFEST;
	ota_status.server_node_id = server_node_id;
	memcpy(ota_status.path, path, path_len + 1U);
	k_mutex_unlock(&ota_state_lock);

	k_sem_give(&ota_start_sem);
	return 0;
}

void cyphal_ota_handle_exec_cmd_locked(const struct CanardRxTransfer *transfer,
				       CanardMicrosecond now_usec)
{
	const uint8_t *data = (const uint8_t *)transfer->payload.data;
	uint8_t resp_buf[7] = { 0 };
	uint8_t status = CYPHAL_EXEC_STATUS_BAD_COMMAND;
	struct CanardTransferMetadata meta;
	struct CanardPayload payload;

	if (!ota_initialized) {
		return;
	}

	/*
	 * uavcan.node.ExecuteCommand.Request.1.3:
	 *   bytes 0..1: uint16 command (LE)
	 *   byte  2   : uint8 parameter.length (0..255)
	 *   bytes 3.. : parameter bytes (UTF-8 firmware path)
	 */
	if ((data != NULL) && (transfer->payload.size >= 3U)) {
		uint16_t cmd = sys_get_le16(&data[0]);
		uint8_t param_len = data[2];

		if (cmd == CYPHAL_EXEC_CMD_BEGIN_SW_UPDATE) {
			if ((param_len == 0U) ||
			    ((size_t)param_len > (transfer->payload.size - 3U))) {
				status = CYPHAL_EXEC_STATUS_BAD_PARAMETER;
			} else {
				char path_buf[CYPHAL_OTA_PATH_MAX_LEN + 1U];
				int err;

				memcpy(path_buf, &data[3], param_len);
				path_buf[param_len] = '\0';

				err = cyphal_ota_start_pull(transfer->metadata.remote_node_id,
							    path_buf);
				if (err == 0) {
					status = CYPHAL_EXEC_STATUS_SUCCESS;
				} else if ((err == -EBUSY) || (err == -EPERM)) {
					status = CYPHAL_EXEC_STATUS_BAD_STATE;
				} else {
					status = CYPHAL_EXEC_STATUS_BAD_PARAMETER;
				}
			}
		}
	}

	resp_buf[0] = status;

	meta.priority = transfer->metadata.priority;
	meta.transfer_kind = CanardTransferKindResponse;
	meta.port_id = CYPHAL_SERVICE_EXECUTE_COMMAND;
	meta.remote_node_id = transfer->metadata.remote_node_id;
	meta.transfer_id = transfer->metadata.transfer_id;

	payload.size = sizeof(resp_buf);
	payload.data = resp_buf;

	(void)canardTxPush(ota_tx_queue,
			   ota_canard_ins,
			   now_usec + 1000000ULL,
			   &meta,
			   payload,
			   now_usec,
			   ota_tx_expired);
}

void cyphal_ota_handle_file_read_resp_locked(const struct CanardRxTransfer *transfer)
{
	const uint8_t *data = (const uint8_t *)transfer->payload.data;

	if (!read_cap.waiting) {
		return;
	}
	if ((transfer->metadata.remote_node_id != read_cap.expected_server) ||
	    (transfer->metadata.transfer_id != read_cap.expected_tid)) {
		return;
	}

	/*
	 * uavcan.file.Read.Response.1.1:
	 *   bytes 0..1: uint16 error.value (LE)
	 *   bytes 2..3: uint16 data.length (LE, 0..256)
	 *   bytes 4.. : data bytes
	 */
	if ((data == NULL) || (transfer->payload.size < 4U)) {
		read_cap.file_error = 0xFFFFU;
		read_cap.data_len = 0U;
	} else {
		uint16_t ferr = sys_get_le16(&data[0]);
		uint16_t dlen = sys_get_le16(&data[2]);

		if ((dlen > CYPHAL_OTA_FILE_CHUNK_MAX_BYTES) ||
		    ((size_t)dlen > (transfer->payload.size - 4U))) {
			read_cap.file_error = 0xFFFFU;
			read_cap.data_len = 0U;
		} else {
			read_cap.file_error = ferr;
			read_cap.data_len = dlen;
			if (dlen > 0U) {
				memcpy(read_cap.data, &data[4], dlen);
			}
		}
	}

	read_cap.waiting = false;
	k_sem_give(&ota_read_resp_sem);
}

void cyphal_ota_get_status(struct cyphal_ota_status *out)
{
	if (out == NULL) {
		return;
	}
	k_mutex_lock(&ota_state_lock, K_FOREVER);
	*out = ota_status;
	k_mutex_unlock(&ota_state_lock);
}

/* --------------------------------------------------------------------------
 * Shell Commands (`ota status`, `ota pull <server_node_id> <path>`)
 * -------------------------------------------------------------------------- */

static const char *ota_state_str(enum cyphal_ota_state st)
{
	switch (st) {
	case CYPHAL_OTA_IDLE:
		return "IDLE";
	case CYPHAL_OTA_FETCH_MANIFEST:
		return "FETCH_MANIFEST";
	case CYPHAL_OTA_ERASING:
		return "ERASING";
	case CYPHAL_OTA_DOWNLOADING:
		return "DOWNLOADING";
	case CYPHAL_OTA_VERIFYING:
		return "VERIFYING";
	case CYPHAL_OTA_COMMITTING:
		return "COMMITTING";
	case CYPHAL_OTA_SWAPPING:
		return "SWAPPING";
	case CYPHAL_OTA_FAILED:
		return "FAILED";
	default:
		return "UNKNOWN";
	}
}

static int cmd_ota_status(const struct shell *sh, size_t argc, char **argv)
{
	struct cyphal_ota_status st;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cyphal_ota_get_status(&st);
	shell_print(sh, "OTA state    : %s (last_err=%d retries=%lu)",
		    ota_state_str(st.state), st.last_error, (unsigned long)st.retries);
	shell_print(sh, "Server / Path: node=%u path=\"%s\"",
		    (unsigned int)st.server_node_id, st.path);
	shell_print(sh, "Progress     : %lu / %lu bytes | ver=0x%08lx crc=0x%08lx",
		    (unsigned long)st.bytes_downloaded,
		    (unsigned long)st.expected_size,
		    (unsigned long)st.fw_version,
		    (unsigned long)st.expected_crc32);
	return 0;
}

static int cmd_ota_pull(const struct shell *sh, size_t argc, char **argv)
{
	unsigned long node_id;
	char *endptr = NULL;
	int err;

	if (argc < 3) {
		shell_error(sh, "Usage: ota pull <server_node_id> <pkg_path>");
		return -EINVAL;
	}

	node_id = strtoul(argv[1], &endptr, 0);
	if ((endptr == argv[1]) || (*endptr != '\0') || (node_id > CANARD_NODE_ID_MAX)) {
		shell_error(sh, "Invalid server_node_id: %s", argv[1]);
		return -EINVAL;
	}

	err = cyphal_ota_start_pull((CanardNodeID)node_id, argv[2]);
	if (err != 0) {
		shell_error(sh, "Failed to start OTA pull (%d).", err);
		return err;
	}

	shell_print(sh, "Started OpenCyphal OTA pull from node %lu: \"%s\"", node_id, argv[2]);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_ota,
	SHELL_CMD(status, NULL, "Show OpenCyphal OTA update state and progress", cmd_ota_status),
	SHELL_CMD_ARG(pull, NULL, "Start OTA pull: ota pull <server_node_id> <path>",
		      cmd_ota_pull, 3, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(ota, &sub_ota, "OpenCyphal firmware update commands", NULL);
