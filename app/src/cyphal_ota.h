/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenCyphal firmware update client (uavcan.node.ExecuteCommand.1.3 +
 * uavcan.file.Read.1.1) for STM32C552 dual-bank RWW flash updates.
 */

#ifndef APP_CYPHAL_OTA_H_
#define APP_CYPHAL_OTA_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#include "canard.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Standard OpenCyphal fixed Service-IDs */
#define CYPHAL_SERVICE_FILE_READ           408U /* uavcan.file.Read.1.1 */
#define CYPHAL_SERVICE_EXECUTE_COMMAND     435U /* uavcan.node.ExecuteCommand.1.3 */

/* uavcan.node.ExecuteCommand.1.3 standard command & status codes */
#define CYPHAL_EXEC_CMD_BEGIN_SW_UPDATE    65533U /* 0xFFFD */

#define CYPHAL_EXEC_STATUS_SUCCESS         0U
#define CYPHAL_EXEC_STATUS_FAILURE         1U
#define CYPHAL_EXEC_STATUS_NOT_AUTHORIZED  2U
#define CYPHAL_EXEC_STATUS_BAD_COMMAND     3U
#define CYPHAL_EXEC_STATUS_BAD_PARAMETER   4U
#define CYPHAL_EXEC_STATUS_BAD_STATE       5U
#define CYPHAL_EXEC_STATUS_INTERNAL_ERROR  6U

/* Wire-format extent limits (uavcan.file.Read.1.1 & ExecuteCommand.1.3) */
#define CYPHAL_OTA_PATH_MAX_LEN            255U
#define CYPHAL_OTA_EXEC_REQ_MAX_EXTENT     300U
#define CYPHAL_OTA_FILE_READ_RESP_EXTENT   300U
#define CYPHAL_OTA_FILE_CHUNK_MAX_BYTES    256U

enum cyphal_ota_state {
	CYPHAL_OTA_IDLE = 0,
	CYPHAL_OTA_FETCH_MANIFEST,
	CYPHAL_OTA_ERASING,
	CYPHAL_OTA_DOWNLOADING,
	CYPHAL_OTA_VERIFYING,
	CYPHAL_OTA_COMMITTING,
	CYPHAL_OTA_SWAPPING,
	CYPHAL_OTA_FAILED,
};

struct cyphal_ota_status {
	enum cyphal_ota_state state;
	CanardNodeID server_node_id;
	char path[CYPHAL_OTA_PATH_MAX_LEN + 1U];
	uint32_t expected_size;
	uint32_t bytes_downloaded;
	uint32_t expected_crc32;
	uint32_t fw_version;
	int last_error;
	uint32_t retries;
};

/**
 * Initialize OTA worker thread and bind to Cyphal transport lock/instance/TX queue.
 */
int cyphal_ota_init(struct k_mutex *lock,
		    struct k_sem *event_sem,
		    struct CanardInstance *ins,
		    struct CanardTxQueue *tx_queue,
		    uint64_t *tx_frames_expired);

/**
 * Handle an incoming uavcan.node.ExecuteCommand.1.3 request (caller holds cyphal_lock).
 */
void cyphal_ota_handle_exec_cmd_locked(const struct CanardRxTransfer *transfer,
				       CanardMicrosecond now_usec);

/**
 * Handle an incoming uavcan.file.Read.1.1 response (caller holds cyphal_lock).
 */
void cyphal_ota_handle_file_read_resp_locked(const struct CanardRxTransfer *transfer);

/**
 * Trigger an OTA firmware pull from a given file server node-ID and path.
 * Returns 0 if accepted, -EPERM if running slot is not confirmed, -EBUSY if active.
 */
int cyphal_ota_start_pull(CanardNodeID server_node_id, const char *path);

/**
 * Snapshot current OTA state and progress.
 */
void cyphal_ota_get_status(struct cyphal_ota_status *out);

#ifdef __cplusplus
}
#endif

#endif /* APP_CYPHAL_OTA_H_ */
