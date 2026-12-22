/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef APP_CYPHAL_CAN_H_
#define APP_CYPHAL_CAN_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/drivers/can.h>

#include "canard.h"
#include "o1heap.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Nominal (arbitration) and data-phase bitrates for CAN-FD (96 MHz PSIK -> 0.0% SP error) */
#define CYPHAL_CAN_ARBITRATION_BITRATE 1000000U
#define CYPHAL_CAN_DATA_BITRATE        8000000U

/*
 * Enable FDCAN External Loopback mode (CCCR.TEST=1, TEST.LBCK=1, CCCR.MON=0).
 * Drives FDCAN_TX (PB9) while looping frames internally to RX and ignoring ACK errors so
 * single-node testing works without a transceiver or second CAN node.
 * Set to 0 when connecting to a multi-node CAN-FD bus via a transceiver.
 */
#define CYPHAL_CAN_DEFAULT_LOOPBACK    true

/* Local OpenCyphal v1.0 node-ID (valid range: 0..127) */
#define CYPHAL_LOCAL_NODE_ID           42U

/* OpenCyphal Subject-IDs */
#define CYPHAL_SUBJECT_HEARTBEAT       7509U /* uavcan.node.Heartbeat.1.0 */
#define CYPHAL_SUBJECT_LOOPBACK_TEST   1000U /* Single- and multi-frame CAN-FD loopback tests */
#define CYPHAL_SUBJECT_CUSTOM_MSG      1001U /* Ad-hoc / shell test messages */

/* OpenCyphal Unregulated Service-IDs (valid unregulated range: 0..255) */
#define CYPHAL_SERVICE_SHELL              200U
#define CYPHAL_SHELL_TEST_CLIENT_NODE_ID  127U

/* Single-frame CAN-FD shell service sizing (64 B CAN-FD MTU - 1 B tail = 63 B) */
#define CYPHAL_SHELL_REQ_MAX_EXTENT       63U
#define CYPHAL_SHELL_RESP_MAX_EXTENT      63U
#define CYPHAL_SHELL_HDR_SIZE             4U
#define CYPHAL_SHELL_CHUNK_TEXT_MAX       59U

/* Shell response chunk flags (byte 1 of response payload) */
#define CYPHAL_SHELL_FLAG_BUSY            (1U << 0)
#define CYPHAL_SHELL_FLAG_EOF             (1U << 1)
#define CYPHAL_SHELL_FLAG_TRUNCATED       (1U << 2)

/* Per-frame TX deadlines on canard_shell_tx_queue */
#define CYPHAL_SHELL_CHUNK_TIMEOUT_MS     500U
#define CYPHAL_SHELL_BUSY_TIMEOUT_MS      50U
#define CYPHAL_SHELL_TX_QUEUE_CAPACITY    2U

/* Maximum payload extent for test subjects */
#define CYPHAL_HEARTBEAT_PAYLOAD_SIZE  7U
#define CYPHAL_TEST_MAX_EXTENT         256U

struct cyphal_can_stats {
	uint32_t core_clock_hz;
	uint32_t arbitration_bitrate;
	uint32_t data_bitrate;
	bool loopback_mode;
	CanardNodeID node_id;

	/* Interrupt counters (updated from FDCAN ISR callbacks) */
	uint32_t tx_frames_submitted;
	uint32_t tx_complete_irqs;
	uint32_t tx_error_irqs;
	int last_tx_error;

	uint32_t rx_frame_irqs;
	uint32_t rx_fd_brs_frames;
	uint32_t rx_queue_drops;

	uint32_t state_change_irqs;
	enum can_state bus_state;
	struct can_bus_err_cnt err_cnt;

	/* Libcanard / transport counters */
	uint64_t tx_frames_expired;
	uint64_t tx_frames_failed;
	uint32_t rx_transfers_accepted;
	uint32_t rx_accept_errors;

	/* Heartbeat & loopback verification counters */
	uint32_t heartbeat_tx_count;
	uint32_t heartbeat_rx_count;
	uint32_t heartbeat_verify_errors;
	uint32_t loopback_tests_passed;
	uint32_t loopback_tests_failed;

	/* Cyphal CAN-FD Shell diagnostics */
	uint32_t shell_cmds_accepted;
	uint32_t shell_cmds_busy_rejected;
	uint32_t shell_tx_chunks_sent;
	uint32_t shell_busy_replies_sent;
	uint64_t shell_tx_frames_expired;
	uint64_t shell_tx_frames_failed;
	uint32_t shell_max_hw_in_flight;
	uint32_t shell_tests_passed;
	uint32_t shell_tests_failed;
	bool shell_busy;

	/* O1Heap diagnostics */
	O1HeapDiagnostics heap_diag;
	bool heap_invariants_ok;
};

/**
 * Initialize FDCAN1 at 1 Mbps nominal / 8 Mbps data phase, register RX/TX/error interrupts,
 * initialize O1Heap + Libcanard v4, install hardware acceptance filters, and start the
 * Cyphal transport worker thread.
 */
int cyphal_can_init(bool loopback_mode);

/**
 * Publish an OpenCyphal v1.0 message transfer over CAN-FD (64-byte MTU, BRS enabled).
 * Automatically increments *transfer_id modulo 32 on success.
 */
int cyphal_can_publish_message(CanardPortID subject_id,
			       enum CanardPriority priority,
			       uint8_t *transfer_id,
			       const void *payload,
			       size_t payload_size,
			       uint32_t timeout_ms);

/**
 * Publish a standard uavcan.node.Heartbeat.1.0 message (subject-ID 7509, 7-byte payload).
 */
int cyphal_can_publish_heartbeat(uint32_t uptime_sec,
				 uint8_t health,
				 uint8_t mode,
				 uint8_t vendor_code);

/**
 * Run the automated CAN-FD 8 Mbps loopback verification suite:
 *   1. Single-frame 7-byte uavcan.node.Heartbeat.1.0 (subject 7509)
 *   2. Single-frame 48-byte CAN-FD message (subject 1000)
 *   3. Multi-frame 150-byte CAN-FD message spanning 3x 64-byte frames (subject 1000)
 * Returns 0 if all checks pass, negative errno otherwise.
 */
int cyphal_can_run_loopback_selftest(void);

/**
 * Run the automated OpenCyphal CAN-FD Shell Service (Service-ID 200) verification suite:
 *   1. Hardware filter rejection of commands addressed to another node-ID (zero RX IRQs)
 *   2. Multi-chunk 63 B single-frame output streaming ("cyphal status")
 *   3. Large "help" streaming + mid-stream command spam ("busy" rejection) + RT sensor preemption
 *   4. Post-busy IDLE recovery + zero O1Heap memory leak verification
 * Returns 0 if all checks pass, negative errno otherwise.
 */
int cyphal_can_run_shell_loopback_selftest(void);

/**
 * Snapshot current interrupt, bus, libcanard, and O1Heap statistics.
 */
void cyphal_can_get_stats(struct cyphal_can_stats *out);

/**
 * Print a formatted status summary to the console.
 */
void cyphal_can_print_status(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_CYPHAL_CAN_H_ */
