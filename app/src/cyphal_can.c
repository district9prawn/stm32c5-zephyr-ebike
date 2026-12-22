/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "cyphal_can.h"
#include "cyphal_ota.h"
#include "cyphal_shell.h"

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>

#define CYPHAL_HEAP_SIZE_BYTES   16384U
#define CYPHAL_TX_QUEUE_CAPACITY 64U
#define CYPHAL_RX_MSGQ_DEPTH     32U
#define CYPHAL_WORKER_STACK_SIZE 2048U
#define CYPHAL_WORKER_PRIORITY   5

#define CYPHAL_CAN_NODE DT_CHOSEN(zephyr_canbus)

struct cyphal_rx_msg {
	struct can_frame frame;
	CanardMicrosecond timestamp_usec;
};

/* Loopback self-test capture context (shared between worker thread and test runner) */
struct cyphal_loopback_capture {
	bool armed;
	CanardPortID expected_subject_id;
	struct CanardTransferMetadata rx_meta;
	size_t rx_payload_size;
	uint8_t rx_payload[CYPHAL_TEST_MAX_EXTENT];
	bool overflowed;
};

/* Deterministic O(1) heap arena aligned to O1HEAP_ALIGNMENT */
static uint8_t __aligned(O1HEAP_ALIGNMENT) cyphal_heap_arena[CYPHAL_HEAP_SIZE_BYTES];
static O1HeapInstance *cyphal_heap;

static const struct device *const can_dev = DEVICE_DT_GET(CYPHAL_CAN_NODE);

/* Libcanard core state (protected by cyphal_lock) */
static K_MUTEX_DEFINE(cyphal_lock);
static struct CanardInstance canard_ins;
static struct CanardTxQueue canard_tx_queue;
static struct CanardTxQueue canard_shell_tx_queue;

static struct CanardRxSubscription sub_heartbeat;
static struct CanardRxSubscription sub_loopback_test;
static struct CanardRxSubscription sub_custom_msg;
static struct CanardRxSubscription sub_shell_service;
static struct CanardRxSubscription sub_exec_cmd_service;
static struct CanardRxSubscription sub_file_read_resp;

static uint8_t heartbeat_tid;
static uint8_t test_tid;
static uint8_t custom_tid;

/* Expected last heartbeat for continuous loopback verification */
static bool last_hb_valid;
static uint8_t last_hb_tid;
static uint8_t last_hb_payload[CYPHAL_HEARTBEAT_PAYLOAD_SIZE];

/* Synchronization between ISRs and Cyphal worker thread */
K_MSGQ_DEFINE(cyphal_rx_msgq, sizeof(struct cyphal_rx_msg), CYPHAL_RX_MSGQ_DEPTH, 4);
static K_SEM_DEFINE(cyphal_event_sem, 0, K_SEM_MAX_LIMIT);
static K_SEM_DEFINE(cyphal_selftest_rx_sem, 0, 1);
static struct cyphal_loopback_capture loopback_cap;

static K_THREAD_STACK_DEFINE(cyphal_worker_stack, CYPHAL_WORKER_STACK_SIZE);
static struct k_thread cyphal_worker_thread_data;
static bool cyphal_initialized;
static bool cyphal_loopback_enabled;
static uint32_t cyphal_core_clk_hz;

/* Global observable counters (volatile/atomic for ISR safety and J-Link inspection) */
volatile uint32_t cyphal_tx_submitted_count;
volatile uint32_t cyphal_tx_complete_irq_count;
volatile uint32_t cyphal_tx_error_irq_count;
volatile int cyphal_last_tx_error;

volatile uint32_t cyphal_rx_frame_irq_count;
volatile uint32_t cyphal_rx_fd_brs_count;
volatile uint32_t cyphal_rx_queue_drop_count;

volatile uint32_t cyphal_state_change_irq_count;
volatile enum can_state cyphal_last_bus_state = CAN_STATE_STOPPED;
volatile uint8_t cyphal_last_tec;
volatile uint8_t cyphal_last_rec;

static uint64_t cyphal_tx_frames_expired;
static uint64_t cyphal_tx_frames_failed;
static uint64_t cyphal_shell_tx_frames_expired;
static uint64_t cyphal_shell_tx_frames_failed;
static atomic_t cyphal_shell_hw_in_flight = ATOMIC_INIT(0);
volatile uint32_t cyphal_shell_max_hw_in_flight;
static uint32_t cyphal_rx_transfers_accepted;
static uint32_t cyphal_rx_accept_errors;
static uint32_t cyphal_heartbeat_tx_count;
static uint32_t cyphal_heartbeat_rx_count;
static uint32_t cyphal_heartbeat_verify_errors;
static uint32_t cyphal_loopback_tests_passed;
static uint32_t cyphal_loopback_tests_failed;
static uint32_t cyphal_shell_tests_passed;
static uint32_t cyphal_shell_tests_failed;

static struct can_state_change_callback can_state_cb;

static inline CanardMicrosecond cyphal_now_usec(void)
{
	return (CanardMicrosecond)k_ticks_to_us_floor64(k_uptime_ticks());
}

/* --------------------------------------------------------------------------
 * O1Heap <-> Libcanard memory resource adapter
 * -------------------------------------------------------------------------- */

static void *cyphal_mem_alloc(void *const user_reference, const size_t size)
{
	O1HeapInstance *const heap = (O1HeapInstance *)user_reference;

	return o1heapAllocate(heap, size);
}

static void cyphal_mem_free(void *const user_reference, const size_t size, void *const pointer)
{
	O1HeapInstance *const heap = (O1HeapInstance *)user_reference;

	ARG_UNUSED(size);
	o1heapFree(heap, pointer);
}

/* --------------------------------------------------------------------------
 * FDCAN Interrupt Callbacks (executed in IRQ context!)
 * -------------------------------------------------------------------------- */

/* Fired from FDCAN1_IT1 (can_mcan_line_1_isr) on RX FIFO0 new message */
static void cyphal_can_rx_isr_cb(const struct device *dev,
				 struct can_frame *frame,
				 void *user_data)
{
	struct cyphal_rx_msg msg;

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	cyphal_rx_frame_irq_count++;

	if ((frame->flags & (CAN_FRAME_FDF | CAN_FRAME_BRS)) ==
	    (CAN_FRAME_FDF | CAN_FRAME_BRS)) {
		cyphal_rx_fd_brs_count++;
	}

	msg.frame = *frame;
	msg.timestamp_usec = cyphal_now_usec();

	if (k_msgq_put(&cyphal_rx_msgq, &msg, K_NO_WAIT) != 0) {
		cyphal_rx_queue_drop_count++;
	} else {
		k_sem_give(&cyphal_event_sem);
	}
}

/* Fired from FDCAN1_IT0 (can_mcan_line_0_isr) on TX Event FIFO completion or error */
static void cyphal_can_tx_isr_cb(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (error == 0) {
		cyphal_tx_complete_irq_count++;
	} else {
		cyphal_tx_error_irq_count++;
		cyphal_last_tx_error = error;
	}

	/* Wake worker to push any remaining frames queued in Libcanard */
	k_sem_give(&cyphal_event_sem);
}

/* Dedicated TX completion ISR callback for the 1-slot-capped low-priority shell queue */
static void cyphal_shell_tx_isr_cb(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	(void)atomic_dec(&cyphal_shell_hw_in_flight);

	if (error == 0) {
		cyphal_tx_complete_irq_count++;
	} else {
		cyphal_tx_error_irq_count++;
		cyphal_last_tx_error = error;
	}

	/* Wake worker to push the next 63 B shell chunk (or transition STREAMING -> IDLE) */
	k_sem_give(&cyphal_event_sem);
}

/* Fired from FDCAN1_IT0 (can_mcan_line_0_isr) on error warning / passive / bus-off transitions */
static void cyphal_can_state_change_isr_cb(const struct device *dev,
					   struct can_state_change_callback *cb,
					   enum can_state state,
					   struct can_bus_err_cnt err_cnt)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);

	cyphal_state_change_irq_count++;
	cyphal_last_bus_state = state;
	cyphal_last_tec = err_cnt.tx_err_cnt;
	cyphal_last_rec = err_cnt.rx_err_cnt;
}

/* --------------------------------------------------------------------------
 * Libcanard TX Frame Handler & RX Transfer Dispatch
 * -------------------------------------------------------------------------- */

static int8_t cyphal_tx_frame_handler(void *const user_reference,
				      const CanardMicrosecond deadline_usec,
				      struct CanardMutableFrame *const frame)
{
	struct can_frame zframe = { 0 };
	int err;

	ARG_UNUSED(user_reference);
	ARG_UNUSED(deadline_usec);

	if (frame->payload.size > sizeof(zframe.data)) {
		return -1;
	}

	zframe.id = frame->extended_can_id & CAN_EXT_ID_MASK;
	zframe.flags = CAN_FRAME_IDE | CAN_FRAME_FDF | CAN_FRAME_BRS;
	zframe.dlc = can_bytes_to_dlc((uint8_t)frame->payload.size);

	if (frame->payload.size > 0U && frame->payload.data != NULL) {
		memcpy(zframe.data, frame->payload.data, frame->payload.size);
	}

	err = can_send(can_dev, &zframe, K_NO_WAIT, cyphal_can_tx_isr_cb, NULL);
	if (err == 0) {
		cyphal_tx_submitted_count++;
		return 1; /* Accepted by hardware TX mailbox */
	}

	if (err == -EAGAIN) {
		return 0; /* Hardware TX mailboxes full; retry on TX-complete IRQ */
	}

	return -1; /* Unrecoverable error (e.g. bus-off / stopped) */
}

static int8_t cyphal_shell_tx_frame_handler(void *const user_reference,
					    const CanardMicrosecond deadline_usec,
					    struct CanardMutableFrame *const frame)
{
	struct can_frame zframe = { 0 };
	atomic_val_t prev;
	uint32_t cur_in_flight;
	int err;

	ARG_UNUSED(user_reference);
	ARG_UNUSED(deadline_usec);

	/*
	 * Strict priority & hardware slot cap:
	 *   1. Never submit a shell frame unless the real-time sensor TX queue is completely empty.
	 *   2. Never occupy more than 1 of the 3 FDCAN1 hardware TX slots for shell data.
	 */
	if (canard_tx_queue.size > 0U || atomic_get(&cyphal_shell_hw_in_flight) > 0) {
		return 0;
	}

	if (frame->payload.size > sizeof(zframe.data)) {
		return -1;
	}

	zframe.id = frame->extended_can_id & CAN_EXT_ID_MASK;
	zframe.flags = CAN_FRAME_IDE | CAN_FRAME_FDF | CAN_FRAME_BRS;
	zframe.dlc = can_bytes_to_dlc((uint8_t)frame->payload.size);

	if (frame->payload.size > 0U && frame->payload.data != NULL) {
		memcpy(zframe.data, frame->payload.data, frame->payload.size);
	}

	/* Increment before can_send() so an immediate TX-complete ISR preemption cannot race */
	prev = atomic_inc(&cyphal_shell_hw_in_flight);
	cur_in_flight = (uint32_t)(prev + 1);
	if (cur_in_flight > cyphal_shell_max_hw_in_flight) {
		cyphal_shell_max_hw_in_flight = cur_in_flight;
	}

	err = can_send(can_dev, &zframe, K_NO_WAIT, cyphal_shell_tx_isr_cb, NULL);
	if (err == 0) {
		cyphal_tx_submitted_count++;
		cyphal_shell_notify_hw_submitted_locked(frame);
		return 1;
	}

	(void)atomic_dec(&cyphal_shell_hw_in_flight);

	if (err == -EAGAIN) {
		return 0;
	}

	return -1;
}

static void cyphal_drain_tx_locked(void)
{
	const CanardMicrosecond now = cyphal_now_usec();

	while (canardTxPoll(&canard_tx_queue,
			    &canard_ins,
			    now,
			    NULL,
			    cyphal_tx_frame_handler,
			    &cyphal_tx_frames_expired,
			    &cyphal_tx_frames_failed) > 0) {
		/* Keep filling all 3 FDCAN TX slots with RT sensor/control frames first */
	}

	/* Feed at most 1 fresh-deadline 63 B shell chunk when RT queue & shell HW slot are clear */
	cyphal_shell_feed_tx_locked(&canard_shell_tx_queue,
				    &canard_ins,
				    canard_tx_queue.size,
				    atomic_get(&cyphal_shell_hw_in_flight) > 0,
				    now,
				    &cyphal_shell_tx_frames_expired);

	/*
	 * Always poll canard_shell_tx_queue once so expired shell frames flush even under bus
	 * congestion; cyphal_shell_tx_frame_handler submits at most 1 frame when idle.
	 */
	(void)canardTxPoll(&canard_shell_tx_queue,
			    &canard_ins,
			    now,
			    NULL,
			    cyphal_shell_tx_frame_handler,
			    &cyphal_shell_tx_frames_expired,
			    &cyphal_shell_tx_frames_failed);

	cyphal_shell_check_abort_locked(&canard_shell_tx_queue);
}

static void cyphal_handle_rx_transfer_locked(const struct CanardRxTransfer *const transfer)
{
	const uint8_t *const data = (const uint8_t *)transfer->payload.data;

	cyphal_rx_transfers_accepted++;

	/* If a loopback self-test is waiting for this subject, capture it */
	if (loopback_cap.armed &&
	    transfer->metadata.transfer_kind == CanardTransferKindMessage &&
	    transfer->metadata.port_id == loopback_cap.expected_subject_id) {
		loopback_cap.armed = false;
		loopback_cap.rx_meta = transfer->metadata;
		loopback_cap.rx_payload_size = transfer->payload.size;
		if (transfer->payload.size <= sizeof(loopback_cap.rx_payload)) {
			if (transfer->payload.size > 0U && data != NULL) {
				memcpy(loopback_cap.rx_payload, data, transfer->payload.size);
			}
			loopback_cap.overflowed = false;
		} else {
			loopback_cap.overflowed = true;
		}
		k_sem_give(&cyphal_selftest_rx_sem);
	}

	/* Continuous heartbeat loopback check */
	if (transfer->metadata.transfer_kind == CanardTransferKindMessage &&
	    transfer->metadata.port_id == CYPHAL_SUBJECT_HEARTBEAT) {
		cyphal_heartbeat_rx_count++;
		if (cyphal_loopback_enabled && last_hb_valid) {
			bool match = (transfer->metadata.remote_node_id == canard_ins.node_id) &&
				     (transfer->metadata.transfer_id == last_hb_tid) &&
				     (transfer->payload.size == CYPHAL_HEARTBEAT_PAYLOAD_SIZE) &&
				     (data != NULL) &&
				     (memcmp(data, last_hb_payload, CYPHAL_HEARTBEAT_PAYLOAD_SIZE) == 0);
			if (!match) {
				cyphal_heartbeat_verify_errors++;
			}
		}
	}

	/* Node-to-node Zephyr dummy shell service request (lowest priority, non-queued) */
	if (transfer->metadata.transfer_kind == CanardTransferKindRequest &&
	    transfer->metadata.port_id == CYPHAL_SERVICE_SHELL) {
		cyphal_shell_handle_request_locked(transfer,
						   &canard_shell_tx_queue,
						   &canard_ins,
						   cyphal_now_usec(),
						   &cyphal_shell_tx_frames_expired);
	}

	/* OpenCyphal uavcan.node.ExecuteCommand.1.3 (firmware update trigger) */
	if (transfer->metadata.transfer_kind == CanardTransferKindRequest &&
	    transfer->metadata.port_id == CYPHAL_SERVICE_EXECUTE_COMMAND) {
		cyphal_ota_handle_exec_cmd_locked(transfer, cyphal_now_usec());
	}

	/* OpenCyphal uavcan.file.Read.1.1 response (firmware chunk) */
	if (transfer->metadata.transfer_kind == CanardTransferKindResponse &&
	    transfer->metadata.port_id == CYPHAL_SERVICE_FILE_READ) {
		cyphal_ota_handle_file_read_resp_locked(transfer);
	}
}

static void cyphal_process_rx_frame_locked(const struct cyphal_rx_msg *const msg)
{
	struct CanardFrame cframe;
	struct CanardRxTransfer transfer;
	struct CanardRxSubscription *sub = NULL;
	int8_t res;

	/* OpenCyphal/CAN uses 29-bit extended data frames exclusively */
	if ((msg->frame.flags & CAN_FRAME_IDE) == 0U ||
	    (msg->frame.flags & CAN_FRAME_RTR) != 0U) {
		return;
	}

	cframe.extended_can_id = msg->frame.id & CAN_EXT_ID_MASK;
	cframe.payload.size = can_dlc_to_bytes(msg->frame.dlc);
	cframe.payload.data = msg->frame.data;

	res = canardRxAccept(&canard_ins,
			     msg->timestamp_usec,
			     &cframe,
			     0U,
			     &transfer,
			     &sub);
	if (res == 1) {
		cyphal_handle_rx_transfer_locked(&transfer);
		canard_ins.memory.deallocate(canard_ins.memory.user_reference,
					     transfer.payload.allocated_size,
					     transfer.payload.data);
	} else if (res < 0) {
		cyphal_rx_accept_errors++;
	}
}

static void cyphal_worker_entry(void *p1, void *p2, void *p3)
{
	struct cyphal_rx_msg rx_msg;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		/* Wake immediately on RX/TX IRQ or every 10 ms to expire stale TX frames */
		(void)k_sem_take(&cyphal_event_sem, K_MSEC(10));

		k_mutex_lock(&cyphal_lock, K_FOREVER);

		/* Process all queued RX frames first */
		while (k_msgq_get(&cyphal_rx_msgq, &rx_msg, K_NO_WAIT) == 0) {
			cyphal_process_rx_frame_locked(&rx_msg);
		}

		/* Drain pending Libcanard TX frames into FDCAN hardware mailboxes */
		cyphal_drain_tx_locked();

		k_mutex_unlock(&cyphal_lock);
	}
}

/* --------------------------------------------------------------------------
 * Hardware Filter & Subscription Helper
 * -------------------------------------------------------------------------- */

static int cyphal_subscribe_subject(CanardPortID subject_id,
				    size_t extent,
				    struct CanardRxSubscription *sub)
{
	struct CanardFilter cfilter;
	struct can_filter zfilter = { 0 };
	int8_t sub_res;
	int fid;

	sub_res = canardRxSubscribe(&canard_ins,
				    CanardTransferKindMessage,
				    subject_id,
				    extent,
				    CANARD_DEFAULT_TRANSFER_ID_TIMEOUT_USEC,
				    sub);
	if (sub_res < 0) {
		return -EINVAL;
	}

	cfilter = canardMakeFilterForSubject(subject_id);
	zfilter.id = cfilter.extended_can_id;
	zfilter.mask = cfilter.extended_mask;
	zfilter.flags = CAN_FILTER_IDE;

	fid = can_add_rx_filter(can_dev, cyphal_can_rx_isr_cb, NULL, &zfilter);
	if (fid < 0) {
		(void)canardRxUnsubscribe(&canard_ins, CanardTransferKindMessage, subject_id);
		return fid;
	}

	return 0;
}

static int cyphal_subscribe_service_response(CanardPortID service_id,
					     size_t extent,
					     struct CanardRxSubscription *sub)
{
	struct CanardFilter cfilter;
	struct can_filter zfilter = { 0 };
	int8_t sub_res;
	int fid;

	sub_res = canardRxSubscribe(&canard_ins,
				    CanardTransferKindResponse,
				    service_id,
				    extent,
				    CANARD_DEFAULT_TRANSFER_ID_TIMEOUT_USEC,
				    sub);
	if (sub_res < 0) {
		return -EINVAL;
	}

	/* Hardware filter matches ONLY Service responses addressed to canard_ins.node_id */
	cfilter = canardMakeFilterForService(service_id, canard_ins.node_id);
	zfilter.id = cfilter.extended_can_id;
	zfilter.mask = cfilter.extended_mask;
	zfilter.flags = CAN_FILTER_IDE;

	fid = can_add_rx_filter(can_dev, cyphal_can_rx_isr_cb, NULL, &zfilter);
	if (fid < 0) {
		(void)canardRxUnsubscribe(&canard_ins, CanardTransferKindResponse, service_id);
		return fid;
	}

	return 0;
}

static int cyphal_subscribe_service_request(CanardPortID service_id,
					    size_t extent,
					    struct CanardRxSubscription *sub)
{
	struct CanardFilter cfilter;
	struct can_filter zfilter = { 0 };
	int8_t sub_res;
	int fid;

	sub_res = canardRxSubscribe(&canard_ins,
				    CanardTransferKindRequest,
				    service_id,
				    extent,
				    CANARD_DEFAULT_TRANSFER_ID_TIMEOUT_USEC,
				    sub);
	if (sub_res < 0) {
		return -EINVAL;
	}

	/* Hardware filter matches ONLY Service frames addressed to canard_ins.node_id */
	cfilter = canardMakeFilterForService(service_id, canard_ins.node_id);
	zfilter.id = cfilter.extended_can_id;
	zfilter.mask = cfilter.extended_mask;
	zfilter.flags = CAN_FILTER_IDE;

	fid = can_add_rx_filter(can_dev, cyphal_can_rx_isr_cb, NULL, &zfilter);
	if (fid < 0) {
		(void)canardRxUnsubscribe(&canard_ins, CanardTransferKindRequest, service_id);
		return fid;
	}

	return 0;
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

int cyphal_can_init(bool loopback_mode)
{
	can_mode_t caps = 0;
	can_mode_t mode = CAN_MODE_FD;
	struct CanardMemoryResource mem_res;
	int err;

	if (cyphal_initialized) {
		return -EALREADY;
	}

	if (!device_is_ready(can_dev)) {
		printf("CYPHAL: FDCAN1 device not ready\n");
		return -ENODEV;
	}

	err = can_get_core_clock(can_dev, &cyphal_core_clk_hz);
	if (err != 0) {
		printf("CYPHAL: can_get_core_clock failed (%d)\n", err);
		return err;
	}

	err = can_get_capabilities(can_dev, &caps);
	if (err != 0 || (caps & CAN_MODE_FD) == 0U) {
		printf("CYPHAL: CAN-FD mode not supported (err=%d caps=0x%x)\n", err, caps);
		return -ENOTSUP;
	}

	if (loopback_mode) {
		if ((caps & CAN_MODE_LOOPBACK) == 0U) {
			printf("CYPHAL: CAN loopback mode not supported\n");
			return -ENOTSUP;
		}
		mode |= CAN_MODE_LOOPBACK;
	}

	/* Configure 1 Mbps nominal (arbitration) and 8 Mbps data phase bitrates */
	err = can_set_bitrate(can_dev, CYPHAL_CAN_ARBITRATION_BITRATE);
	if (err != 0) {
		printf("CYPHAL: can_set_bitrate(%u) failed (%d)\n",
		       CYPHAL_CAN_ARBITRATION_BITRATE, err);
		return err;
	}

	err = can_set_bitrate_data(can_dev, CYPHAL_CAN_DATA_BITRATE);
	if (err != 0) {
		printf("CYPHAL: can_set_bitrate_data(%u) failed (%d)\n",
		       CYPHAL_CAN_DATA_BITRATE, err);
		return err;
	}

	err = can_set_mode(can_dev, mode);
	if (err != 0) {
		printf("CYPHAL: can_set_mode(0x%x) failed (%d)\n", mode, err);
		return err;
	}

	/* Register error / bus-state change interrupt callback */
	can_init_state_change_callback(&can_state_cb, cyphal_can_state_change_isr_cb);
	err = can_add_state_change_callback(can_dev, &can_state_cb);
	if (err != 0) {
		printf("CYPHAL: can_add_state_change_callback failed (%d)\n", err);
		return err;
	}

	/* Initialize deterministic O(1) heap */
	cyphal_heap = o1heapInit(cyphal_heap_arena, sizeof(cyphal_heap_arena));
	if (cyphal_heap == NULL) {
		printf("CYPHAL: o1heapInit failed\n");
		return -ENOMEM;
	}

	mem_res.user_reference = cyphal_heap;
	mem_res.allocate = cyphal_mem_alloc;
	mem_res.deallocate = cyphal_mem_free;

	/* Initialize Libcanard v4 instance + RT TX queue + isolated Shell TX queue */
	canard_ins = canardInit(mem_res);
	canard_ins.node_id = CYPHAL_LOCAL_NODE_ID;
	canard_tx_queue = canardTxInit(CYPHAL_TX_QUEUE_CAPACITY, CANARD_MTU_CAN_FD, mem_res);
	canard_shell_tx_queue =
		canardTxInit(CYPHAL_SHELL_TX_QUEUE_CAPACITY, CANARD_MTU_CAN_FD, mem_res);

	err = cyphal_shell_init(&cyphal_lock, &cyphal_event_sem);
	if (err != 0) {
		printf("CYPHAL: cyphal_shell_init failed (%d)\n", err);
		return err;
	}

	err = cyphal_ota_init(&cyphal_lock,
			      &cyphal_event_sem,
			      &canard_ins,
			      &canard_tx_queue,
			      &cyphal_tx_frames_expired);
	if (err != 0) {
		printf("CYPHAL: cyphal_ota_init failed (%d)\n", err);
		return err;
	}

	/* Subscribe to subjects and program FDCAN hardware acceptance filters */
	err = cyphal_subscribe_subject(CYPHAL_SUBJECT_HEARTBEAT,
				       CYPHAL_HEARTBEAT_PAYLOAD_SIZE,
				       &sub_heartbeat);
	if (err != 0) {
		printf("CYPHAL: subscribe heartbeat failed (%d)\n", err);
		return err;
	}

	err = cyphal_subscribe_subject(CYPHAL_SUBJECT_LOOPBACK_TEST,
				       CYPHAL_TEST_MAX_EXTENT,
				       &sub_loopback_test);
	if (err != 0) {
		printf("CYPHAL: subscribe loopback test failed (%d)\n", err);
		return err;
	}

	err = cyphal_subscribe_subject(CYPHAL_SUBJECT_CUSTOM_MSG,
				       CYPHAL_TEST_MAX_EXTENT,
				       &sub_custom_msg);
	if (err != 0) {
		printf("CYPHAL: subscribe custom msg failed (%d)\n", err);
		return err;
	}

	err = cyphal_subscribe_service_request(CYPHAL_SERVICE_SHELL,
					       CYPHAL_SHELL_REQ_MAX_EXTENT,
					       &sub_shell_service);
	if (err != 0) {
		printf("CYPHAL: subscribe shell service failed (%d)\n", err);
		return err;
	}

	err = cyphal_subscribe_service_request(CYPHAL_SERVICE_EXECUTE_COMMAND,
					       CYPHAL_OTA_EXEC_REQ_MAX_EXTENT,
					       &sub_exec_cmd_service);
	if (err != 0) {
		printf("CYPHAL: subscribe ExecuteCommand failed (%d)\n", err);
		return err;
	}

	err = cyphal_subscribe_service_response(CYPHAL_SERVICE_FILE_READ,
						CYPHAL_OTA_FILE_READ_RESP_EXTENT,
						&sub_file_read_resp);
	if (err != 0) {
		printf("CYPHAL: subscribe file.Read response failed (%d)\n", err);
		return err;
	}

	/* Start FDCAN1 peripheral */
	err = can_start(can_dev);
	if (err != 0) {
		printf("CYPHAL: can_start failed (%d)\n", err);
		return err;
	}

	cyphal_loopback_enabled = loopback_mode;
	cyphal_last_bus_state = CAN_STATE_ERROR_ACTIVE;
	cyphal_initialized = true;

	/* Start Cyphal RX/TX transport thread */
	k_thread_create(&cyphal_worker_thread_data,
			cyphal_worker_stack,
			K_THREAD_STACK_SIZEOF(cyphal_worker_stack),
			cyphal_worker_entry,
			NULL, NULL, NULL,
			CYPHAL_WORKER_PRIORITY,
			0,
			K_NO_WAIT);
	k_thread_name_set(&cyphal_worker_thread_data, "cyphal_can");

	printf("CYPHAL: FDCAN1 ready | clk=%lu MHz | arb=%u bps | data=%u bps | mode=%s | node_id=%u\n",
	       (unsigned long)(cyphal_core_clk_hz / 1000000U),
	       CYPHAL_CAN_ARBITRATION_BITRATE,
	       CYPHAL_CAN_DATA_BITRATE,
	       loopback_mode ? "FD+EXT_LOOPBACK" : "FD_NORMAL",
	       (unsigned int)canard_ins.node_id);

	return 0;
}

int cyphal_can_publish_message(CanardPortID subject_id,
			       enum CanardPriority priority,
			       uint8_t *transfer_id,
			       const void *payload,
			       size_t payload_size,
			       uint32_t timeout_ms)
{
	struct CanardTransferMetadata meta;
	struct CanardPayload cpayload;
	CanardMicrosecond now;
	CanardMicrosecond deadline;
	int32_t res;

	if (!cyphal_initialized || transfer_id == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&cyphal_lock, K_FOREVER);

	now = cyphal_now_usec();
	deadline = now + ((CanardMicrosecond)timeout_ms * 1000ULL);

	meta.priority = priority;
	meta.transfer_kind = CanardTransferKindMessage;
	meta.port_id = subject_id;
	meta.remote_node_id = CANARD_NODE_ID_UNSET;
	meta.transfer_id = *transfer_id;

	cpayload.size = payload_size;
	cpayload.data = payload;

	res = canardTxPush(&canard_tx_queue,
			   &canard_ins,
			   deadline,
			   &meta,
			   cpayload,
			   now,
			   &cyphal_tx_frames_expired);
	if (res > 0) {
		*transfer_id = (uint8_t)((*transfer_id + 1U) & CANARD_TRANSFER_ID_MAX);
		cyphal_drain_tx_locked();
		k_sem_give(&cyphal_event_sem);
	}

	k_mutex_unlock(&cyphal_lock);

	if (res <= 0) {
		return (res == -CANARD_ERROR_OUT_OF_MEMORY) ? -ENOMEM : -EINVAL;
	}

	return 0;
}

int cyphal_can_publish_heartbeat(uint32_t uptime_sec,
				 uint8_t health,
				 uint8_t mode,
				 uint8_t vendor_code)
{
	uint8_t buf[CYPHAL_HEARTBEAT_PAYLOAD_SIZE];
	uint8_t tid_sent;
	int err;

	/* uavcan.node.Heartbeat.1.0 serialization (7 bytes, little-endian) */
	sys_put_le32(uptime_sec, &buf[0]);
	buf[4] = health;
	buf[5] = mode;
	buf[6] = vendor_code;

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	tid_sent = heartbeat_tid;
	memcpy(last_hb_payload, buf, sizeof(buf));
	last_hb_tid = tid_sent;
	last_hb_valid = true;
	k_mutex_unlock(&cyphal_lock);

	err = cyphal_can_publish_message(CYPHAL_SUBJECT_HEARTBEAT,
					 CanardPriorityNominal,
					 &heartbeat_tid,
					 buf,
					 sizeof(buf),
					 500U);
	if (err == 0) {
		cyphal_heartbeat_tx_count++;
	}

	return err;
}

/* --------------------------------------------------------------------------
 * Loopback Self-Test Verification Suite
 * -------------------------------------------------------------------------- */

static int run_single_loopback_case(const struct shell *sh,
				    const char *name,
				    CanardPortID subject_id,
				    enum CanardPriority priority,
				    uint8_t *tid_ptr,
				    const uint8_t *tx_payload,
				    size_t payload_size,
				    uint32_t expected_min_frames)
{
	uint32_t tx_irqs_before;
	uint32_t rx_irqs_before;
	uint32_t fd_brs_before;
	uint8_t expected_tid;
	struct cyphal_loopback_capture captured;
	enum can_state bus_state;
	struct can_bus_err_cnt err_cnt;
	O1HeapDiagnostics heap_diag;
	bool heap_ok;
	bool pad_zero_ok = true;
	int err;

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	k_sem_reset(&cyphal_selftest_rx_sem);
	memset(&loopback_cap, 0, sizeof(loopback_cap));
	loopback_cap.armed = true;
	loopback_cap.expected_subject_id = subject_id;
	expected_tid = *tid_ptr;
	tx_irqs_before = cyphal_tx_complete_irq_count;
	rx_irqs_before = cyphal_rx_frame_irq_count;
	fd_brs_before = cyphal_rx_fd_brs_count;
	k_mutex_unlock(&cyphal_lock);

	err = cyphal_can_publish_message(subject_id,
					 priority,
					 tid_ptr,
					 tx_payload,
					 payload_size,
					 500U);
	if (err != 0) {
		if (sh != NULL) {
			shell_error(sh, "  [FAIL] %s: publish failed (%d)", name, err);
		} else {
			printf("  [FAIL] %s: publish failed (%d)\n", name, err);
		}
		cyphal_loopback_tests_failed++;
		return err;
	}

	err = k_sem_take(&cyphal_selftest_rx_sem, K_MSEC(500));
	if (err != 0) {
		k_mutex_lock(&cyphal_lock, K_FOREVER);
		loopback_cap.armed = false;
		k_mutex_unlock(&cyphal_lock);
		if (sh != NULL) {
			shell_error(sh, "  [FAIL] %s: RX loopback timeout (tx=%lu->%lu rx=%lu->%lu)",
				    name,
				    (unsigned long)tx_irqs_before,
				    (unsigned long)cyphal_tx_complete_irq_count,
				    (unsigned long)rx_irqs_before,
				    (unsigned long)cyphal_rx_frame_irq_count);
		} else {
			printf("  [FAIL] %s: RX loopback timeout (tx=%lu->%lu rx=%lu->%lu)\n",
			       name,
			       (unsigned long)tx_irqs_before,
			       (unsigned long)cyphal_tx_complete_irq_count,
			       (unsigned long)rx_irqs_before,
			       (unsigned long)cyphal_rx_frame_irq_count);
		}
		cyphal_loopback_tests_failed++;
		return -ETIMEDOUT;
	}

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	captured = loopback_cap;
	heap_diag = o1heapGetDiagnostics(cyphal_heap);
	heap_ok = o1heapDoInvariantsHold(cyphal_heap);
	k_mutex_unlock(&cyphal_lock);

	(void)can_get_state(can_dev, &bus_state, &err_cnt);

	uint32_t tx_irqs_delta = cyphal_tx_complete_irq_count - tx_irqs_before;
	uint32_t rx_irqs_delta = cyphal_rx_frame_irq_count - rx_irqs_before;
	uint32_t fd_brs_delta = cyphal_rx_fd_brs_count - fd_brs_before;

	/*
	 * Per OpenCyphal/CAN over CAN-FD, the last frame is rounded up to the next valid
	 * CAN-FD DLC length with zero padding bytes before the tail byte (max gap 15 B).
	 */
	if (!captured.overflowed && captured.rx_payload_size >= payload_size) {
		for (size_t i = payload_size; i < captured.rx_payload_size; i++) {
			if (captured.rx_payload[i] != 0U) {
				pad_zero_ok = false;
				break;
			}
		}
	}

	if (captured.overflowed ||
	    captured.rx_meta.port_id != subject_id ||
	    captured.rx_meta.transfer_kind != CanardTransferKindMessage ||
	    captured.rx_meta.priority != priority ||
	    captured.rx_meta.remote_node_id != CYPHAL_LOCAL_NODE_ID ||
	    captured.rx_meta.transfer_id != expected_tid ||
	    captured.rx_payload_size < payload_size ||
	    (captured.rx_payload_size - payload_size) >= 16U ||
	    memcmp(captured.rx_payload, tx_payload, payload_size) != 0 ||
	    !pad_zero_ok) {
		if (sh != NULL) {
			shell_error(sh, "  [FAIL] %s: payload/meta mismatch (port=%u tid=%u/%u len=%zu/%zu pad_ok=%d)",
				    name,
				    (unsigned int)captured.rx_meta.port_id,
				    (unsigned int)captured.rx_meta.transfer_id,
				    (unsigned int)expected_tid,
				    captured.rx_payload_size,
				    payload_size,
				    pad_zero_ok ? 1 : 0);
		} else {
			printf("  [FAIL] %s: payload/meta mismatch (port=%u tid=%u/%u len=%zu/%zu pad_ok=%d)\n",
			       name,
			       (unsigned int)captured.rx_meta.port_id,
			       (unsigned int)captured.rx_meta.transfer_id,
			       (unsigned int)expected_tid,
			       captured.rx_payload_size,
			       payload_size,
			       pad_zero_ok ? 1 : 0);
		}
		cyphal_loopback_tests_failed++;
		return -EIO;
	}

	if (tx_irqs_delta < expected_min_frames ||
	    rx_irqs_delta < expected_min_frames ||
	    fd_brs_delta < expected_min_frames) {
		if (sh != NULL) {
			shell_error(sh, "  [FAIL] %s: IRQ/BRS count mismatch (tx=%lu rx=%lu fd_brs=%lu expected>=%lu)",
				    name,
				    (unsigned long)tx_irqs_delta,
				    (unsigned long)rx_irqs_delta,
				    (unsigned long)fd_brs_delta,
				    (unsigned long)expected_min_frames);
		} else {
			printf("  [FAIL] %s: IRQ/BRS count mismatch (tx=%lu rx=%lu fd_brs=%lu expected>=%lu)\n",
			       name,
			       (unsigned long)tx_irqs_delta,
			       (unsigned long)rx_irqs_delta,
			       (unsigned long)fd_brs_delta,
			       (unsigned long)expected_min_frames);
		}
		cyphal_loopback_tests_failed++;
		return -EIO;
	}

	if (bus_state != CAN_STATE_ERROR_ACTIVE ||
	    err_cnt.tx_err_cnt != 0U ||
	    err_cnt.rx_err_cnt != 0U ||
	    !heap_ok ||
	    heap_diag.oom_count != 0ULL) {
		if (sh != NULL) {
			shell_error(sh, "  [FAIL] %s: bus/heap error (state=%d tec=%u rec=%u heap_ok=%d oom=%llu)",
				    name,
				    (int)bus_state,
				    (unsigned int)err_cnt.tx_err_cnt,
				    (unsigned int)err_cnt.rx_err_cnt,
				    heap_ok ? 1 : 0,
				    (unsigned long long)heap_diag.oom_count);
		} else {
			printf("  [FAIL] %s: bus/heap error (state=%d tec=%u rec=%u heap_ok=%d oom=%llu)\n",
			       name,
			       (int)bus_state,
			       (unsigned int)err_cnt.tx_err_cnt,
			       (unsigned int)err_cnt.rx_err_cnt,
			       heap_ok ? 1 : 0,
			       (unsigned long long)heap_diag.oom_count);
		}
		cyphal_loopback_tests_failed++;
		return -EIO;
	}

	cyphal_loopback_tests_passed++;
	if (sh != NULL) {
		shell_print(sh, "  [PASS] %s: %zu B (rx %zu B, %zu pad), subj=%u, tid=%u, frames=%lu (FD+BRS 8Mbps)",
			    name,
			    payload_size,
			    captured.rx_payload_size,
			    captured.rx_payload_size - payload_size,
			    (unsigned int)subject_id,
			    (unsigned int)expected_tid,
			    (unsigned long)rx_irqs_delta);
	} else {
		printf("  [PASS] %s: %zu B (rx %zu B, %zu pad), subj=%u, tid=%u, frames=%lu (FD+BRS 8Mbps)\n",
		       name,
		       payload_size,
		       captured.rx_payload_size,
		       captured.rx_payload_size - payload_size,
		       (unsigned int)subject_id,
		       (unsigned int)expected_tid,
		       (unsigned long)rx_irqs_delta);
	}

	return 0;
}

static int run_loopback_selftest_internal(const struct shell *sh)
{
	uint8_t hb_payload[CYPHAL_HEARTBEAT_PAYLOAD_SIZE];
	uint8_t exact_fd_payload[47];
	uint8_t padded_fd_payload[50];
	uint8_t multiframe_payload[150];
	size_t heap_after_first;
	size_t heap_after_second;
	int err = 0;
	int rc;

	if (!cyphal_initialized) {
		return -ENODEV;
	}

	if (!cyphal_loopback_enabled) {
		if (sh != NULL) {
			shell_warn(sh, "CYPHAL: loopback selftest skipped (not in loopback mode)");
		} else {
			printf("CYPHAL: loopback selftest skipped (not in loopback mode)\n");
		}
		return -ENOTSUP;
	}

	if (sh == NULL) {
		printf("CYPHAL: Starting CAN-FD 1M/8M loopback self-test...\n");
	}

	/* Case 1: Single-frame 7-byte uavcan.node.Heartbeat.1.0 (exact 8B CAN-FD frame) */
	sys_put_le32((uint32_t)(k_uptime_get() / 1000LL), &hb_payload[0]);
	hb_payload[4] = 0U; /* NOMINAL */
	hb_payload[5] = 0U; /* OPERATIONAL */
	hb_payload[6] = 0xA5U;

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	memcpy(last_hb_payload, hb_payload, sizeof(hb_payload));
	last_hb_tid = heartbeat_tid;
	last_hb_valid = true;
	k_mutex_unlock(&cyphal_lock);

	rc = run_single_loopback_case(sh,
				      "Heartbeat 7B (1 FD frame)",
				      CYPHAL_SUBJECT_HEARTBEAT,
				      CanardPriorityNominal,
				      &heartbeat_tid,
				      hb_payload,
				      sizeof(hb_payload),
				      1U);
	if (rc != 0) {
		err = rc;
	}

	/* Case 2: Single-frame 47-byte CAN-FD message (exact 48B CAN-FD frame, 0 pad bytes) */
	for (size_t i = 0U; i < sizeof(exact_fd_payload); i++) {
		exact_fd_payload[i] = (uint8_t)(0x30U + i);
	}

	rc = run_single_loopback_case(sh,
				      "Single-frame 47B CAN-FD",
				      CYPHAL_SUBJECT_LOOPBACK_TEST,
				      CanardPriorityFast,
				      &test_tid,
				      exact_fd_payload,
				      sizeof(exact_fd_payload),
				      1U);
	if (rc != 0) {
		err = rc;
	}

	/* Case 3: Single-frame 50-byte CAN-FD message (64B CAN-FD frame, 13 zero-pad bytes) */
	for (size_t i = 0U; i < sizeof(padded_fd_payload); i++) {
		padded_fd_payload[i] = (uint8_t)(0xA0U ^ i);
	}

	rc = run_single_loopback_case(sh,
				      "Single-frame 50B CAN-FD (64B padded)",
				      CYPHAL_SUBJECT_LOOPBACK_TEST,
				      CanardPriorityFast,
				      &test_tid,
				      padded_fd_payload,
				      sizeof(padded_fd_payload),
				      1U);
	if (rc != 0) {
		err = rc;
	}

	/* Case 4: Multi-frame 150-byte CAN-FD message (3 frames + CRC-16-CCITT) */
	for (size_t i = 0U; i < sizeof(multiframe_payload); i++) {
		multiframe_payload[i] = (uint8_t)((i * 7U + 0x11U) & 0xFFU);
	}

	rc = run_single_loopback_case(sh,
				      "Multi-frame 150B CAN-FD (3 frames)",
				      CYPHAL_SUBJECT_LOOPBACK_TEST,
				      CanardPriorityHigh,
				      &test_tid,
				      multiframe_payload,
				      sizeof(multiframe_payload),
				      3U);
	if (rc != 0) {
		err = rc;
	}

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	heap_after_first = o1heapGetDiagnostics(cyphal_heap).allocated;
	k_mutex_unlock(&cyphal_lock);

	/* Case 5: Repeat multi-frame 150B to prove zero O1Heap memory leak in steady state */
	for (size_t i = 0U; i < sizeof(multiframe_payload); i++) {
		multiframe_payload[i] = (uint8_t)(0xFFU - (i & 0xFFU));
	}

	rc = run_single_loopback_case(sh,
				      "Multi-frame 150B leak check",
				      CYPHAL_SUBJECT_LOOPBACK_TEST,
				      CanardPriorityHigh,
				      &test_tid,
				      multiframe_payload,
				      sizeof(multiframe_payload),
				      3U);
	if (rc != 0) {
		err = rc;
	}

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	heap_after_second = o1heapGetDiagnostics(cyphal_heap).allocated;
	k_mutex_unlock(&cyphal_lock);

	if (heap_after_second != heap_after_first) {
		if (sh != NULL) {
			shell_error(sh, "  [FAIL] O1Heap leak detected: allocated %zu -> %zu B",
				    heap_after_first, heap_after_second);
		} else {
			printf("  [FAIL] O1Heap leak detected: allocated %zu -> %zu B\n",
			       heap_after_first, heap_after_second);
		}
		cyphal_loopback_tests_failed++;
		err = -ENOMEM;
	} else {
		if (sh != NULL) {
			shell_print(sh, "  [PASS] O1Heap zero-leak check: steady allocated=%zu B",
				    heap_after_second);
		} else {
			printf("  [PASS] O1Heap zero-leak check: steady allocated=%zu B\n",
			       heap_after_second);
		}
	}

	if (sh == NULL) {
		printf("CYPHAL: Loopback self-test %s (passed=%lu failed=%lu)\n",
		       (err == 0) ? "PASSED" : "FAILED",
		       (unsigned long)cyphal_loopback_tests_passed,
		       (unsigned long)cyphal_loopback_tests_failed);
	}

	return err;
}

int cyphal_can_run_loopback_selftest(void)
{
	return run_loopback_selftest_internal(NULL);
}

/* --------------------------------------------------------------------------
 * OpenCyphal CAN-FD Shell Service (Service-ID 200) Loopback Verification
 * -------------------------------------------------------------------------- */

#define CYPHAL_SHELL_TEST_RX_MSGQ_DEPTH 24U
#define CYPHAL_SHELL_TEST_BOGUS_NODE_ID 43U

K_MSGQ_DEFINE(cyphal_shell_test_rx_msgq,
	      sizeof(struct cyphal_rx_msg),
	      CYPHAL_SHELL_TEST_RX_MSGQ_DEPTH,
	      4);
static K_MUTEX_DEFINE(cyphal_shell_test_lock);
static struct CanardRxSubscription shell_test_client_sub;
static char shell_test_reasm_buf[CONFIG_SHELL_BACKEND_DUMMY_BUF_SIZE];
static volatile uint32_t shell_test_rx_irq_count;
static volatile uint32_t shell_test_rx_drop_count;

static void shell_test_client_rx_isr_cb(const struct device *dev,
					struct can_frame *frame,
					void *user_data)
{
	struct cyphal_rx_msg msg;

	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	shell_test_rx_irq_count++;
	msg.frame = *frame;
	msg.timestamp_usec = cyphal_now_usec();

	if (k_msgq_put(&cyphal_shell_test_rx_msgq, &msg, K_NO_WAIT) != 0) {
		shell_test_rx_drop_count++;
	}
}

static void shell_test_report(const struct shell *sh, bool is_err, const char *fmt, ...)
{
	char line[192];
	va_list ap;

	va_start(ap, fmt);
	(void)vsnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);

	if (sh != NULL) {
		if (is_err) {
			shell_error(sh, "%s", line);
		} else {
			shell_print(sh, "%s", line);
		}
	} else {
		printf("%s\n", line);
	}
}

static int shell_test_send_request(const struct CanardInstance *client_ins,
				   struct CanardTxQueue *client_txq,
				   CanardNodeID dst_node_id,
				   CanardTransferID req_tid,
				   const char *cmd_str)
{
	struct CanardTransferMetadata meta;
	struct CanardPayload payload;
	struct CanardTxQueueItem *item;
	struct can_frame zframe = { 0 };
	CanardMicrosecond now;
	int32_t res;

	meta.priority = CanardPriorityOptional;
	meta.transfer_kind = CanardTransferKindRequest;
	meta.port_id = CYPHAL_SERVICE_SHELL;
	meta.remote_node_id = dst_node_id;
	meta.transfer_id = (CanardTransferID)(req_tid & CANARD_TRANSFER_ID_MAX);

	payload.size = (cmd_str != NULL) ? strlen(cmd_str) : 0U;
	payload.data = cmd_str;

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	now = cyphal_now_usec();
	res = canardTxPush(client_txq,
			   client_ins,
			   now + 500000ULL,
			   &meta,
			   payload,
			   now,
			   NULL);
	if (res <= 0) {
		k_mutex_unlock(&cyphal_lock);
		return -ENOMEM;
	}

	item = canardTxPeek(client_txq);
	if (item == NULL || item->frame.payload.size > sizeof(zframe.data)) {
		if (item != NULL) {
			(void)canardTxPop(client_txq, item);
			canardTxFree(client_txq, client_ins, item);
		}
		k_mutex_unlock(&cyphal_lock);
		return -EINVAL;
	}

	zframe.id = item->frame.extended_can_id & CAN_EXT_ID_MASK;
	zframe.flags = CAN_FRAME_IDE | CAN_FRAME_FDF | CAN_FRAME_BRS;
	zframe.dlc = can_bytes_to_dlc((uint8_t)item->frame.payload.size);
	memcpy(zframe.data, item->frame.payload.data, item->frame.payload.size);

	(void)canardTxPop(client_txq, item);
	canardTxFree(client_txq, client_ins, item);
	k_mutex_unlock(&cyphal_lock);

	return can_send(can_dev, &zframe, K_MSEC(50), cyphal_can_tx_isr_cb, NULL);
}

static bool shell_test_wait_idle(uint32_t timeout_ms)
{
	int64_t deadline = k_uptime_get() + (int64_t)timeout_ms;
	struct cyphal_can_stats s;

	do {
		cyphal_can_get_stats(&s);
		if (!s.shell_busy) {
			return true;
		}
		k_msleep(1);
	} while (k_uptime_get() < deadline);

	cyphal_can_get_stats(&s);
	return !s.shell_busy;
}

static int shell_test_collect_command(struct CanardInstance *client_ins,
				      CanardTransferID expected_req_tid,
				      bool inject_spam_on_first_chunk,
				      struct CanardTxQueue *client_txq,
				      CanardTransferID spam_tid_1,
				      CanardTransferID spam_tid_2,
				      size_t *out_chunks,
				      size_t *out_text_len,
				      int8_t *out_ret_code,
				      uint32_t *out_busy_replies)
{
	int64_t deadline = k_uptime_get() + 1500LL;
	uint8_t expected_seq = 0U;
	bool got_eof = false;
	bool spam_injected = false;
	size_t text_pos = 0U;
	size_t chunk_cnt = 0U;
	uint32_t busy_cnt = 0U;
	int8_t final_rc = 0;

	shell_test_reasm_buf[0] = '\0';

	while (k_uptime_get() < deadline) {
		struct cyphal_rx_msg rx_msg;
		struct CanardFrame cframe;
		struct CanardRxTransfer transfer;
		struct CanardRxSubscription *sub = NULL;
		k_timeout_t wait_t = got_eof ? K_MSEC(5) : K_MSEC(100);
		int8_t res;

		if (k_msgq_get(&cyphal_shell_test_rx_msgq, &rx_msg, wait_t) != 0) {
			if (got_eof) {
				break;
			}
			continue;
		}

		if ((rx_msg.frame.flags & CAN_FRAME_IDE) == 0U ||
		    (rx_msg.frame.flags & CAN_FRAME_RTR) != 0U) {
			continue;
		}

		cframe.extended_can_id = rx_msg.frame.id & CAN_EXT_ID_MASK;
		cframe.payload.size = can_dlc_to_bytes(rx_msg.frame.dlc);
		cframe.payload.data = rx_msg.frame.data;

		k_mutex_lock(&cyphal_lock, K_FOREVER);
		res = canardRxAccept(client_ins,
				     rx_msg.timestamp_usec,
				     &cframe,
				     0U,
				     &transfer,
				     &sub);
		k_mutex_unlock(&cyphal_lock);

		if (res < 0) {
			return -EIO;
		}
		if (res != 1) {
			continue;
		}

		/* Every response chunk must be single-frame (<= 63 B) at lowest priority (7) */
		const uint8_t *bytes = (const uint8_t *)transfer.payload.data;
		size_t plen = transfer.payload.size;
		bool meta_ok = (transfer.metadata.transfer_kind == CanardTransferKindResponse) &&
			       (transfer.metadata.port_id == CYPHAL_SERVICE_SHELL) &&
			       (transfer.metadata.remote_node_id == CYPHAL_LOCAL_NODE_ID) &&
			       (transfer.metadata.priority == CanardPriorityOptional) &&
			       (bytes != NULL) &&
			       (plen >= CYPHAL_SHELL_HDR_SIZE) &&
			       (plen <= CYPHAL_SHELL_RESP_MAX_EXTENT);

		uint8_t rx_req_tid = meta_ok ? bytes[0] : 0xFFU;
		uint8_t flags = meta_ok ? bytes[1] : 0U;
		uint8_t seq = meta_ok ? bytes[2] : 0U;
		int8_t rc = meta_ok ? (int8_t)bytes[3] : 0;
		size_t tlen = meta_ok ? (plen - CYPHAL_SHELL_HDR_SIZE) : 0U;

		/* Note: CAN-FD DLC rounding pads 49..63 B frames up to 64 B with trailing NULs */
		if (meta_ok && tlen > 0U) {
			while (tlen > 0U && bytes[CYPHAL_SHELL_HDR_SIZE + tlen - 1U] == '\0') {
				tlen--;
			}
		}

		if (!meta_ok) {
			k_mutex_lock(&cyphal_lock, K_FOREVER);
			client_ins->memory.deallocate(client_ins->memory.user_reference,
						      transfer.payload.allocated_size,
						      transfer.payload.data);
			k_mutex_unlock(&cyphal_lock);
			return -EBADMSG;
		}

		if ((flags & CYPHAL_SHELL_FLAG_BUSY) != 0U) {
			bool busy_ok = ((rx_req_tid == spam_tid_1) || (rx_req_tid == spam_tid_2)) &&
				       ((flags & CYPHAL_SHELL_FLAG_EOF) != 0U) &&
				       (rc == (int8_t)(-EBUSY)) &&
				       (tlen == 5U) &&
				       (memcmp(&bytes[CYPHAL_SHELL_HDR_SIZE], "busy\n", 5U) == 0);

			k_mutex_lock(&cyphal_lock, K_FOREVER);
			client_ins->memory.deallocate(client_ins->memory.user_reference,
						      transfer.payload.allocated_size,
						      transfer.payload.data);
			k_mutex_unlock(&cyphal_lock);

			if (!busy_ok) {
				return -EPROTO;
			}
			busy_cnt++;
			continue;
		}

		if (rx_req_tid != (expected_req_tid & CANARD_TRANSFER_ID_MAX) ||
		    seq != expected_seq ||
		    got_eof) {
			k_mutex_lock(&cyphal_lock, K_FOREVER);
			client_ins->memory.deallocate(client_ins->memory.user_reference,
						      transfer.payload.allocated_size,
						      transfer.payload.data);
			k_mutex_unlock(&cyphal_lock);
			return -EPROTO;
		}

		if (tlen > 0U && (text_pos + tlen) < sizeof(shell_test_reasm_buf)) {
			memcpy(&shell_test_reasm_buf[text_pos],
			       &bytes[CYPHAL_SHELL_HDR_SIZE],
			       tlen);
			text_pos += tlen;
			shell_test_reasm_buf[text_pos] = '\0';
		}

		k_mutex_lock(&cyphal_lock, K_FOREVER);
		client_ins->memory.deallocate(client_ins->memory.user_reference,
					      transfer.payload.allocated_size,
					      transfer.payload.data);
		k_mutex_unlock(&cyphal_lock);

		expected_seq++;
		chunk_cnt++;

		if ((flags & CYPHAL_SHELL_FLAG_EOF) != 0U) {
			final_rc = rc;
			got_eof = true;
			if (!inject_spam_on_first_chunk || busy_cnt > 0U) {
				/* Drain any trailing frame briefly on next loop iteration */
			}
		} else if (inject_spam_on_first_chunk && !spam_injected && chunk_cnt == 1U) {
			static const uint8_t rt_sensor_sample[24] = {
				0x10, 0x20, 0x30, 0x40, 0x55, 0xAA, 0x11, 0x22,
				0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0x00,
				0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE, 0xBA, 0xBE
			};

			spam_injected = true;

			/* 1. Inject 2 back-to-back CLI spam commands while "help" is mid-stream */
			if (shell_test_send_request(client_ins, client_txq,
						    CYPHAL_LOCAL_NODE_ID,
						    spam_tid_1, "cyphal status") != 0 ||
			    shell_test_send_request(client_ins, client_txq,
						    CYPHAL_LOCAL_NODE_ID,
						    spam_tid_2, "help") != 0) {
				return -EIO;
			}

			/* 2. Inject 3 high-priority RT sensor messages to preempt shell chunks */
			for (int i = 0; i < 3; i++) {
				if (cyphal_can_publish_message(CYPHAL_SUBJECT_CUSTOM_MSG,
							       CanardPriorityFast,
							       &custom_tid,
							       rt_sensor_sample,
							       sizeof(rt_sensor_sample),
							       200U) != 0) {
					return -EIO;
				}
			}
		}
	}

	if (!got_eof) {
		return -ETIMEDOUT;
	}

	if (out_chunks != NULL) {
		*out_chunks = chunk_cnt;
	}
	if (out_text_len != NULL) {
		*out_text_len = text_pos;
	}
	if (out_ret_code != NULL) {
		*out_ret_code = final_rc;
	}
	if (out_busy_replies != NULL) {
		*out_busy_replies = busy_cnt;
	}

	return 0;
}

static int run_shell_loopback_selftest_internal(const struct shell *sh)
{
	struct CanardMemoryResource mem_res;
	struct CanardInstance client_ins;
	struct CanardTxQueue client_txq;
	struct CanardFilter cfilter;
	struct can_filter zfilter = { 0 };
	struct cyphal_can_stats st_before;
	struct cyphal_can_stats st_after;
	size_t heap_baseline = 0U;
	size_t heap_final = 0U;
	size_t chunks = 0U;
	size_t text_len = 0U;
	int8_t cmd_rc = 0;
	uint32_t busy_rx = 0U;
	int client_fid = -1;
	bool client_subscribed = false;
	int err = 0;
	int rc;

	if (!cyphal_initialized) {
		return -ENODEV;
	}

	if (cyphal_shell_is_dummy_backend(sh)) {
		shell_warn(sh, "Cannot run shell_test recursively from inside the CAN-FD shell");
		return -EBUSY;
	}

	if (!cyphal_loopback_enabled) {
		shell_test_report(sh, true,
				  "CYPHAL: shell selftest skipped (not in loopback mode)");
		return -ENOTSUP;
	}

	k_mutex_lock(&cyphal_shell_test_lock, K_FOREVER);

	if (sh == NULL) {
		printf("CYPHAL: Starting CAN-FD Shell Service (svc=%u) self-test...\n",
		       CYPHAL_SERVICE_SHELL);
	}

	if (!shell_test_wait_idle(100U)) {
		shell_test_report(sh, true, "  [FAIL] Shell not IDLE before self-test");
		cyphal_shell_tests_failed++;
		k_mutex_unlock(&cyphal_shell_test_lock);
		return -EBUSY;
	}

	k_msgq_purge(&cyphal_shell_test_rx_msgq);
	shell_test_rx_drop_count = 0U;

	mem_res.user_reference = cyphal_heap;
	mem_res.allocate = cyphal_mem_alloc;
	mem_res.deallocate = cyphal_mem_free;

	client_ins = canardInit(mem_res);
	client_ins.node_id = CYPHAL_SHELL_TEST_CLIENT_NODE_ID;
	client_txq = canardTxInit(4U, CANARD_MTU_CAN_FD, mem_res);

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	if (canardRxSubscribe(&client_ins,
			      CanardTransferKindResponse,
			      CYPHAL_SERVICE_SHELL,
			      CYPHAL_SHELL_RESP_MAX_EXTENT,
			      CANARD_DEFAULT_TRANSFER_ID_TIMEOUT_USEC,
			      &shell_test_client_sub) < 0) {
		k_mutex_unlock(&cyphal_lock);
		cyphal_shell_tests_failed++;
		k_mutex_unlock(&cyphal_shell_test_lock);
		return -EINVAL;
	}
	client_subscribed = true;
	k_mutex_unlock(&cyphal_lock);

	cfilter = canardMakeFilterForService(CYPHAL_SERVICE_SHELL,
					     CYPHAL_SHELL_TEST_CLIENT_NODE_ID);
	zfilter.id = cfilter.extended_can_id;
	zfilter.mask = cfilter.extended_mask;
	zfilter.flags = CAN_FILTER_IDE;

	client_fid = can_add_rx_filter(can_dev, shell_test_client_rx_isr_cb, NULL, &zfilter);
	if (client_fid < 0) {
		shell_test_report(sh, true, "  [FAIL] add test client filter failed (%d)",
				  client_fid);
		cyphal_shell_tests_failed++;
		err = client_fid;
		goto cleanup;
	}

	/*
	 * Case 1: Hardware node-ID filter rejection — request to node 43 must cause 0 RX IRQs.
	 */
	cyphal_can_get_stats(&st_before);
	uint32_t client_rx_before = shell_test_rx_irq_count;

	rc = shell_test_send_request(&client_ins, &client_txq,
				     CYPHAL_SHELL_TEST_BOGUS_NODE_ID, 0U, "help");
	k_msleep(5);
	cyphal_can_get_stats(&st_after);

	if (rc != 0 ||
	    (st_after.tx_complete_irqs - st_before.tx_complete_irqs) < 1U ||
	    (st_after.rx_frame_irqs - st_before.rx_frame_irqs) != 0U ||
	    (shell_test_rx_irq_count - client_rx_before) != 0U ||
	    st_after.shell_cmds_accepted != st_before.shell_cmds_accepted) {
		shell_test_report(sh, true,
				  "  [FAIL] HW filter reject dst=%u: rc=%d rx_delta=%lu",
				  CYPHAL_SHELL_TEST_BOGUS_NODE_ID,
				  rc,
				  (unsigned long)(st_after.rx_frame_irqs - st_before.rx_frame_irqs));
		cyphal_shell_tests_failed++;
		err = -EIO;
	} else {
		cyphal_shell_tests_passed++;
		shell_test_report(sh, false,
				  "  [PASS] HW filter node-to-node reject (dst=%u -> 0 RX IRQs)",
				  CYPHAL_SHELL_TEST_BOGUS_NODE_ID);
	}

	/*
	 * Case 2: Multi-chunk 63 B single-frame execution of "cyphal status".
	 */
	rc = shell_test_send_request(&client_ins, &client_txq,
				     CYPHAL_LOCAL_NODE_ID, 1U, "cyphal status");
	if (rc == 0) {
		rc = shell_test_collect_command(&client_ins, 1U, false, &client_txq,
						0U, 0U, &chunks, &text_len, &cmd_rc, &busy_rx);
	}
	(void)shell_test_wait_idle(50U);

	if (rc != 0 ||
	    cmd_rc != 0 ||
	    chunks < 8U ||
	    strstr(shell_test_reasm_buf, "OpenCyphal CAN-FD") == NULL ||
	    strstr(shell_test_reasm_buf, "O1Heap") == NULL) {
		shell_test_report(sh, true,
				  "  [FAIL] 'cyphal status' stream: rc=%d cmd_rc=%d chunks=%zu len=%zu",
				  rc, (int)cmd_rc, chunks, text_len);
		cyphal_shell_tests_failed++;
		err = (rc != 0) ? rc : -EIO;
	} else {
		cyphal_shell_tests_passed++;
		shell_test_report(sh, false,
				  "  [PASS] 'cyphal status' streamed: %zu B across %zu single-frame 63B chunks",
				  text_len, chunks);
	}

	/*
	 * Case 3: Large "help" multi-chunk dump + mid-stream command spam ("busy") + RT preemption.
	 */
	cyphal_can_get_stats(&st_before);

	rc = shell_test_send_request(&client_ins, &client_txq,
				     CYPHAL_LOCAL_NODE_ID, 2U, "help");
	if (rc == 0) {
		rc = shell_test_collect_command(&client_ins, 2U, true, &client_txq,
						3U, 4U, &chunks, &text_len, &cmd_rc, &busy_rx);
	}
	(void)shell_test_wait_idle(50U);
	cyphal_can_get_stats(&st_after);

	uint32_t accepted_delta = st_after.shell_cmds_accepted - st_before.shell_cmds_accepted;
	uint32_t rejected_delta =
		st_after.shell_cmds_busy_rejected - st_before.shell_cmds_busy_rejected;
	uint32_t rx_xfers_delta = st_after.rx_transfers_accepted - st_before.rx_transfers_accepted;

	if (rc != 0 ||
	    cmd_rc != 0 ||
	    chunks < 10U ||
	    text_len < 400U ||
	    strstr(shell_test_reasm_buf, "cyphal") == NULL ||
	    accepted_delta != 1U ||
	    rejected_delta != 2U ||
	    busy_rx < 1U ||
	    busy_rx > 2U ||
	    rx_xfers_delta < 4U ||
	    st_after.shell_max_hw_in_flight != 1U ||
	    shell_test_rx_drop_count != 0U) {
		shell_test_report(sh, true,
				  "  [FAIL] 'help'+busy+RT: rc=%d chunks=%zu len=%zu acc=%lu "
				  "rej=%lu busy_rx=%lu rt_xfers=%lu max_hw=%lu drops=%lu",
				  rc, chunks, text_len,
				  (unsigned long)accepted_delta,
				  (unsigned long)rejected_delta,
				  (unsigned long)busy_rx,
				  (unsigned long)rx_xfers_delta,
				  (unsigned long)st_after.shell_max_hw_in_flight,
				  (unsigned long)shell_test_rx_drop_count);
		cyphal_shell_tests_failed++;
		err = (rc != 0) ? rc : -EIO;
	} else {
		cyphal_shell_tests_passed++;
		shell_test_report(sh, false,
				  "  [PASS] 'help' (%zu B, %zu chunks) + spam rejected (%lu dropped, "
				  "%lu 'busy' rx) + 3 RT fast msgs preempted (max_hw=%lu/3)",
				  text_len, chunks,
				  (unsigned long)rejected_delta,
				  (unsigned long)busy_rx,
				  (unsigned long)st_after.shell_max_hw_in_flight);
	}

	/* Snapshot steady-state O1Heap allocation now that all active RX sessions exist */
	k_mutex_lock(&cyphal_lock, K_FOREVER);
	heap_baseline = o1heapGetDiagnostics(cyphal_heap).allocated;
	k_mutex_unlock(&cyphal_lock);

	/*
	 * Case 4: Post-busy IDLE recovery + CR/LF trim + zero O1Heap memory leak check.
	 */
	rc = shell_test_send_request(&client_ins, &client_txq,
				     CYPHAL_LOCAL_NODE_ID, 5U, "cyphal send shell_ok\r\n");
	if (rc == 0) {
		rc = shell_test_collect_command(&client_ins, 5U, false, &client_txq,
						0U, 0U, &chunks, &text_len, &cmd_rc, &busy_rx);
	}
	bool idle_ok = shell_test_wait_idle(50U);

	k_mutex_lock(&cyphal_lock, K_FOREVER);
	heap_final = o1heapGetDiagnostics(cyphal_heap).allocated;
	k_mutex_unlock(&cyphal_lock);
	cyphal_can_get_stats(&st_after);

	if (rc != 0 ||
	    cmd_rc != 0 ||
	    !idle_ok ||
	    strstr(shell_test_reasm_buf, "Published 8 bytes on subject 1001") == NULL ||
	    heap_final != heap_baseline ||
	    !st_after.heap_invariants_ok ||
	    st_after.heap_diag.oom_count != 0ULL ||
	    st_after.bus_state != CAN_STATE_ERROR_ACTIVE ||
	    st_after.err_cnt.tx_err_cnt != 0U ||
	    st_after.err_cnt.rx_err_cnt != 0U) {
		shell_test_report(sh, true,
				  "  [FAIL] Post-busy recovery / O1Heap check: rc=%d cmd_rc=%d "
				  "idle=%d heap=%zu->%zu oom=%llu",
				  rc, (int)cmd_rc, idle_ok ? 1 : 0,
				  heap_baseline, heap_final,
				  (unsigned long long)st_after.heap_diag.oom_count);
		cyphal_shell_tests_failed++;
		err = (rc != 0) ? rc : -EIO;
	} else {
		cyphal_shell_tests_passed++;
		shell_test_report(sh, false,
				  "  [PASS] Post-busy IDLE recovery & zero O1Heap leak (steady=%zu B, TEC=0, REC=0)",
				  heap_final);
	}

cleanup:
	if (client_fid >= 0) {
		can_remove_rx_filter(can_dev, client_fid);
	}
	if (client_subscribed) {
		k_mutex_lock(&cyphal_lock, K_FOREVER);
		(void)canardRxUnsubscribe(&client_ins,
					  CanardTransferKindResponse,
					  CYPHAL_SERVICE_SHELL);
		k_mutex_unlock(&cyphal_lock);
	}

	if (sh == NULL) {
		printf("CYPHAL: Shell self-test %s (passed=%lu failed=%lu)\n",
		       (err == 0) ? "PASSED" : "FAILED",
		       (unsigned long)cyphal_shell_tests_passed,
		       (unsigned long)cyphal_shell_tests_failed);
	}

	k_mutex_unlock(&cyphal_shell_test_lock);
	return err;
}

int cyphal_can_run_shell_loopback_selftest(void)
{
	return run_shell_loopback_selftest_internal(NULL);
}

void cyphal_can_get_stats(struct cyphal_can_stats *out)
{
	if (out == NULL) {
		return;
	}

	memset(out, 0, sizeof(*out));
	out->core_clock_hz = cyphal_core_clk_hz;
	out->arbitration_bitrate = CYPHAL_CAN_ARBITRATION_BITRATE;
	out->data_bitrate = CYPHAL_CAN_DATA_BITRATE;
	out->loopback_mode = cyphal_loopback_enabled;

	out->tx_frames_submitted = cyphal_tx_submitted_count;
	out->tx_complete_irqs = cyphal_tx_complete_irq_count;
	out->tx_error_irqs = cyphal_tx_error_irq_count;
	out->last_tx_error = cyphal_last_tx_error;

	out->rx_frame_irqs = cyphal_rx_frame_irq_count;
	out->rx_fd_brs_frames = cyphal_rx_fd_brs_count;
	out->rx_queue_drops = cyphal_rx_queue_drop_count;
	out->state_change_irqs = cyphal_state_change_irq_count;

	if (cyphal_initialized) {
		(void)can_get_state(can_dev, &out->bus_state, &out->err_cnt);

		k_mutex_lock(&cyphal_lock, K_FOREVER);
		out->node_id = canard_ins.node_id;
		out->tx_frames_expired = cyphal_tx_frames_expired;
		out->tx_frames_failed = cyphal_tx_frames_failed;
		out->rx_transfers_accepted = cyphal_rx_transfers_accepted;
		out->rx_accept_errors = cyphal_rx_accept_errors;
		out->heartbeat_tx_count = cyphal_heartbeat_tx_count;
		out->heartbeat_rx_count = cyphal_heartbeat_rx_count;
		out->heartbeat_verify_errors = cyphal_heartbeat_verify_errors;
		out->loopback_tests_passed = cyphal_loopback_tests_passed;
		out->loopback_tests_failed = cyphal_loopback_tests_failed;
		cyphal_shell_get_stats_locked(out);
		out->shell_tx_frames_expired = cyphal_shell_tx_frames_expired;
		out->shell_tx_frames_failed = cyphal_shell_tx_frames_failed;
		out->shell_max_hw_in_flight = cyphal_shell_max_hw_in_flight;
		out->shell_tests_passed = cyphal_shell_tests_passed;
		out->shell_tests_failed = cyphal_shell_tests_failed;
		out->heap_diag = o1heapGetDiagnostics(cyphal_heap);
		out->heap_invariants_ok = o1heapDoInvariantsHold(cyphal_heap);
		k_mutex_unlock(&cyphal_lock);
	}
}

static const char *can_state_to_str(enum can_state st)
{
	switch (st) {
	case CAN_STATE_ERROR_ACTIVE:
		return "ERROR_ACTIVE";
	case CAN_STATE_ERROR_WARNING:
		return "ERROR_WARNING";
	case CAN_STATE_ERROR_PASSIVE:
		return "ERROR_PASSIVE";
	case CAN_STATE_BUS_OFF:
		return "BUS_OFF";
	case CAN_STATE_STOPPED:
		return "STOPPED";
	default:
		return "UNKNOWN";
	}
}

void cyphal_can_print_status(void)
{
	struct cyphal_can_stats s;

	cyphal_can_get_stats(&s);

	printf("CYPHAL Status: node=%u mode=%s clk=%luMHz arb=%u data=%u state=%s(TEC=%u REC=%u)\n",
	       (unsigned int)s.node_id,
	       s.loopback_mode ? "FD+EXT_LOOPBACK" : "FD_NORMAL",
	       (unsigned long)(s.core_clock_hz / 1000000U),
	       s.arbitration_bitrate,
	       s.data_bitrate,
	       can_state_to_str(s.bus_state),
	       (unsigned int)s.err_cnt.tx_err_cnt,
	       (unsigned int)s.err_cnt.rx_err_cnt);
	printf("  IRQs: tx_done=%lu tx_err=%lu rx=%lu (fd_brs=%lu drops=%lu) state_chg=%lu\n",
	       (unsigned long)s.tx_complete_irqs,
	       (unsigned long)s.tx_error_irqs,
	       (unsigned long)s.rx_frame_irqs,
	       (unsigned long)s.rx_fd_brs_frames,
	       (unsigned long)s.rx_queue_drops,
	       (unsigned long)s.state_change_irqs);
	printf("  Cyphal: rx_xfers=%lu hb_tx=%lu hb_rx=%lu hb_err=%lu selftest=%lu/%lu\n",
	       (unsigned long)s.rx_transfers_accepted,
	       (unsigned long)s.heartbeat_tx_count,
	       (unsigned long)s.heartbeat_rx_count,
	       (unsigned long)s.heartbeat_verify_errors,
	       (unsigned long)s.loopback_tests_passed,
	       (unsigned long)(s.loopback_tests_passed + s.loopback_tests_failed));
	printf("  Shell : cmds=%lu busy_drop=%lu chunks=%lu busy_tx=%lu max_hw=%lu test=%lu/%lu\n",
	       (unsigned long)s.shell_cmds_accepted,
	       (unsigned long)s.shell_cmds_busy_rejected,
	       (unsigned long)s.shell_tx_chunks_sent,
	       (unsigned long)s.shell_busy_replies_sent,
	       (unsigned long)s.shell_max_hw_in_flight,
	       (unsigned long)s.shell_tests_passed,
	       (unsigned long)(s.shell_tests_passed + s.shell_tests_failed));
	printf("  O1Heap: alloc=%zu peak=%zu cap=%zu oom=%llu ok=%d\n",
	       s.heap_diag.allocated,
	       s.heap_diag.peak_allocated,
	       s.heap_diag.capacity,
	       (unsigned long long)s.heap_diag.oom_count,
	       s.heap_invariants_ok ? 1 : 0);
}

/* --------------------------------------------------------------------------
 * Zephyr Shell Commands ("cyphal status", "cyphal test", "cyphal send")
 * -------------------------------------------------------------------------- */

static int cmd_cyphal_status(const struct shell *sh, size_t argc, char **argv)
{
	struct cyphal_can_stats s;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	cyphal_can_get_stats(&s);

	shell_print(sh, "OpenCyphal CAN-FD (libcanard v%d.%d + o1heap v%d)",
		    CANARD_VERSION_MAJOR, CANARD_VERSION_MINOR, O1HEAP_VERSION_MAJOR);
	shell_print(sh, "  Node ID       : %u", (unsigned int)s.node_id);
	shell_print(sh, "  FDCAN1 Clock  : %lu Hz", (unsigned long)s.core_clock_hz);
	shell_print(sh, "  Bitrates      : %u bps (arb) / %u bps (data)",
		    s.arbitration_bitrate, s.data_bitrate);
	shell_print(sh, "  Mode          : %s",
		    s.loopback_mode ? "CAN-FD + External Loopback" : "CAN-FD Normal");
	shell_print(sh, "  Bus State     : %s (TEC=%u, REC=%u)",
		    can_state_to_str(s.bus_state),
		    (unsigned int)s.err_cnt.tx_err_cnt,
		    (unsigned int)s.err_cnt.rx_err_cnt);
	shell_print(sh, "  TX IRQs       : submitted=%lu complete=%lu errors=%lu (last=%d)",
		    (unsigned long)s.tx_frames_submitted,
		    (unsigned long)s.tx_complete_irqs,
		    (unsigned long)s.tx_error_irqs,
		    s.last_tx_error);
	shell_print(sh, "  RX IRQs       : frames=%lu fd_brs=%lu msgq_drops=%lu",
		    (unsigned long)s.rx_frame_irqs,
		    (unsigned long)s.rx_fd_brs_frames,
		    (unsigned long)s.rx_queue_drops);
	shell_print(sh, "  State IRQs    : %lu", (unsigned long)s.state_change_irqs);
	shell_print(sh, "  Transfers     : rx_ok=%lu rx_err=%lu tx_exp=%llu tx_fail=%llu",
		    (unsigned long)s.rx_transfers_accepted,
		    (unsigned long)s.rx_accept_errors,
		    (unsigned long long)s.tx_frames_expired,
		    (unsigned long long)s.tx_frames_failed);
	shell_print(sh, "  Heartbeat     : tx=%lu rx=%lu verify_err=%lu",
		    (unsigned long)s.heartbeat_tx_count,
		    (unsigned long)s.heartbeat_rx_count,
		    (unsigned long)s.heartbeat_verify_errors);
	shell_print(sh, "  Loopback Test : passed=%lu failed=%lu",
		    (unsigned long)s.loopback_tests_passed,
		    (unsigned long)s.loopback_tests_failed);
	shell_print(sh, "  CAN-FD Shell  : svc=%u state=%s cmds=%lu busy_drop=%lu chunks=%lu "
		    "busy_tx=%lu exp=%llu fail=%llu max_hw=%lu test=%lu/%lu",
		    CYPHAL_SERVICE_SHELL,
		    s.shell_busy ? "BUSY" : "IDLE",
		    (unsigned long)s.shell_cmds_accepted,
		    (unsigned long)s.shell_cmds_busy_rejected,
		    (unsigned long)s.shell_tx_chunks_sent,
		    (unsigned long)s.shell_busy_replies_sent,
		    (unsigned long long)s.shell_tx_frames_expired,
		    (unsigned long long)s.shell_tx_frames_failed,
		    (unsigned long)s.shell_max_hw_in_flight,
		    (unsigned long)s.shell_tests_passed,
		    (unsigned long)(s.shell_tests_passed + s.shell_tests_failed));
	shell_print(sh, "  O1Heap        : alloc=%zu / %zu B (peak=%zu B, oom=%llu, ok=%s)",
		    s.heap_diag.allocated,
		    s.heap_diag.capacity,
		    s.heap_diag.peak_allocated,
		    (unsigned long long)s.heap_diag.oom_count,
		    s.heap_invariants_ok ? "yes" : "NO");

#ifdef CONFIG_CAN_STATS
	shell_print(sh, "  HW CAN Stats  : bit=%u bit0=%u bit1=%u stuff=%u crc=%u form=%u ack=%u rx_ovr=%u",
		    can_stats_get_bit_errors(can_dev),
		    can_stats_get_bit0_errors(can_dev),
		    can_stats_get_bit1_errors(can_dev),
		    can_stats_get_stuff_errors(can_dev),
		    can_stats_get_crc_errors(can_dev),
		    can_stats_get_form_errors(can_dev),
		    can_stats_get_ack_errors(can_dev),
		    can_stats_get_rx_overruns(can_dev));
#endif

	return 0;
}

static int cmd_cyphal_test(const struct shell *sh, size_t argc, char **argv)
{
	int err;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "Running OpenCyphal CAN-FD 8 Mbps loopback self-test...");
	err = run_loopback_selftest_internal(sh);
	if (err == 0) {
		shell_print(sh, "Loopback self-test PASSED.");
	} else {
		shell_error(sh, "Loopback self-test FAILED (err=%d).", err);
	}

	return err;
}

static int cmd_cyphal_shell_test(const struct shell *sh, size_t argc, char **argv)
{
	int err;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "Running OpenCyphal CAN-FD Shell Service (svc=%u) self-test...",
		    CYPHAL_SERVICE_SHELL);
	err = run_shell_loopback_selftest_internal(sh);
	if (err == 0) {
		shell_print(sh, "Shell loopback self-test PASSED.");
	} else if (err != -EBUSY) {
		shell_error(sh, "Shell loopback self-test FAILED (err=%d).", err);
	}

	return err;
}

static int cmd_cyphal_send(const struct shell *sh, size_t argc, char **argv)
{
	const char *msg;
	size_t len;
	int err;

	if (argc < 2) {
		shell_error(sh, "Usage: cyphal send <message>");
		return -EINVAL;
	}

	msg = argv[1];
	len = strlen(msg);
	if (len > CYPHAL_TEST_MAX_EXTENT) {
		len = CYPHAL_TEST_MAX_EXTENT;
	}

	err = cyphal_can_publish_message(CYPHAL_SUBJECT_CUSTOM_MSG,
					 CanardPriorityNominal,
					 &custom_tid,
					 msg,
					 len,
					 500U);
	if (err != 0) {
		shell_error(sh, "Failed to publish message (%d)", err);
		return err;
	}

	shell_print(sh, "Published %zu bytes on subject %u", len, CYPHAL_SUBJECT_CUSTOM_MSG);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_cyphal,
	SHELL_CMD(status, NULL, "Show OpenCyphal CAN-FD, IRQ, and O1Heap status", cmd_cyphal_status),
	SHELL_CMD(test, NULL, "Run CAN-FD 8 Mbps loopback verification tests", cmd_cyphal_test),
	SHELL_CMD(shell_test, NULL, "Run CAN-FD dummy shell service loopback tests",
		  cmd_cyphal_shell_test),
	SHELL_CMD_ARG(send, NULL, "Publish string on subject 1001", cmd_cyphal_send, 2, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(cyphal, &sub_cyphal, "OpenCyphal CAN-FD commands", NULL);
