/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr dual-bank boot manager: watchdog takeover, trial confirmation,
 * hardware CRC-32/ISO-HDLC, inactive-slot staging helpers, and RM0522 SWAP_BANK.
 */

#ifndef APP_BOOT_MGR_H_
#define APP_BOOT_MGR_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "boot_contract.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Trial health-check checklist required before confirming an active trial image */
struct boot_health_checks {
	bool tasks_ok;
	bool motor_inhibited_ok; /* Placeholder until motor hardware is finalized */
	bool sensors_ok;
	bool can_init_ok;
	bool bus_health_ok;
};

struct boot_bank_status {
	bool metadata_valid;
	bool image_valid;
	enum boot_slot_state state;
	struct boot_meta_header hdr;
	uint32_t computed_crc32;
};

struct boot_mgr_info {
	bool wdt_ready;
	bool swap_bank_active; /* FLASH_OPTCR.SWAP_BANK (effective mapping) */
	bool swap_bank_pending; /* FLASH_OPTSR_CUR.SWAP_BANK (stored OB value) */
	bool bootloader_mirror_ok;
	bool trial_deadline_expired;
	struct boot_bank_status active;
	struct boot_bank_status inactive;
};

/**
 * Placeholder motor-output inhibition hook (no-op until motor hardware is finalized).
 */
void boot_mgr_motor_inhibit_placeholder(bool inhibit);

/**
 * Placeholder supply stability check prior to flash erase/OTA (returns true for now).
 */
bool boot_mgr_supply_stable_placeholder(void);

/**
 * Initialize hardware CRC32, take over / start the STM32 IWDG early, and inspect
 * active and inactive bank metadata.
 */
int boot_mgr_init(void);

/**
 * Health-gated watchdog feed. Stops feeding if an active TRIAL image exceeds its
 * bounded confirmation deadline so IWDG forces rollback.
 */
void boot_mgr_feed_watchdog(void);

/**
 * Compute hardware CRC-32/ISO-HDLC over [data, data + len) matching bootloader/host.
 */
uint32_t boot_mgr_crc32(const void *data, size_t len);

/**
 * Verify hardware CRC-32/ISO-HDLC against "123456789" -> 0xCBF43926.
 */
bool boot_mgr_crc32_selftest(void);

/**
 * Return true if the currently running active bank is in a verified CONFIRMED state.
 */
bool boot_mgr_is_active_confirmed(void);

/**
 * Return true if the currently running active bank is in a TRIAL state awaiting confirmation.
 */
bool boot_mgr_is_active_trial(void);

/**
 * Evaluate trial health checks; if active slot is TRIAL and all checks pass,
 * program and readback-verify the 16-byte CONFIRMED marker in active metadata.
 * Returns 0 if confirmed (or already confirmed), -EAGAIN if checks not yet met,
 * or negative errno on flash/verification failure.
 */
int boot_mgr_try_confirm(const struct boot_health_checks *health);

/**
 * Erase and verify-erased the inactive metadata page FIRST (invalidating any old
 * candidate), then erase only the pages needed for image_size bytes in the inactive
 * application partition (never touching page 0 bootloaders).
 */
int boot_mgr_prepare_inactive_slot(uint32_t image_size);

/**
 * Program a 16-byte aligned chunk into the inactive application partition at
 * app_rel_offset (relative to inactive_app_partition start).
 */
int boot_mgr_write_inactive_app(uint32_t app_rel_offset, const void *data, size_t len);

/**
 * Read back the written inactive application from flash, verify its linked vector
 * table (0x08002000 window) and exact-length hardware CRC32 against manifest.
 */
int boot_mgr_verify_inactive_app(const struct boot_pkg_manifest *manifest);

/**
 * Write and verify the immutable 32-byte metadata header to inactive_meta_partition,
 * then program and verify the 16-byte commit marker LAST (leaving confirm and
 * attempt markers erased). Revalidates the committed candidate before returning.
 */
int boot_mgr_commit_inactive_metadata(const struct boot_pkg_manifest *manifest);

/**
 * Verify the inactive bootloader mirror matches active page 0 and that the inactive
 * bank holds a fully valid committed candidate, then execute RM0522 §6.3.11
 * SWAP_BANK option-byte programming and system reset.
 * Does not return on success.
 */
int boot_mgr_activate_inactive_and_reboot(void);

/**
 * Populate a complete status snapshot of both banks, option bytes, and watchdog.
 */
void boot_mgr_get_info(struct boot_mgr_info *out);

#ifdef __cplusplus
}
#endif

#endif /* APP_BOOT_MGR_H_ */
