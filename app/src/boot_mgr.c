/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Zephyr dual-bank boot manager implementation for STM32C552CET6.
 */

#include "boot_mgr.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/reboot.h>

#include <soc.h>
#include <stm32_ll_bus.h>
#include <stm32_ll_crc.h>
#include <stm32_ll_flash.h>

/* Device-relative partition offsets/sizes from board devicetree */
#define ACTIVE_BOOT_OFF     PARTITION_OFFSET(active_boot_partition)
#define ACTIVE_APP_OFF      PARTITION_OFFSET(active_app_partition)
#define ACTIVE_META_OFF     PARTITION_OFFSET(active_meta_partition)
#define INACTIVE_BOOT_OFF   PARTITION_OFFSET(inactive_boot_partition)
#define INACTIVE_APP_OFF    PARTITION_OFFSET(inactive_app_partition)
#define INACTIVE_META_OFF   PARTITION_OFFSET(inactive_meta_partition)

#define ACTIVE_BOOT_SIZE    PARTITION_SIZE(active_boot_partition)
#define ACTIVE_APP_SIZE     PARTITION_SIZE(active_app_partition)
#define ACTIVE_META_SIZE    PARTITION_SIZE(active_meta_partition)
#define INACTIVE_APP_SIZE   PARTITION_SIZE(inactive_app_partition)
#define INACTIVE_META_SIZE  PARTITION_SIZE(inactive_meta_partition)

/* Watchdog & bounded trial confirmation timing */
#define BOOT_MGR_WDT_TIMEOUT_MS         8000U
#define BOOT_MGR_TRIAL_DEADLINE_MS      15000LL
#define BOOT_MGR_OB_WAIT_TIMEOUT_MS     1000LL

static const struct device *const flash_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));
static const struct device *const wdt_dev = DEVICE_DT_GET(DT_ALIAS(watchdog0));

static K_MUTEX_DEFINE(crc_lock);
static K_MUTEX_DEFINE(boot_lock);

static bool boot_mgr_initialized;
static bool wdt_ready;
static int wdt_channel_id = -1;
static int64_t trial_boot_start_ms;
static bool trial_deadline_expired;
static enum boot_slot_state cached_active_state = BOOT_SLOT_INVALID;
static bool motor_inhibited_placeholder_state = true;

/* --------------------------------------------------------------------------
 * Hardware Placeholders
 * -------------------------------------------------------------------------- */

void boot_mgr_motor_inhibit_placeholder(bool inhibit)
{
	/*
	 * TODO: Drive inverter / gate-driver inhibit GPIO once hardware pinout
	 * is finalized. For now track state as a software placeholder.
	 */
	motor_inhibited_placeholder_state = inhibit;
}

bool boot_mgr_supply_stable_placeholder(void)
{
	/*
	 * TODO: Check VBUS ADC rail stability before authorizing flash erases.
	 */
	return true;
}

/* --------------------------------------------------------------------------
 * STM32C552 Hardware CRC-32/ISO-HDLC (matches bootloader & host bit-for-bit)
 * -------------------------------------------------------------------------- */

static void hw_crc_configure(void)
{
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_CRC);
	LL_CRC_SetPolynomialSize(CRC, LL_CRC_POLY_SIZE_32B);
	LL_CRC_SetPolynomialCoef(CRC, LL_CRC_DEFAULT_CRC32_POLY);
	LL_CRC_SetInitialData(CRC, LL_CRC_DEFAULT_CRC_INITVALUE);
	LL_CRC_SetInputDataReverseMode(CRC, LL_CRC_INDATA_REVERSE_BYTE);
	LL_CRC_SetOutputDataReverseMode(CRC, LL_CRC_OUTDATA_REVERSE_BIT);
	LL_CRC_ResetCRCCalculationUnit(CRC);
}

uint32_t boot_mgr_crc32(const void *data, size_t len)
{
	const uint8_t *p = (const uint8_t *)data;
	size_t remaining = len;
	uint32_t result;

	k_mutex_lock(&crc_lock, K_FOREVER);

	hw_crc_configure();

	while ((remaining > 0U) && ((((uintptr_t)p) & 3U) != 0U)) {
		LL_CRC_FeedData8(CRC, *p++);
		remaining--;
	}

	while (remaining >= 4U) {
		uint32_t word;

		memcpy(&word, p, sizeof(word));
		LL_CRC_FeedData32(CRC, __REV(word));
		p += 4U;
		remaining -= 4U;
	}

	while (remaining > 0U) {
		LL_CRC_FeedData8(CRC, *p++);
		remaining--;
	}

	result = LL_CRC_ReadData32(CRC) ^ 0xFFFFFFFFUL;

	k_mutex_unlock(&crc_lock);
	return result;
}

bool boot_mgr_crc32_selftest(void)
{
	static const uint8_t check_vec[9] = {
		'1', '2', '3', '4', '5', '6', '7', '8', '9'
	};

	return boot_mgr_crc32(check_vec, sizeof(check_vec)) == BOOT_CRC32_CHECK_VALUE;
}

/* --------------------------------------------------------------------------
 * Metadata & Bank Validation Helpers
 * -------------------------------------------------------------------------- */

static bool inspect_bank(uint32_t app_dev_off,
			 uint32_t meta_dev_off,
			 bool verify_image_crc,
			 struct boot_bank_status *out)
{
	struct boot_meta_page_record rec;
	uint32_t vectors[2];
	uint32_t meta_crc;

	memset(out, 0, sizeof(*out));
	out->state = BOOT_SLOT_INVALID;

	if (flash_read(flash_dev, meta_dev_off, &rec, sizeof(rec)) != 0) {
		return false;
	}

	out->hdr = rec.hdr;

	if ((rec.hdr.magic != BOOT_META_MAGIC) ||
	    (rec.hdr.format_version != BOOT_FORMAT_VERSION_1) ||
	    (rec.hdr.target_id != BOOT_TARGET_ID_STM32C552) ||
	    (rec.hdr.reserved != 0UL)) {
		return false;
	}

	meta_crc = boot_mgr_crc32(&rec.hdr, offsetof(struct boot_meta_header, meta_crc32));
	if (meta_crc != rec.hdr.meta_crc32) {
		return false;
	}

	out->state = boot_decode_slot_state(&rec);
	if (out->state == BOOT_SLOT_INVALID) {
		return false;
	}

	if ((rec.hdr.image_size < BOOT_APP_MIN_SIZE) ||
	    (rec.hdr.image_size > BOOT_APP_MAX_SIZE)) {
		return false;
	}

	out->metadata_valid = true;

	if (flash_read(flash_dev, app_dev_off, vectors, sizeof(vectors)) != 0) {
		return false;
	}

	if (!boot_validate_vectors(vectors[0], vectors[1], rec.hdr.image_size)) {
		return false;
	}

	if (verify_image_crc) {
		const void *flash_ptr =
			(const void *)(uintptr_t)(BOOT_FLASH_BASE + app_dev_off);

		out->computed_crc32 = boot_mgr_crc32(flash_ptr, rec.hdr.image_size);
		out->image_valid = (out->computed_crc32 == rec.hdr.image_crc32);
	}

	return out->metadata_valid && (!verify_image_crc || out->image_valid);
}

static bool verify_bootloader_mirror(void)
{
	const uint8_t *active_bl =
		(const uint8_t *)(uintptr_t)(BOOT_FLASH_BASE + ACTIVE_BOOT_OFF);
	const uint8_t *inactive_bl =
		(const uint8_t *)(uintptr_t)(BOOT_FLASH_BASE + INACTIVE_BOOT_OFF);

	return memcmp(active_bl, inactive_bl, ACTIVE_BOOT_SIZE) == 0;
}

static bool verify_region_erased(uint32_t dev_off, size_t len)
{
	uint32_t buf[64];
	size_t remaining = len;
	uint32_t off = dev_off;

	while (remaining > 0U) {
		size_t chunk = MIN(remaining, sizeof(buf));

		if (flash_read(flash_dev, off, buf, chunk) != 0) {
			return false;
		}
		for (size_t i = 0U; i < (chunk / sizeof(uint32_t)); i++) {
			if (buf[i] != 0xFFFFFFFFUL) {
				return false;
			}
		}
		off += (uint32_t)chunk;
		remaining -= chunk;
	}

	return true;
}

/* --------------------------------------------------------------------------
 * Watchdog & Initialization
 * -------------------------------------------------------------------------- */

static int boot_mgr_wdt_init(void)
{
	struct wdt_timeout_cfg cfg = {
		.window = {
			.min = 0U,
			.max = BOOT_MGR_WDT_TIMEOUT_MS,
		},
		.callback = NULL,
		.flags = WDT_FLAG_RESET_SOC,
	};
	int err;

	if (!device_is_ready(wdt_dev)) {
		printf("BOOT_MGR: IWDG device not ready\n");
		return -ENODEV;
	}

	wdt_channel_id = wdt_install_timeout(wdt_dev, &cfg);
	if (wdt_channel_id < 0) {
		printf("BOOT_MGR: wdt_install_timeout failed (%d)\n", wdt_channel_id);
		return wdt_channel_id;
	}

	err = wdt_setup(wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG);
	if (err != 0) {
		printf("BOOT_MGR: wdt_setup failed (%d)\n", err);
		return err;
	}

	(void)wdt_feed(wdt_dev, wdt_channel_id);
	wdt_ready = true;
	return 0;
}

int boot_mgr_init(void)
{
	struct boot_bank_status active;
	int wdt_err;

	if (boot_mgr_initialized) {
		return 0;
	}

	boot_mgr_motor_inhibit_placeholder(true);

	if (!device_is_ready(flash_dev)) {
		printf("BOOT_MGR: flash controller not ready\n");
		return -ENODEV;
	}

	if (!boot_mgr_crc32_selftest()) {
		printf("BOOT_MGR: hardware CRC32 self-test FAILED!\n");
		return -EIO;
	}

	/* Inspect active metadata first so we know whether we are in TRIAL mode */
	k_mutex_lock(&boot_lock, K_FOREVER);
	(void)inspect_bank(ACTIVE_APP_OFF, ACTIVE_META_OFF, false, &active);
	cached_active_state = active.state;
	trial_boot_start_ms = k_uptime_get();
	trial_deadline_expired = false;
	k_mutex_unlock(&boot_lock);

	/* Take over / start IWDG early */
	wdt_err = boot_mgr_wdt_init();
	if (wdt_err != 0) {
		printf("BOOT_MGR: continuing without Zephyr WDT takeover (%d)\n", wdt_err);
	}

	boot_mgr_initialized = true;

	printf("BOOT_MGR: bank_swap=%u | active_state=%d | fw_ver=0x%08lx | mirror=%s\n",
	       (unsigned int)LL_FLASH_OB_IsBankSwapped(FLASH),
	       (int)cached_active_state,
	       (unsigned long)active.hdr.fw_version,
	       verify_bootloader_mirror() ? "OK" : "MISMATCH");

	return 0;
}

void boot_mgr_feed_watchdog(void)
{
	if (!wdt_ready) {
		return;
	}

	/*
	 * Bound the trial confirmation window: if an active TRIAL image fails to
	 * pass health checks before BOOT_MGR_TRIAL_DEADLINE_MS, stop feeding IWDG
	 * so the hardware watchdog forces rollback.
	 */
	if (boot_mgr_is_active_trial()) {
		if ((k_uptime_get() - trial_boot_start_ms) > BOOT_MGR_TRIAL_DEADLINE_MS) {
			if (!trial_deadline_expired) {
				trial_deadline_expired = true;
				printf("BOOT_MGR: trial confirmation deadline expired; halting WDT feed\n");
			}
			return;
		}
	}

	(void)wdt_feed(wdt_dev, wdt_channel_id);
}

bool boot_mgr_is_active_confirmed(void)
{
	return cached_active_state == BOOT_SLOT_CONFIRMED;
}

bool boot_mgr_is_active_trial(void)
{
	return (cached_active_state == BOOT_SLOT_TRIAL_0) ||
	       (cached_active_state == BOOT_SLOT_TRIAL_1) ||
	       (cached_active_state == BOOT_SLOT_TRIAL_2);
}

/* --------------------------------------------------------------------------
 * Trial Confirmation (Active Bank 16-Byte Quad-Word Write)
 * -------------------------------------------------------------------------- */

int boot_mgr_try_confirm(const struct boot_health_checks *health)
{
	uint32_t marker[4];
	uint32_t verify[4];
	uint32_t confirm_off = ACTIVE_META_OFF + BOOT_META_CONFIRM_OFFSET;
	int err;

	if (!boot_mgr_initialized || (health == NULL)) {
		return -EINVAL;
	}

	if (boot_mgr_is_active_confirmed()) {
		return 0;
	}

	if (!boot_mgr_is_active_trial()) {
		return -EINVAL;
	}

	if (!health->tasks_ok || !health->motor_inhibited_ok ||
	    !health->sensors_ok || !health->can_init_ok || !health->bus_health_ok) {
		return -EAGAIN;
	}

	k_mutex_lock(&boot_lock, K_FOREVER);

	/* Keep outputs inhibited while programming active bank (brief fetch stall) */
	boot_mgr_motor_inhibit_placeholder(true);

	/* Confirm block must still be virgin (0xFF x 16) before writing */
	err = flash_read(flash_dev, confirm_off, verify, sizeof(verify));
	if (err != 0) {
		k_mutex_unlock(&boot_lock);
		return err;
	}
	if (!boot_block_is_erased(verify)) {
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	boot_fill_marker_confirm(marker);
	err = flash_write(flash_dev, confirm_off, marker, sizeof(marker));
	if (err != 0) {
		k_mutex_unlock(&boot_lock);
		printf("BOOT_MGR: confirm marker flash_write failed (%d)\n", err);
		return err;
	}

	/* Mandatory readback verification */
	err = flash_read(flash_dev, confirm_off, verify, sizeof(verify));
	if ((err != 0) || (memcmp(verify, marker, sizeof(marker)) != 0)) {
		k_mutex_unlock(&boot_lock);
		printf("BOOT_MGR: confirm marker readback verify failed\n");
		return -EIO;
	}

	cached_active_state = BOOT_SLOT_CONFIRMED;
	k_mutex_unlock(&boot_lock);

	printf("BOOT_MGR: active trial firmware CONFIRMED.\n");
	return 0;
}

/* --------------------------------------------------------------------------
 * Inactive Bank Staging (Erase, Write, Verify, Commit)
 * -------------------------------------------------------------------------- */

int boot_mgr_prepare_inactive_slot(uint32_t image_size)
{
	uint32_t erase_bytes;
	int err;

	if (!boot_mgr_initialized) {
		return -ENODEV;
	}
	if (!boot_mgr_is_active_confirmed()) {
		return -EPERM;
	}
	if ((image_size < BOOT_APP_MIN_SIZE) || (image_size > INACTIVE_APP_SIZE)) {
		return -EINVAL;
	}

	/* Round up to 8 KiB page boundary; never touch page 0 (bootloader) */
	erase_bytes = ((image_size + (BOOT_PAGE_SIZE - 1U)) / BOOT_PAGE_SIZE) * BOOT_PAGE_SIZE;
	if (erase_bytes > INACTIVE_APP_SIZE) {
		return -EINVAL;
	}

	k_mutex_lock(&boot_lock, K_FOREVER);

	/* Step 1: Erase and verify INACTIVE METADATA PAGE FIRST */
	err = flash_erase(flash_dev, INACTIVE_META_OFF, INACTIVE_META_SIZE);
	if (err != 0) {
		k_mutex_unlock(&boot_lock);
		return err;
	}
	if (!verify_region_erased(INACTIVE_META_OFF, BOOT_META_TOTAL_USED_BYTES)) {
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	/* Step 2: Erase only required inactive application pages (never page 0!) */
	for (uint32_t off = 0U; off < erase_bytes; off += BOOT_PAGE_SIZE) {
		boot_mgr_feed_watchdog();
		err = flash_erase(flash_dev, INACTIVE_APP_OFF + off, BOOT_PAGE_SIZE);
		if (err != 0) {
			k_mutex_unlock(&boot_lock);
			return err;
		}
	}

	if (!verify_region_erased(INACTIVE_APP_OFF, erase_bytes)) {
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	k_mutex_unlock(&boot_lock);
	return 0;
}

int boot_mgr_write_inactive_app(uint32_t app_rel_offset, const void *data, size_t len)
{
	int err;

	if (!boot_mgr_initialized || (data == NULL) || (len == 0U)) {
		return -EINVAL;
	}
	if (((app_rel_offset & (BOOT_WRITE_BLOCK_SIZE - 1U)) != 0U) ||
	    ((len & (BOOT_WRITE_BLOCK_SIZE - 1U)) != 0U)) {
		return -EINVAL;
	}
	if ((app_rel_offset > INACTIVE_APP_SIZE) ||
	    (len > (INACTIVE_APP_SIZE - app_rel_offset))) {
		return -EINVAL;
	}

	k_mutex_lock(&boot_lock, K_FOREVER);
	err = flash_write(flash_dev, INACTIVE_APP_OFF + app_rel_offset, data, len);
	k_mutex_unlock(&boot_lock);
	return err;
}

int boot_mgr_verify_inactive_app(const struct boot_pkg_manifest *manifest)
{
	uint32_t vectors[2];
	uint32_t computed_crc;
	const void *inactive_ptr;

	if (!boot_mgr_initialized || (manifest == NULL)) {
		return -EINVAL;
	}
	if ((manifest->image_size < BOOT_APP_MIN_SIZE) ||
	    (manifest->image_size > INACTIVE_APP_SIZE)) {
		return -EINVAL;
	}

	if (flash_read(flash_dev, INACTIVE_APP_OFF, vectors, sizeof(vectors)) != 0) {
		return -EIO;
	}

	if (!boot_validate_vectors(vectors[0], vectors[1], manifest->image_size)) {
		printf("BOOT_MGR: inactive vectors invalid (msp=0x%08lx rv=0x%08lx)\n",
		       (unsigned long)vectors[0], (unsigned long)vectors[1]);
		return -EINVAL;
	}

	inactive_ptr = (const void *)(uintptr_t)(BOOT_FLASH_BASE + INACTIVE_APP_OFF);
	computed_crc = boot_mgr_crc32(inactive_ptr, manifest->image_size);
	if (computed_crc != manifest->image_crc32) {
		printf("BOOT_MGR: inactive CRC mismatch (got=0x%08lx exp=0x%08lx)\n",
		       (unsigned long)computed_crc, (unsigned long)manifest->image_crc32);
		return -EILSEQ;
	}

	return 0;
}

int boot_mgr_commit_inactive_metadata(const struct boot_pkg_manifest *manifest)
{
	struct boot_meta_header hdr;
	struct boot_meta_header hdr_verify;
	uint32_t commit_blk[4];
	uint32_t commit_verify[4];
	struct boot_bank_status check;
	int err;

	if (!boot_mgr_initialized || (manifest == NULL)) {
		return -EINVAL;
	}

	hdr.magic = BOOT_META_MAGIC;
	hdr.format_version = BOOT_FORMAT_VERSION_1;
	hdr.image_size = manifest->image_size;
	hdr.fw_version = manifest->fw_version;
	hdr.image_crc32 = manifest->image_crc32;
	hdr.target_id = manifest->target_id;
	hdr.reserved = 0UL;
	hdr.meta_crc32 = boot_mgr_crc32(&hdr, offsetof(struct boot_meta_header, meta_crc32));

	boot_fill_marker_commit(commit_blk);

	k_mutex_lock(&boot_lock, K_FOREVER);

	/* 1. Write and readback-verify immutable 32-byte metadata header [0x00..0x1F] */
	err = flash_write(flash_dev, INACTIVE_META_OFF + BOOT_META_HDR_OFFSET,
			  &hdr, sizeof(hdr));
	if (err != 0) {
		k_mutex_unlock(&boot_lock);
		return err;
	}
	err = flash_read(flash_dev, INACTIVE_META_OFF + BOOT_META_HDR_OFFSET,
			 &hdr_verify, sizeof(hdr_verify));
	if ((err != 0) || (memcmp(&hdr, &hdr_verify, sizeof(hdr)) != 0)) {
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	/* 2. Write and readback-verify 16-byte commit marker LAST [0x20..0x2F] */
	err = flash_write(flash_dev, INACTIVE_META_OFF + BOOT_META_COMMIT_OFFSET,
			  commit_blk, sizeof(commit_blk));
	if (err != 0) {
		k_mutex_unlock(&boot_lock);
		return err;
	}
	err = flash_read(flash_dev, INACTIVE_META_OFF + BOOT_META_COMMIT_OFFSET,
			 commit_verify, sizeof(commit_verify));
	if ((err != 0) || (memcmp(commit_blk, commit_verify, sizeof(commit_blk)) != 0)) {
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	/* 3. Revalidate full committed candidate before authorizing swap */
	if (!inspect_bank(INACTIVE_APP_OFF, INACTIVE_META_OFF, true, &check) ||
	    (check.state != BOOT_SLOT_TRIAL_0)) {
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	k_mutex_unlock(&boot_lock);
	return 0;
}

/* --------------------------------------------------------------------------
 * RM0522 §6.3.11 / §6.4.3 Bank Swap and Reset
 * -------------------------------------------------------------------------- */

int boot_mgr_activate_inactive_and_reboot(void)
{
	struct boot_bank_status inactive;
	uint32_t cur_swap;
	uint32_t target_bit;
	int64_t deadline;

	if (!boot_mgr_initialized) {
		return -ENODEV;
	}

	/* Never swap if inactive bootloader mirror is missing or mismatched */
	if (!verify_bootloader_mirror()) {
		printf("BOOT_MGR: refusing swap - inactive bootloader mirror mismatch!\n");
		return -EFAULT;
	}

	/* Revalidate inactive application & committed metadata before swapping */
	if (!inspect_bank(INACTIVE_APP_OFF, INACTIVE_META_OFF, true, &inactive) ||
	    !inactive.image_valid) {
		printf("BOOT_MGR: refusing swap - inactive image validation failed!\n");
		return -EINVAL;
	}

	boot_mgr_motor_inhibit_placeholder(true);
	boot_mgr_feed_watchdog();

	k_mutex_lock(&boot_lock, K_FOREVER);

	/* RM0522 §6.3.11 step 1: check BSY, DBNE, WBNE are all 0 */
	deadline = k_uptime_get() + BOOT_MGR_OB_WAIT_TIMEOUT_MS;
	while (LL_FLASH_IsActiveFlag(FLASH, LL_FLASH_FLAG_STATUS_ALL) != 0U) {
		if (k_uptime_get() > deadline) {
			k_mutex_unlock(&boot_lock);
			return -ETIMEDOUT;
		}
	}

	/* RM0522 §6.3.11 step 2: clear all prior error flags */
	LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL | LL_FLASH_FLAG_EOP);

	/* RM0522 §6.3.11 step 3: unlock OPTLOCK */
	if (LL_FLASH_OB_IsLocked(FLASH) != 0U) {
		LL_FLASH_OB_SetUnlockKey(FLASH, LL_FLASH_OB_OPTKEY1);
		LL_FLASH_OB_SetUnlockKey(FLASH, LL_FLASH_OB_OPTKEY2);
	}
	if (LL_FLASH_OB_IsLocked(FLASH) != 0U) {
		k_mutex_unlock(&boot_lock);
		return -EACCES;
	}

	/* RM0522 §6.3.11 step 4: set explicit intended SWAP_BANK based on effective OPTCR */
	cur_swap = LL_FLASH_OB_IsBankSwapped(FLASH);
	target_bit = (cur_swap == 0U) ? LL_FLASH_OB_BANK_SWAPPED
				      : LL_FLASH_OB_BANK_NOT_SWAPPED;
	LL_FLASH_OB_SetSwapBank(FLASH, target_bit);

	/* RM0522 §6.3.11 step 5: start option-byte modification (OPTSTRT) */
	LL_FLASH_OB_StartModification(FLASH);

	deadline = k_uptime_get() + BOOT_MGR_OB_WAIT_TIMEOUT_MS;
	while (LL_FLASH_IsActiveFlag(FLASH, LL_FLASH_FLAG_STATUS_ALL) != 0U) {
		if (k_uptime_get() > deadline) {
			LL_FLASH_OB_Lock(FLASH);
			k_mutex_unlock(&boot_lock);
			return -ETIMEDOUT;
		}
	}

	if (LL_FLASH_IsActiveFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL) != 0U) {
		uint32_t sr = FLASH->SR;

		LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL);
		LL_FLASH_OB_Lock(FLASH);
		k_mutex_unlock(&boot_lock);
		printf("BOOT_MGR: OB swap error (FLASH_SR=0x%08lx)\n", (unsigned long)sr);
		return -EIO;
	}
	LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_EOP);

	/* RM0522 §6.3.11 step 6: verify OPTSR_CUR updated */
	if (LL_FLASH_OB_GetSwapBank(FLASH) != target_bit) {
		LL_FLASH_OB_Lock(FLASH);
		k_mutex_unlock(&boot_lock);
		return -EIO;
	}

	LL_FLASH_OB_Lock(FLASH);
	k_mutex_unlock(&boot_lock);

	printf("BOOT_MGR: SWAP_BANK programmed (%u -> %u), rebooting...\n",
	       (unsigned int)cur_swap,
	       (unsigned int)(cur_swap == 0U ? 1U : 0U));
	k_msleep(20);

	/* RM0522 §6.3.11 step 7: system reset activates SWAP_BANK in FLASH_OPTCR */
	sys_reboot(SYS_REBOOT_COLD);
	return 0;
}

void boot_mgr_get_info(struct boot_mgr_info *out)
{
	if (out == NULL) {
		return;
	}

	memset(out, 0, sizeof(*out));
	k_mutex_lock(&boot_lock, K_FOREVER);

	out->wdt_ready = wdt_ready;
	out->swap_bank_active = (LL_FLASH_OB_IsBankSwapped(FLASH) != 0U);
	out->swap_bank_pending = (LL_FLASH_OB_GetSwapBank(FLASH) != 0U);
	out->bootloader_mirror_ok = verify_bootloader_mirror();
	out->trial_deadline_expired = trial_deadline_expired;

	(void)inspect_bank(ACTIVE_APP_OFF, ACTIVE_META_OFF, true, &out->active);
	(void)inspect_bank(INACTIVE_APP_OFF, INACTIVE_META_OFF, true, &out->inactive);

	k_mutex_unlock(&boot_lock);
}

/* --------------------------------------------------------------------------
 * Zephyr Shell Commands (`boot status`, `boot crc`, `boot confirm`, `boot swap`)
 * -------------------------------------------------------------------------- */

static const char *slot_state_str(enum boot_slot_state st)
{
	switch (st) {
	case BOOT_SLOT_TRIAL_0:
		return "TRIAL(0)";
	case BOOT_SLOT_TRIAL_1:
		return "TRIAL(1)";
	case BOOT_SLOT_TRIAL_2:
		return "TRIAL(2/EXHAUSTED)";
	case BOOT_SLOT_CONFIRMED:
		return "CONFIRMED";
	default:
		return "INVALID";
	}
}

static int cmd_boot_status(const struct shell *sh, size_t argc, char **argv)
{
	struct boot_mgr_info info;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	boot_mgr_get_info(&info);

	shell_print(sh, "=== STM32C552 Dual-Bank Boot Status ===");
	shell_print(sh, "OPTCR.SWAP_BANK (active) : %u (physical bank %u at 0x08000000)",
		    info.swap_bank_active ? 1U : 0U,
		    info.swap_bank_active ? 2U : 1U);
	shell_print(sh, "OPTSR.SWAP_BANK (stored) : %u", info.swap_bank_pending ? 1U : 0U);
	shell_print(sh, "Bootloader mirror (8 KiB): %s",
		    info.bootloader_mirror_ok ? "MATCH" : "MISMATCH");
	shell_print(sh, "IWDG takeover            : %s (trial_deadline_expired=%s)",
		    info.wdt_ready ? "ACTIVE" : "INACTIVE",
		    info.trial_deadline_expired ? "YES" : "NO");
	shell_print(sh, "Motor inhibit placeholder: %s",
		    motor_inhibited_placeholder_state ? "INHIBITED" : "RELEASED");

	shell_print(sh, "Active slot   : state=%s meta=%s img=%s ver=0x%08lx size=%lu crc=0x%08lx",
		    slot_state_str(info.active.state),
		    info.active.metadata_valid ? "OK" : "BAD",
		    info.active.image_valid ? "OK" : "BAD",
		    (unsigned long)info.active.hdr.fw_version,
		    (unsigned long)info.active.hdr.image_size,
		    (unsigned long)info.active.computed_crc32);

	shell_print(sh, "Inactive slot : state=%s meta=%s img=%s ver=0x%08lx size=%lu crc=0x%08lx",
		    slot_state_str(info.inactive.state),
		    info.inactive.metadata_valid ? "OK" : "BAD",
		    info.inactive.image_valid ? "OK" : "BAD",
		    (unsigned long)info.inactive.hdr.fw_version,
		    (unsigned long)info.inactive.hdr.image_size,
		    (unsigned long)info.inactive.computed_crc32);

	return 0;
}

static int cmd_boot_crc(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	bool ok = boot_mgr_crc32_selftest();

	shell_print(sh, "Hardware CRC-32/ISO-HDLC self-test (\"123456789\" == 0x%08lx): %s",
		    (unsigned long)BOOT_CRC32_CHECK_VALUE,
		    ok ? "PASS" : "FAIL");
	return ok ? 0 : -EIO;
}

static int cmd_boot_confirm(const struct shell *sh, size_t argc, char **argv)
{
	struct boot_health_checks health = {
		.tasks_ok = true,
		.motor_inhibited_ok = true,
		.sensors_ok = true,
		.can_init_ok = true,
		.bus_health_ok = true,
	};
	int err;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	err = boot_mgr_try_confirm(&health);
	if (err == 0) {
		shell_print(sh, "Active slot confirmed.");
	} else {
		shell_error(sh, "Confirmation failed (%d).", err);
	}
	return err;
}

static int cmd_boot_swap(const struct shell *sh, size_t argc, char **argv)
{
	int err;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "Validating inactive slot & requesting SWAP_BANK reboot...");
	err = boot_mgr_activate_inactive_and_reboot();
	shell_error(sh, "Swap refused/failed (%d).", err);
	return err;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	sub_boot,
	SHELL_CMD(status, NULL, "Show dual-bank bootloader, slot, and CRC status", cmd_boot_status),
	SHELL_CMD(crc, NULL, "Run hardware CRC-32/ISO-HDLC self-test", cmd_boot_crc),
	SHELL_CMD(confirm, NULL, "Confirm active trial image (manual override)", cmd_boot_confirm),
	SHELL_CMD(swap, NULL, "Verify inactive slot, swap banks, and reboot", cmd_boot_swap),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(boot, &sub_boot, "Dual-bank bootloader management commands", NULL);
