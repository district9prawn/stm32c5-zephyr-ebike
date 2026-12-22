/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C552CET6 minimal dual-bank first-stage bootloader.
 *
 * Responsibilities:
 *  1. Keep motor outputs inhibited (placeholder hook until hardware is defined).
 *  2. Snapshot and clear sticky RCC->RSR reset flags; refresh HW IWDG if enabled.
 *  3. Validate active application on EVERY boot (metadata CRC, marker truth table,
 *     vector bounds, and full hardware CRC-32/ISO-HDLC under ECC-NMI protection).
 *  4. Enforce 2-attempt trial rollback (and immediate rollback on IWDG timeout
 *     after a recorded trial attempt) using flash-backed 16-byte attempt markers.
 *  5. Before fallback swap, verify inactive bootloader mirror AND full inactive
 *     confirmed application. Never swap to an unverified or trial inactive bank.
 *  6. Quiesce peripherals/core state (48 MHz reset clock, MSPLIM=0, CONTROL=0,
 *     VTOR=0x08002000) and jump cleanly to Zephyr.
 */

#include <stdbool.h>
#include <stdint.h>

#include "boot_contract.h"
#include "boot_crc.h"
#include "boot_flash.h"

#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_flash.h"
#include "stm32c5xx_ll_gpio.h"
#include "stm32c5xx_ll_icache.h"
#include "stm32c5xx_ll_iwdg.h"
#include "stm32c5xx_ll_rcc.h"

/*
 * Trial watchdog timeout (~8.0 s on 32 kHz LSI):
 *   prescaler = 64 -> 500 Hz tick; reload = 3999 -> (4000 / 500) = 8.0 s.
 */
#define BOOT_TRIAL_IWDG_PRESCALER   LL_IWDG_PRESCALER_64
#define BOOT_TRIAL_IWDG_RELOAD      3999U
#define BOOT_IWDG_READY_LOOPS       2000000UL

struct boot_validation_result {
	bool valid;
	enum boot_slot_state state;
	struct boot_meta_header hdr;
	uint32_t initial_msp;
	uint32_t reset_vector;
};

static void boot_motor_inhibit_placeholder(void)
{
	/*
	 * TODO: Drive hardware motor-driver disable / gate-inhibit GPIO safe
	 * once the inverter / gate-driver pinout is finalized.
	 */
}

static void boot_iwdg_refresh_if_hw_enabled(void)
{
	if (LL_FLASH_OB_GetIWDGSelection(FLASH) == LL_FLASH_OB_IWDG_HW) {
		LL_IWDG_ReloadCounter(IWDG);
	}
}

static bool boot_iwdg_arm_trial(void)
{
	uint32_t loops = BOOT_IWDG_READY_LOOPS;

	LL_IWDG_Enable(IWDG);
	LL_IWDG_EnableWriteAccess(IWDG);
	LL_IWDG_SetPrescaler(IWDG, BOOT_TRIAL_IWDG_PRESCALER);
	LL_IWDG_SetReloadCounter(IWDG, BOOT_TRIAL_IWDG_RELOAD);

	while (LL_IWDG_IsReady(IWDG) == 0U) {
		if (--loops == 0U) {
			return false;
		}
	}

	LL_IWDG_ReloadCounter(IWDG);
	return true;
}

static bool boot_validate_bank(uint32_t app_base,
			       uint32_t meta_base,
			       struct boot_validation_result *out)
{
	struct boot_meta_page_record rec;
	uint32_t vectors[2];
	uint32_t meta_crc;
	uint32_t image_crc;
	enum boot_slot_state state;

	out->valid = false;
	out->state = BOOT_SLOT_INVALID;

	/* 1. Read all 6 metadata blocks (0x00..0x5F) under ECC monitoring */
	if (!boot_flash_safe_read(meta_base, &rec, sizeof(rec))) {
		return false;
	}

	/* 2. Validate immutable metadata header fields and metadata CRC32 over [0x00, 0x1C) */
	if ((rec.hdr.magic != BOOT_META_MAGIC) ||
	    (rec.hdr.format_version != BOOT_FORMAT_VERSION_1) ||
	    (rec.hdr.target_id != BOOT_TARGET_ID_STM32C552) ||
	    (rec.hdr.reserved != 0UL)) {
		return false;
	}

	meta_crc = boot_crc32_compute(&rec.hdr, offsetof(struct boot_meta_header, meta_crc32));
	if (meta_crc != rec.hdr.meta_crc32) {
		return false;
	}

	/* 3. Validate marker truth table */
	state = boot_decode_slot_state(&rec);
	if (state == BOOT_SLOT_INVALID) {
		return false;
	}

	/* 4. Bounds-check image_size before reading vectors or computing end address */
	if ((rec.hdr.image_size < BOOT_APP_MIN_SIZE) ||
	    (rec.hdr.image_size > BOOT_APP_MAX_SIZE)) {
		return false;
	}

	/* 5. Read and validate vector table (even inactive bank is linked for lower window) */
	if (!boot_flash_safe_read(app_base, vectors, sizeof(vectors))) {
		return false;
	}
	if (!boot_validate_vectors(vectors[0], vectors[1], rec.hdr.image_size)) {
		return false;
	}

	/* 6. Compute hardware CRC32 over exact [app_base, app_base + image_size) under ECC */
	boot_iwdg_refresh_if_hw_enabled();
	if (!boot_flash_safe_crc32(app_base, rec.hdr.image_size, &image_crc)) {
		return false;
	}
	if (image_crc != rec.hdr.image_crc32) {
		return false;
	}

	out->valid = true;
	out->state = state;
	out->hdr = rec.hdr;
	out->initial_msp = vectors[0];
	out->reset_vector = vectors[1];
	return true;
}

__attribute__((noreturn))
static void boot_jump_to_app(uint32_t app_msp, uint32_t app_reset_vec)
{
	/* Quiesce bootloader peripherals */
	boot_crc_deinit();

	/* Disable interrupts and stop SysTick */
	__disable_irq();
	SysTick->CTRL = 0U;
	SysTick->LOAD = 0U;
	SysTick->VAL = 0U;

	/* Disable and clear all NVIC interrupts */
	for (uint32_t i = 0U; i < 8U; i++) {
		NVIC->ICER[i] = 0xFFFFFFFFUL;
		NVIC->ICPR[i] = 0xFFFFFFFFUL;
	}

	/* Ensure ICACHE is disabled and clean for Zephyr soc_early_init_hook() */
	if (LL_ICACHE_IsEnabled(ICACHE) != 0U) {
		LL_ICACHE_Disable(ICACHE);
		LL_ICACHE_Invalidate(ICACHE);
	}

	/*
	 * Restore Cortex-M33 reset-compatible core state:
	 * clear MSPLIM/PSPLIM before changing MSP (Zephyr uses HW stack protection).
	 */
	__set_BASEPRI(0U);
	__set_FAULTMASK(0U);
	__set_CONTROL(0U);
	__set_MSPLIM(0U);
	__set_PSPLIM(0U);

	SCB->VTOR = BOOT_ACTIVE_APP_ADDR;
	__DSB();
	__ISB();

	/* Switch MSP and branch directly to Reset_Handler without touching old stack */
	__asm volatile (
		"msr msp, %0\n"
		"isb\n"
		"bx  %1\n"
		:
		: "r" (app_msp), "r" (app_reset_vec)
		: "memory"
	);

	for (;;) {
		__NOP();
	}
}

__attribute__((noreturn))
void boot_fatal_recovery(void)
{
	boot_motor_inhibit_placeholder();

	/*
	 * Indicate unrecoverable dual-bank fault by blinking User LED (PE2)
	 * and hold safely for SWD service recovery without swapping or resetting.
	 */
	LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOE);
	LL_GPIO_SetPinMode(GPIOE, LL_GPIO_PIN_2, LL_GPIO_MODE_OUTPUT);
	LL_GPIO_SetPinOutputType(GPIOE, LL_GPIO_PIN_2, LL_GPIO_OUTPUT_PUSHPULL);
	LL_GPIO_SetPinPull(GPIOE, LL_GPIO_PIN_2, LL_GPIO_PULL_NO);

	for (;;) {
		LL_GPIO_TogglePin(GPIOE, LL_GPIO_PIN_2);
		boot_iwdg_refresh_if_hw_enabled();
		for (volatile uint32_t d = 0U; d < 1200000UL; d++) {
			__NOP();
		}
	}
}

__attribute__((noreturn))
static void boot_attempt_fallback(void)
{
	struct boot_validation_result inactive;
	uint32_t cur_swap;
	uint32_t target_swap;

	/*
	 * Never swap banks unless the inactive bootloader mirror matches active
	 * page 0 byte-for-byte under ECC protection.
	 */
	if (!boot_flash_safe_equal(BOOT_ACTIVE_LOADER_ADDR,
				   BOOT_INACTIVE_LOADER_ADDR,
				   BOOT_LOADER_SIZE)) {
		boot_fatal_recovery();
	}

	/*
	 * Fallback requires a fully verified, CONFIRMED inactive application.
	 * Never automatically retry an inactive trial image.
	 */
	if (!boot_validate_bank(BOOT_INACTIVE_APP_ADDR,
				BOOT_INACTIVE_META_ADDR,
				&inactive) ||
	    (inactive.state != BOOT_SLOT_CONFIRMED)) {
		boot_fatal_recovery();
	}

	cur_swap = LL_FLASH_OB_IsBankSwapped(FLASH);
	target_swap = (cur_swap == 0U) ? 1U : 0U;

	/* Does not return on success; falls through to safe recovery on failure */
	(void)boot_flash_request_bank_swap_and_reset(target_swap);
	boot_fatal_recovery();
}

__attribute__((noreturn))
void boot_main(void)
{
	bool iwdg_reset;
	struct boot_validation_result active;

	/* Step 1: Keep motor outputs safe (placeholder) & snapshot/clear reset flags */
	boot_motor_inhibit_placeholder();
	boot_iwdg_refresh_if_hw_enabled();

	iwdg_reset = (LL_RCC_IsActiveFlag_IWDGRST() != 0U);
	LL_RCC_ForceClearResetFlags();
	LL_RCC_ReleaseClearResetFlags();

	/* Initialize hardware CRC-32/ISO-HDLC and run built-in self-check */
	boot_crc_init();
	if (!boot_crc_selftest()) {
		boot_fatal_recovery();
	}

	/* Step 2: Validate the active application on EVERY boot */
	if (!boot_validate_bank(BOOT_ACTIVE_APP_ADDR,
				BOOT_ACTIVE_META_ADDR,
				&active)) {
		boot_attempt_fallback();
	}

	/* Step 3: Confirmed boots perform zero metadata writes and jump directly */
	if (active.state == BOOT_SLOT_CONFIRMED) {
		boot_jump_to_app(active.initial_msp, active.reset_vector);
	}

	/* Trial state handling */
	if (active.state == BOOT_SLOT_TRIAL_2) {
		/* Both trial attempts already consumed -> roll back */
		boot_attempt_fallback();
	}

	if ((active.state == BOOT_SLOT_TRIAL_1) && iwdg_reset) {
		/* IWDG timeout following a recorded trial attempt -> immediate rollback */
		boot_attempt_fallback();
	}

	/* Record and readback-verify the next trial attempt BEFORE jumping */
	{
		uint32_t marker[4];
		uint32_t marker_addr;

		if (active.state == BOOT_SLOT_TRIAL_0) {
			boot_fill_marker_attempt1(marker);
			marker_addr = BOOT_ACTIVE_META_ADDR + BOOT_META_ATTEMPT1_OFFSET;
		} else {
			boot_fill_marker_attempt2(marker);
			marker_addr = BOOT_ACTIVE_META_ADDR + BOOT_META_ATTEMPT2_OFFSET;
		}

		if (!boot_flash_program_block16(marker_addr, marker)) {
			boot_attempt_fallback();
		}
	}

	/* Arm trial IWDG before handing off to Zephyr */
	if (!boot_iwdg_arm_trial()) {
		boot_attempt_fallback();
	}

	boot_jump_to_app(active.initial_msp, active.reset_vector);
}
