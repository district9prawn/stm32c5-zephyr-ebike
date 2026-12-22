/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C552 flash programming, ECC monitoring, and bank-swap implementation.
 */

#include "boot_flash.h"
#include "boot_contract.h"
#include "boot_crc.h"

#include "stm32c5xx.h"
#include "stm32c5xx_ll_flash.h"
#include "stm32c5xx_ll_icache.h"

extern volatile uint32_t g_boot_ecc_fault;

#define BOOT_FLASH_WAIT_LOOPS 2000000UL

static bool boot_flash_wait_idle(void)
{
	uint32_t loops = BOOT_FLASH_WAIT_LOOPS;

	while (LL_FLASH_IsActiveFlag(FLASH, LL_FLASH_FLAG_STATUS_ALL) != 0U) {
		if (--loops == 0U) {
			return false;
		}
	}
	return true;
}

static bool boot_flash_unlock(void)
{
	if (LL_FLASH_IsLocked(FLASH) != 0U) {
		LL_FLASH_SetUnlockKey(FLASH, LL_FLASH_KEY1);
		LL_FLASH_SetUnlockKey(FLASH, LL_FLASH_KEY2);
	}
	return (LL_FLASH_IsLocked(FLASH) == 0U);
}

static bool boot_flash_ob_unlock(void)
{
	if (LL_FLASH_OB_IsLocked(FLASH) != 0U) {
		LL_FLASH_OB_SetUnlockKey(FLASH, LL_FLASH_OB_OPTKEY1);
		LL_FLASH_OB_SetUnlockKey(FLASH, LL_FLASH_OB_OPTKEY2);
	}
	return (LL_FLASH_OB_IsLocked(FLASH) == 0U);
}

void boot_flash_ecc_clear(void)
{
	if (LL_FLASH_IsActiveFlag_ECCD(FLASH) != 0U) {
		LL_FLASH_ClearFlag_ECCD(FLASH);
	}
	g_boot_ecc_fault = 0U;
	__DSB();
}

bool boot_flash_ecc_faulted(void)
{
	__DSB();
	if (LL_FLASH_IsActiveFlag_ECCD(FLASH) != 0U) {
		LL_FLASH_ClearFlag_ECCD(FLASH);
		g_boot_ecc_fault = 1U;
	}
	return (g_boot_ecc_fault != 0U);
}

bool boot_flash_safe_read(uint32_t src_addr, void *dst, size_t len)
{
	const volatile uint8_t *src = (const volatile uint8_t *)(uintptr_t)src_addr;
	uint8_t *out = (uint8_t *)dst;

	boot_flash_ecc_clear();

	for (size_t i = 0U; i < len; i++) {
		out[i] = src[i];
	}

	return !boot_flash_ecc_faulted();
}

bool boot_flash_safe_crc32(uint32_t flash_addr, size_t len, uint32_t *out_crc)
{
	uint32_t crc;

	boot_flash_ecc_clear();
	crc = boot_crc32_compute((const void *)(uintptr_t)flash_addr, len);
	if (boot_flash_ecc_faulted()) {
		return false;
	}

	*out_crc = crc;
	return true;
}

bool boot_flash_safe_equal(uint32_t addr_a, uint32_t addr_b, size_t len)
{
	const volatile uint32_t *pa = (const volatile uint32_t *)(uintptr_t)addr_a;
	const volatile uint32_t *pb = (const volatile uint32_t *)(uintptr_t)addr_b;
	size_t words = len / sizeof(uint32_t);

	if ((len % sizeof(uint32_t)) != 0U) {
		return false;
	}

	boot_flash_ecc_clear();

	for (size_t i = 0U; i < words; i++) {
		if (pa[i] != pb[i]) {
			return false;
		}
	}

	return !boot_flash_ecc_faulted();
}

bool boot_flash_program_block16(uint32_t flash_addr, const uint32_t words[4])
{
	volatile uint32_t *dest = (volatile uint32_t *)(uintptr_t)flash_addr;
	uint32_t verify[4];
	bool ok = false;

	/* Require 16-byte ECC alignment inside main flash */
	if (((flash_addr & (BOOT_WRITE_BLOCK_SIZE - 1U)) != 0U) ||
	    (flash_addr < BOOT_FLASH_BASE) ||
	    ((flash_addr + BOOT_WRITE_BLOCK_SIZE) > (BOOT_FLASH_BASE + BOOT_FLASH_TOTAL_SIZE))) {
		return false;
	}

	/* Verify target quad-word is completely virgin (0xFF x 16) without ECC faults */
	if (!boot_flash_safe_read(flash_addr, verify, sizeof(verify))) {
		return false;
	}
	if (!boot_block_is_erased(verify)) {
		return false;
	}

	/* RM0522 / STM32C5: ICACHE must be disabled during flash programming */
	if (LL_ICACHE_IsEnabled(ICACHE) != 0U) {
		LL_ICACHE_Disable(ICACHE);
	}

	if (!boot_flash_wait_idle()) {
		return false;
	}

	LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL | LL_FLASH_FLAG_EOP);

	if (!boot_flash_unlock()) {
		return false;
	}

	LL_FLASH_EnableProgramming(FLASH);
	if (LL_FLASH_IsEnabledProgramming(FLASH) == 0U) {
		LL_FLASH_Lock(FLASH);
		return false;
	}

	/* Write full 128-bit quad-word (triggers 137-bit data+ECC write automatically) */
	for (uint32_t i = 0U; i < 4U; i++) {
		dest[i] = words[i];
	}
	__DSB();

	ok = boot_flash_wait_idle();
	if (LL_FLASH_IsActiveFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL) != 0U) {
		LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL);
		ok = false;
	}
	LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_EOP);

	LL_FLASH_DisableProgramming(FLASH);
	LL_FLASH_Lock(FLASH);

	if (!ok) {
		return false;
	}

	/* Mandatory ECC-safe readback verification */
	if (!boot_flash_safe_read(flash_addr, verify, sizeof(verify))) {
		return false;
	}

	return (verify[0] == words[0]) && (verify[1] == words[1]) &&
	       (verify[2] == words[2]) && (verify[3] == words[3]);
}

bool boot_flash_request_bank_swap_and_reset(uint32_t target_swap)
{
	uint32_t target_bit = (target_swap != 0U) ? LL_FLASH_OB_BANK_SWAPPED
						  : LL_FLASH_OB_BANK_NOT_SWAPPED;

	/* RM0522 §6.3.11 step 1: check BSY, DBNE, WBNE are all 0 */
	if (!boot_flash_wait_idle()) {
		return false;
	}

	/* RM0522 §6.3.11 step 2: clear all error flags from prior operations */
	LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL | LL_FLASH_FLAG_EOP);

	/* RM0522 §6.3.11 step 3: unlock OPTLOCK */
	if (!boot_flash_ob_unlock()) {
		return false;
	}

	/* RM0522 §6.3.11 step 4: explicitly write desired SWAP_BANK in OPTSR_PRG */
	LL_FLASH_OB_SetSwapBank(FLASH, target_bit);

	/* RM0522 §6.3.11 step 5: start option-byte modification (OPTSTRT) */
	LL_FLASH_OB_StartModification(FLASH);

	/* Poll until BSY clears */
	if (!boot_flash_wait_idle()) {
		LL_FLASH_OB_Lock(FLASH);
		return false;
	}

	/* Check for OPTCHANGEERR / PGSERR / other flash errors */
	if (LL_FLASH_IsActiveFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL) != 0U) {
		LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_ERRORS_ALL);
		LL_FLASH_OB_Lock(FLASH);
		return false;
	}
	LL_FLASH_ClearFlag(FLASH, LL_FLASH_FLAG_EOP);

	/* RM0522 §6.3.11 step 6: confirm OPTSR_CUR reflects requested SWAP_BANK */
	if (LL_FLASH_OB_GetSwapBank(FLASH) != target_bit) {
		LL_FLASH_OB_Lock(FLASH);
		return false;
	}

	LL_FLASH_OB_Lock(FLASH);

	/* RM0522 §6.3.11 step 7: force system reset to apply SWAP_BANK to FLASH_OPTCR */
	__DSB();
	NVIC_SystemReset();

	for (;;) {
		__NOP();
	}
}
