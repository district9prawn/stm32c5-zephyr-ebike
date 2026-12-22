/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C552 flash programming (16-byte ECC quad-word), ECC-monitored reads,
 * and RM0522 §6.3.11 option-byte SWAP_BANK helpers for the first-stage bootloader.
 */

#ifndef BOOT_FLASH_H_
#define BOOT_FLASH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Clear any latched software/hardware double-bit ECC error state prior to reading.
 */
void boot_flash_ecc_clear(void);

/**
 * Return true if a double-bit ECC fault occurred since the last boot_flash_ecc_clear().
 */
bool boot_flash_ecc_faulted(void);

/**
 * Copy len bytes from flash address src into dst while monitoring for ECCD faults.
 * Returns true if the read completed without an uncorrectable ECC error.
 */
bool boot_flash_safe_read(uint32_t src_addr, void *dst, size_t len);

/**
 * Compute hardware CRC-32/ISO-HDLC over [flash_addr, flash_addr + len) while
 * monitoring for double-bit ECC faults. Returns true on ECC-clean read.
 */
bool boot_flash_safe_crc32(uint32_t flash_addr, size_t len, uint32_t *out_crc);

/**
 * Compare two flash regions byte-for-byte under ECC fault monitoring.
 * Returns true only if both regions read cleanly without ECC faults and match.
 */
bool boot_flash_safe_equal(uint32_t addr_a, uint32_t addr_b, size_t len);

/**
 * Program a single virgin 16-byte aligned flash quad-word (4 x uint32_t) and
 * verify by ECC-monitored readback. Never overwrites a non-virgin block.
 */
bool boot_flash_program_block16(uint32_t flash_addr, const uint32_t words[4]);

/**
 * Execute the RM0522 §6.3.11 / §6.4.3 SWAP_BANK modification sequence to select
 * target_swap (0 = physical bank 1 at 0x08000000, 1 = physical bank 2 at 0x08000000),
 * verify OPTSR_CUR and error flags, relock OPTLOCK, and trigger NVIC_SystemReset().
 * Returns false only if option-byte programming failed (does not return on success).
 */
bool boot_flash_request_bank_swap_and_reset(uint32_t target_swap);

#endif /* BOOT_FLASH_H_ */
