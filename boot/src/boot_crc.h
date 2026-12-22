/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C552 hardware CRC-32/ISO-HDLC helper for the first-stage bootloader.
 */

#ifndef BOOT_CRC_H_
#define BOOT_CRC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Enable CRC peripheral clock and configure CRC-32/ISO-HDLC:
 *   poly = 0x04C11DB7, init = 0xFFFFFFFF, refIn = true, refOut = true, xorOut = 0xFFFFFFFF.
 */
void boot_crc_init(void);

/**
 * Quiesce and disable CRC peripheral clock prior to application handoff.
 */
void boot_crc_deinit(void);

/**
 * Verify hardware CRC matches the standard check vector ("123456789" -> 0xCBF43926).
 */
bool boot_crc_selftest(void);

/**
 * Compute CRC-32/ISO-HDLC over [data, data + len) in increasing byte-address order.
 */
uint32_t boot_crc32_compute(const void *data, size_t len);

#endif /* BOOT_CRC_H_ */
