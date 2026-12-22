/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * STM32C552 hardware CRC-32/ISO-HDLC implementation.
 */

#include "boot_crc.h"
#include "boot_contract.h"

#include "stm32c5xx.h"
#include "stm32c5xx_ll_bus.h"
#include "stm32c5xx_ll_crc.h"

void boot_crc_init(void)
{
	LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_CRC);

	LL_CRC_SetPolynomialSize(CRC, LL_CRC_POLY_SIZE_32B);
	LL_CRC_SetPolynomialCoef(CRC, LL_CRC_DEFAULT_CRC32_POLY);
	LL_CRC_SetInitialData(CRC, LL_CRC_DEFAULT_CRC_INITVALUE);
	LL_CRC_SetInputDataReverseMode(CRC, LL_CRC_INDATA_REVERSE_BYTE);
	LL_CRC_SetOutputDataReverseMode(CRC, LL_CRC_OUTDATA_REVERSE_BIT);
	LL_CRC_ResetCRCCalculationUnit(CRC);
}

void boot_crc_deinit(void)
{
	LL_CRC_ResetCRCCalculationUnit(CRC);
	LL_AHB1_GRP1_ForceReset(LL_AHB1_GRP1_PERIPH_CRC);
	LL_AHB1_GRP1_ReleaseReset(LL_AHB1_GRP1_PERIPH_CRC);
	LL_AHB1_GRP1_DisableClock(LL_AHB1_GRP1_PERIPH_CRC);
}

uint32_t boot_crc32_compute(const void *data, size_t len)
{
	const uint8_t *p = (const uint8_t *)data;
	size_t remaining = len;

	LL_CRC_ResetCRCCalculationUnit(CRC);

	/* Feed leading unaligned bytes so word loop reads 32-bit aligned addresses */
	while ((remaining > 0U) && ((((uintptr_t)p) & 3U) != 0U)) {
		LL_CRC_FeedData8(CRC, *p++);
		remaining--;
	}

	/*
	 * With LL_CRC_INDATA_REVERSE_BYTE, a 32-bit write shifts MSB first.
	 * Byte-swap little-endian words via __REV so bytes enter in increasing
	 * address order while keeping the same REV_IN mode for the 0..3 byte tail.
	 */
	while (remaining >= 4U) {
		uint32_t word;

		memcpy(&word, p, sizeof(word));
		LL_CRC_FeedData32(CRC, __REV(word));
		p += 4U;
		remaining -= 4U;
	}

	/* Handle non-word-aligned tail without any padding bytes */
	while (remaining > 0U) {
		LL_CRC_FeedData8(CRC, *p++);
		remaining--;
	}

	return LL_CRC_ReadData32(CRC) ^ 0xFFFFFFFFUL;
}

bool boot_crc_selftest(void)
{
	static const uint8_t check_vec[9] = {
		'1', '2', '3', '4', '5', '6', '7', '8', '9'
	};

	return boot_crc32_compute(check_vec, sizeof(check_vec)) == BOOT_CRC32_CHECK_VALUE;
}
