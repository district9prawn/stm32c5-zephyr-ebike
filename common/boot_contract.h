/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shared dual-bank bootloader / application / packager contract for STM32C552CET6.
 */

#ifndef COMMON_BOOT_CONTRACT_H_
#define COMMON_BOOT_CONTRACT_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * STM32C552CET6 Dual-Bank Flash & SRAM Memory Map
 * -------------------------------------------------------------------------- */

#define BOOT_FLASH_BASE               0x08000000UL
#define BOOT_FLASH_TOTAL_SIZE         0x00080000UL /* 512 KiB */
#define BOOT_BANK_SIZE                0x00040000UL /* 256 KiB per bank */
#define BOOT_PAGE_SIZE                0x00002000UL /* 8 KiB erase page */
#define BOOT_WRITE_BLOCK_SIZE         16U          /* 128-bit ECC quad-word */

#define BOOT_LOADER_OFFSET            0x00000000UL
#define BOOT_LOADER_SIZE              0x00002000UL /* 8 KiB (Page 0) */

#define BOOT_APP_OFFSET               0x00002000UL /* Pages 1..30 */
#define BOOT_APP_MAX_SIZE             0x0003C000UL /* 240 KiB */
#define BOOT_APP_MIN_SIZE             256U         /* Must cover Cortex-M vector table */

#define BOOT_META_OFFSET              0x0003E000UL /* Page 31 */
#define BOOT_META_SIZE                0x00002000UL /* 8 KiB */

/* Logical CPU addresses (active = lower bank, inactive = upper bank) */
#define BOOT_ACTIVE_LOADER_ADDR       (BOOT_FLASH_BASE + BOOT_LOADER_OFFSET)
#define BOOT_ACTIVE_APP_ADDR          (BOOT_FLASH_BASE + BOOT_APP_OFFSET)
#define BOOT_ACTIVE_META_ADDR         (BOOT_FLASH_BASE + BOOT_META_OFFSET)

#define BOOT_INACTIVE_LOADER_ADDR     (BOOT_FLASH_BASE + BOOT_BANK_SIZE + BOOT_LOADER_OFFSET)
#define BOOT_INACTIVE_APP_ADDR        (BOOT_FLASH_BASE + BOOT_BANK_SIZE + BOOT_APP_OFFSET)
#define BOOT_INACTIVE_META_ADDR       (BOOT_FLASH_BASE + BOOT_BANK_SIZE + BOOT_META_OFFSET)

/* Usable SRAM range for validating initial MSP (128 KiB on STM32C552CET6) */
#define BOOT_SRAM_BASE                0x20000000UL
#define BOOT_SRAM_SIZE                0x00020000UL
#define BOOT_SRAM_END                 (BOOT_SRAM_BASE + BOOT_SRAM_SIZE)

/* --------------------------------------------------------------------------
 * Metadata & Package Manifest Constants (Version 1)
 * -------------------------------------------------------------------------- */

#define BOOT_META_MAGIC               0x424D3543UL /* "C5MB" little-endian */
#define BOOT_PKG_MAGIC                0x50463543UL /* "C5FP" little-endian */
#define BOOT_FORMAT_VERSION_1         1UL

/* Target hardware identifier: WeAct STM32C552CET6 eBike controller */
#define BOOT_TARGET_ID_STM32C552      0xC552EB01UL

/* CRC-32/ISO-HDLC self-test vector: ASCII "123456789" -> 0xCBF43926 */
#define BOOT_CRC32_CHECK_VALUE        0xCBF43926UL

/* Byte offsets inside each bank's 8 KiB metadata page (16-byte ECC aligned) */
#define BOOT_META_HDR_OFFSET          0x00U /* 32 bytes (2 x 16-byte blocks) */
#define BOOT_META_COMMIT_OFFSET       0x20U /* 16 bytes */
#define BOOT_META_CONFIRM_OFFSET      0x30U /* 16 bytes */
#define BOOT_META_ATTEMPT1_OFFSET     0x40U /* 16 bytes */
#define BOOT_META_ATTEMPT2_OFFSET     0x50U /* 16 bytes */
#define BOOT_META_TOTAL_USED_BYTES    0x60U /* 96 bytes (6 x 16-byte blocks) */

/*
 * Immutable metadata header (32 bytes = 2 x 16-byte ECC rows).
 * Little-endian 32-bit fields; meta_crc32 covers bytes [0x00, 0x1C).
 */
struct boot_meta_header {
	/* Block 0 (0x00..0x0F) */
	uint32_t magic;
	uint32_t format_version;
	uint32_t image_size;
	uint32_t fw_version;
	/* Block 1 (0x10..0x1F) */
	uint32_t image_crc32;
	uint32_t target_id;
	uint32_t reserved;
	uint32_t meta_crc32;
};

/*
 * OpenCyphal firmware package manifest (32 bytes), prepended to the raw linked
 * application binary in .pkg files fetched via uavcan.file.Read.
 */
struct boot_pkg_manifest {
	uint32_t magic;
	uint32_t format_version;
	uint32_t image_size;
	uint32_t fw_version;
	uint32_t image_crc32;
	uint32_t target_id;
	uint32_t reserved;
	uint32_t manifest_crc32;
};

/* Full 96-byte metadata image read from a bank's metadata page */
struct boot_meta_page_record {
	struct boot_meta_header hdr;
	uint32_t commit[4];
	uint32_t confirm[4];
	uint32_t attempt1[4];
	uint32_t attempt2[4];
};

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(struct boot_meta_header) == 32U, "boot_meta_header must be 32 bytes");
_Static_assert(sizeof(struct boot_pkg_manifest) == 32U, "boot_pkg_manifest must be 32 bytes");
_Static_assert(sizeof(struct boot_meta_page_record) == BOOT_META_TOTAL_USED_BYTES,
	       "boot_meta_page_record must be 96 bytes");
#endif

/*
 * Distinct exact 16-byte (4 x uint32_t) write-once marker patterns.
 * All-0xFF means absent; any other value is rejected as corrupt/partial.
 */
#define BOOT_MARKER_COMMIT_W0         0x434F4D4DUL /* "MMOC" */
#define BOOT_MARKER_COMMIT_W1         0x49545F31UL /* "1_TI" */
#define BOOT_MARKER_COMMIT_W2         0xA55A3CC3UL
#define BOOT_MARKER_COMMIT_W3         0x5AA5C33CUL

#define BOOT_MARKER_CONFIRM_W0        0x434F4E46UL /* "FNOC" */
#define BOOT_MARKER_CONFIRM_W1        0x49524D31UL /* "1MRI" */
#define BOOT_MARKER_CONFIRM_W2        0x96696996UL
#define BOOT_MARKER_CONFIRM_W3        0x69969669UL

#define BOOT_MARKER_ATTEMPT1_W0       0x54525931UL /* "1YRT" */
#define BOOT_MARKER_ATTEMPT1_W1       0x424F4F54UL /* "TOOB" */
#define BOOT_MARKER_ATTEMPT1_W2       0x1E2D3C4BUL
#define BOOT_MARKER_ATTEMPT1_W3       0xE1D2C3B4UL

#define BOOT_MARKER_ATTEMPT2_W0       0x54525932UL /* "2YRT" */
#define BOOT_MARKER_ATTEMPT2_W1       0x424F4F54UL /* "TOOB" */
#define BOOT_MARKER_ATTEMPT2_W2       0x2D3C4B5AUL
#define BOOT_MARKER_ATTEMPT2_W3       0xD2C3B4A5UL

enum boot_marker_status {
	BOOT_MARKER_ABSENT = 0,
	BOOT_MARKER_PRESENT = 1,
	BOOT_MARKER_CORRUPT = 2,
};

enum boot_slot_state {
	BOOT_SLOT_INVALID = 0,
	BOOT_SLOT_TRIAL_0 = 1,   /* Committed, 0 trial attempts recorded */
	BOOT_SLOT_TRIAL_1 = 2,   /* Committed, 1 trial attempt recorded */
	BOOT_SLOT_TRIAL_2 = 3,   /* Committed, 2 trial attempts recorded (exhausted) */
	BOOT_SLOT_CONFIRMED = 4, /* Committed + confirmed (0, 1, or 2 sequential attempts) */
};

static inline bool boot_block_is_erased(const uint32_t blk[4])
{
	return (blk[0] == 0xFFFFFFFFUL) && (blk[1] == 0xFFFFFFFFUL) &&
	       (blk[2] == 0xFFFFFFFFUL) && (blk[3] == 0xFFFFFFFFUL);
}

static inline enum boot_marker_status boot_check_marker(const uint32_t blk[4],
							uint32_t w0, uint32_t w1,
							uint32_t w2, uint32_t w3)
{
	if (boot_block_is_erased(blk)) {
		return BOOT_MARKER_ABSENT;
	}
	if ((blk[0] == w0) && (blk[1] == w1) && (blk[2] == w2) && (blk[3] == w3)) {
		return BOOT_MARKER_PRESENT;
	}
	return BOOT_MARKER_CORRUPT;
}

static inline void boot_fill_marker_commit(uint32_t blk[4])
{
	blk[0] = BOOT_MARKER_COMMIT_W0;
	blk[1] = BOOT_MARKER_COMMIT_W1;
	blk[2] = BOOT_MARKER_COMMIT_W2;
	blk[3] = BOOT_MARKER_COMMIT_W3;
}

static inline void boot_fill_marker_confirm(uint32_t blk[4])
{
	blk[0] = BOOT_MARKER_CONFIRM_W0;
	blk[1] = BOOT_MARKER_CONFIRM_W1;
	blk[2] = BOOT_MARKER_CONFIRM_W2;
	blk[3] = BOOT_MARKER_CONFIRM_W3;
}

static inline void boot_fill_marker_attempt1(uint32_t blk[4])
{
	blk[0] = BOOT_MARKER_ATTEMPT1_W0;
	blk[1] = BOOT_MARKER_ATTEMPT1_W1;
	blk[2] = BOOT_MARKER_ATTEMPT1_W2;
	blk[3] = BOOT_MARKER_ATTEMPT1_W3;
}

static inline void boot_fill_marker_attempt2(uint32_t blk[4])
{
	blk[0] = BOOT_MARKER_ATTEMPT2_W0;
	blk[1] = BOOT_MARKER_ATTEMPT2_W1;
	blk[2] = BOOT_MARKER_ATTEMPT2_W2;
	blk[3] = BOOT_MARKER_ATTEMPT2_W3;
}

/*
 * Decode legal (Commit, Confirmed, Attempt1, Attempt2) marker combinations.
 * Rejects any missing commit, out-of-order attempt (Att1 absent + Att2 present),
 * or partial/corrupt block.
 */
static inline enum boot_slot_state
boot_decode_slot_state(const struct boot_meta_page_record *rec)
{
	enum boot_marker_status st_commit;
	enum boot_marker_status st_confirm;
	enum boot_marker_status st_att1;
	enum boot_marker_status st_att2;

	st_commit = boot_check_marker(rec->commit,
				      BOOT_MARKER_COMMIT_W0, BOOT_MARKER_COMMIT_W1,
				      BOOT_MARKER_COMMIT_W2, BOOT_MARKER_COMMIT_W3);
	st_confirm = boot_check_marker(rec->confirm,
				       BOOT_MARKER_CONFIRM_W0, BOOT_MARKER_CONFIRM_W1,
				       BOOT_MARKER_CONFIRM_W2, BOOT_MARKER_CONFIRM_W3);
	st_att1 = boot_check_marker(rec->attempt1,
				    BOOT_MARKER_ATTEMPT1_W0, BOOT_MARKER_ATTEMPT1_W1,
				    BOOT_MARKER_ATTEMPT1_W2, BOOT_MARKER_ATTEMPT1_W3);
	st_att2 = boot_check_marker(rec->attempt2,
				    BOOT_MARKER_ATTEMPT2_W0, BOOT_MARKER_ATTEMPT2_W1,
				    BOOT_MARKER_ATTEMPT2_W2, BOOT_MARKER_ATTEMPT2_W3);

	if (st_commit != BOOT_MARKER_PRESENT) {
		return BOOT_SLOT_INVALID;
	}
	if ((st_confirm == BOOT_MARKER_CORRUPT) ||
	    (st_att1 == BOOT_MARKER_CORRUPT) ||
	    (st_att2 == BOOT_MARKER_CORRUPT)) {
		return BOOT_SLOT_INVALID;
	}
	/* Out-of-order attempts are illegal */
	if ((st_att1 == BOOT_MARKER_ABSENT) && (st_att2 == BOOT_MARKER_PRESENT)) {
		return BOOT_SLOT_INVALID;
	}

	if (st_confirm == BOOT_MARKER_PRESENT) {
		/* (OK, OK, FF/OK, FF/OK) with sequential attempts -> valid CONFIRMED */
		return BOOT_SLOT_CONFIRMED;
	}

	/* Trial states (commit present, confirm absent) */
	if (st_att1 == BOOT_MARKER_ABSENT) {
		return BOOT_SLOT_TRIAL_0;
	}
	if (st_att2 == BOOT_MARKER_ABSENT) {
		return BOOT_SLOT_TRIAL_1;
	}
	return BOOT_SLOT_TRIAL_2;
}

/*
 * Validate initial Cortex-M vector table words (initial MSP and Reset_Handler).
 * Note: even an inactive bank image is linked to execute at BOOT_ACTIVE_APP_ADDR.
 */
static inline bool boot_validate_vectors(uint32_t initial_msp,
					 uint32_t reset_vector,
					 uint32_t image_size)
{
	uint32_t reset_addr;

	if ((image_size < BOOT_APP_MIN_SIZE) || (image_size > BOOT_APP_MAX_SIZE)) {
		return false;
	}

	/* Initial MSP must be 8-byte aligned and within usable SRAM (top-of-stack allowed) */
	if (((initial_msp & 0x7UL) != 0UL) ||
	    (initial_msp < (BOOT_SRAM_BASE + 8UL)) ||
	    (initial_msp > BOOT_SRAM_END)) {
		return false;
	}

	/* Reset vector must have Thumb bit (bit 0) set and point inside linked app range */
	if ((reset_vector & 1UL) == 0UL) {
		return false;
	}
	reset_addr = reset_vector & ~1UL;
	if ((reset_addr < BOOT_ACTIVE_APP_ADDR) ||
	    (reset_addr >= (BOOT_ACTIVE_APP_ADDR + image_size))) {
		return false;
	}

	return true;
}

#ifdef __cplusplus
}
#endif

#endif /* COMMON_BOOT_CONTRACT_H_ */
