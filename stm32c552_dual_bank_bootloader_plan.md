# STM32C552 Dual-Bank Bootloader Plan (Zephyr + OpenCyphal)

**Boot rule: verify the full active application CRC32 on every reset, including confirmed boots.** Never jump to an unverified image or swap to an unverified fallback. Keep a motor-output inhibition placeholder hook through boot, update and recovery until motor-drive hardware is finalized.

## 1. Architecture and flash layout

The STM32C552CET6 has 512 KiB of main flash in two 256 KiB read-while-write banks. Hardware `SWAP_BANK` remaps the entire bank, including its reset vectors. Install identical minimal first-stage bootloaders in both banks so one Zephyr binary always runs at `0x08002000`. Target 4–8 KiB for the custom loader rather than duplicating MCUboot and its slot management. Enforce the 8 KiB limit at link time.

| Logical region | Inclusive address range | Size | Physical pages in its bank |
| :--- | :--- | ---: | :--- |
| Active bootloader | `0x08000000 – 0x08001FFF` | 8 KiB | 0, write-protected |
| Active Zephyr application | `0x08002000 – 0x0803DFFF` | 240 KiB | 1–30 |
| Active metadata | `0x0803E000 – 0x0803FFFF` | 8 KiB | 31 |
| Inactive bootloader | `0x08040000 – 0x08041FFF` | 8 KiB | 0, write-protected |
| Inactive application | `0x08042000 – 0x0807DFFF` | 240 KiB | 1–30 |
| Inactive metadata | `0x0807E000 – 0x0807FFFF` | 8 KiB | 31 |

Main flash has **8 KiB erase pages and 16-byte aligned programming blocks (128 data bits + 9 SECDED ECC bits = 137-bit physical rows per RM0522 §§6.3.5, 6.3.8)**. Provision and verify both bootloader copies before enabling WRP on physical page 0 of each bank. Provision at least one verified, committed, confirmed factory application. Never erase an entire bank during updates. Keep the `BOOT_LOCK` option byte unlocked because RM0522 §§6.3.11 and 6.8.6 lock out `SWAP_BANK` changes (`OPTCHANGEERR`) when `BOOT_LOCK` is active.

## 2. Firmware package and integrity checks

The packaging tool supplies a manifest with target ID, format version, firmware version, exact binary length and expected image CRC32. Calculate the expected CRC from the final linked application binary, not from the received stream. Include the vector table and any internal binary gaps. Do not include the transport manifest, metadata page, trailing programming padding or unused flash.

**Proposed CRC convention:** CRC-32/ISO-HDLC, polynomial `0x04C11DB7`, initial value `0xFFFFFFFF`, reflected input and output, final XOR `0xFFFFFFFF`. Feed bytes in increasing address order. ASCII `123456789` must yield `0xCBF43926` on the host and MCU. Handle non-word-aligned tails without extra bytes. On the STM32C552 hardware CRC unit (`LL_CRC_INDATA_REVERSE_BYTE`, `LL_CRC_OUTDATA_REVERSE_BIT`), byte-swap 32-bit little-endian loads (`__REV`) before `LL_CRC_FeedData32()` and feed any 1–3 tail bytes with `LL_CRC_FeedData8()`, then XOR with `0xFFFFFFFF` so byte order matches the host.

Use the same validator for either bank:

1. Require a valid commit marker, supported magic, format and target, correct metadata CRC and consistent state markers. Reject incomplete or unreadable records.
2. Check `image_size` before computing an end address or reading vectors: it must cover the vector table and be at most `0x3C000` bytes.
3. Check that the initial MSP is 8-byte aligned and in usable SRAM (allow the top-of-stack address). Require a Thumb reset vector whose address with bit 0 cleared lies in `[0x08002000, 0x08002000 + image_size)`. Even an **inactive** image contains addresses linked for the lower window.
4. Compute hardware CRC32 over exactly `[image_base, image_base + image_size)` and compare with the packaged value. Read at `0x08002000` for active or `0x08042000` for inactive. Confirmation never skips this check.
5. Treat uncorrectable flash ECC during validation as a failed read, not just a CRC mismatch. Per RM0522 §6.8.5, `SBS->ECCNMIR` only masks double-ECC NMIs for OTP, EDATA data flash, and RO data — double-ECC errors (`FLASH_ECCDETR.ECCD`) in **main user flash always fire `NMI_Handler`**. Implement an `NMI_Handler` in the bootloader that checks and clears `FLASH_ECCDETR.ECCD` (write 1 to clear), invalidates ICACHE (`CACHEINV = 1`) if enabled, and sets a volatile fault flag so validation cleanly rejects the affected bank without repeatedly faulting.

CRC32 detects accidental corruption, not unauthorized updates. An unsigned SHA-256 digest also does not establish authenticity. For untrusted update sources, require a signed manifest binding the target, version, length and image digest, verified against a trusted key before accepting or executing firmware. Recheck the bootloader size budget if adding signature verification.

## 3. Persistent metadata and trial attempts

Offsets are relative to each bank's metadata page. Proposed version 1 uses little-endian 32-bit fields and separate write-once blocks:

| Offset | Size | Contents |
| :--- | ---: | :--- |
| `0x00` | 16 B | Magic, format version, image size, firmware version |
| `0x10` | 16 B | Expected image CRC32, target ID, reserved (zero), metadata CRC32 |
| `0x20` | 16 B | Commit marker, written last when installing an image |
| `0x30` | 16 B | Confirmation marker |
| `0x40` | 16 B | Trial attempt 1 |
| `0x50` | 16 B | Trial attempt 2 |

Compute the metadata CRC32 over bytes `[0x00, 0x1C)` using the same CRC convention. Exclude the CRC field and all markers. Leave unused blocks erased; do not program placeholder bytes into future marker blocks.

- Define a distinct exact 16-byte pattern for each marker. All `0xFF` means absent. Reject partial, out-of-order or unreadable markers; never repair them in place. Legal `(Commit, Confirmed, Attempt1, Attempt2)` states:
  - `(OK, OK, FF, FF)` → valid `CONFIRMED` (factory-provisioned image, 0 trial attempts)
  - `(OK, OK, OK, FF)` → valid `CONFIRMED` (confirmed on trial 1)
  - `(OK, OK, OK, OK)` → valid `CONFIRMED` (confirmed on trial 2)
  - `(OK, FF, FF, FF)` → valid `TRIAL` (0 attempts recorded)
  - `(OK, FF, OK, FF)` → valid `TRIAL` (1 attempt recorded)
  - `(OK, FF, OK, OK)` → valid `TRIAL` (2 attempts recorded — exhausted, roll back)
  - Any other combination (e.g., `Commit=FF`, `(Att1=FF, Att2=OK)`, partial patterns, or ECC fault) → `INVALID`. Read all 6 blocks (`0x00..0x5F`) under ECC-fault monitoring even for confirmed images.
- Program each 16-byte block at most once per erase and verify by readback (each 128-bit row shares a single 9-bit SECDED ECC code; overwriting a non-virgin row corrupts ECC per RM0522 §6.3.5). A failed marker write must not authorize a jump or confirmation. Account for ECC and interrupted writes; do not assume a failed write is safe to retry.
- `TRIAL` means committed but not confirmed. Record the next attempt **before** jumping. A power cut after recording consumes that attempt. Two recorded attempts permit no further trial boots.
- `CONFIRMED` means both commit and confirmation are valid. Previous attempt markers remain in place and no longer count against the image. Normal confirmed boots perform no metadata writes.

Flash markers survive complete power loss without VBAT. TAMP/RTC backup registers are optional diagnostics, not the source of truth for rollback.

## 4. Boot, rollback and confirmation

### First-stage bootloader

1. Keep motor outputs safe. Snapshot RCC reset causes, then clear latched flags so an old IWDG reset cannot invalidate a later trial. Account for any already-running watchdog.
2. Validate the active application using section 2. On failure, take the fallback path below.
3. If confirmed, hand off to Zephyr. If trial, roll back on an IWDG reset following a recorded trial attempt or when both attempts are consumed. Otherwise record and verify the next attempt, then arm the IWDG (initial target 5–10 s, subject to timing tests).
4. For handoff, quiesce loader peripherals, SysTick and pending interrupts. Keep the bootloader on the default 48 MHz reset clock so Zephyr's `soc_early_init_hook()` sees reset clock defaults. Clear Cortex-M33 `MSPLIM`/`PSPLIM`/`CONTROL`/`BASEPRI`/`FAULTMASK` (required for `CONFIG_HW_STACK_PROTECTION=y`), disable and invalidate ICACHE if enabled, set `SCB->VTOR` to `0x08002000`, apply synchronization barriers (`__DSB(); __ISB();`), load MSP from the first vector and branch to the reset vector without further use of the old stack.

**Fallback:** Verify that the inactive bootloader mirror (`0x08040000 – 0x08041FFF`) matches the active bootloader (`0x08000000 – 0x08001FFF`) byte-for-byte under ECC protection, require a committed, **confirmed** inactive application and repeat all metadata, vector and full image CRC checks before requesting a swap. Never automatically retry an inactive trial. After reset, verify the newly active image again. If no eligible fallback exists or swapping fails, keep motor outputs inhibited (placeholder hook), indicate the fault and allow service recovery via SWD. Do not alternate banks or reset indefinitely.

### Zephyr confirmation

Take over the running IWDG early. Bound the trial health-check interval; do not feed indefinitely while waiting for confirmation. Verify critical task progress, motor-output inhibition, sensor plausibility and CAN-FD initialization. A queued `uavcan.node.Heartbeat` or loopback success alone is insufficient. Define the required bus health for standalone versus networked operation before deployment.

Only after checks pass, program and verify the active confirmation block, then continue normal health-gated watchdog servicing. No metadata erase or attempt-counter reset is needed. Keep outputs inhibited during active-bank programming and account for flash stalls.

## 5. OpenCyphal update sequence

1. Accept updates only from a verified, confirmed running image. Disable motor operation and check supply stability. Validate the package target, format and size before erasing anything.
2. Erase and verify the **inactive metadata page first**, invalidating the old candidate. Then erase only the inactive application pages. Never touch the running image or either bootloader.
3. Fetch `uavcan.file.Read` chunks into a bounded buffer. Check offsets, lengths and EOF against the manifest. Assemble aligned 16-byte writes at `0x08042000`, padding only the final block with `0xFF`. Never program the same block twice on a transfer retry.
4. Read back the inactive application from flash. Verify its vectors and exact-length CRC32 against the manifest. Abort on any error without committing or swapping.
5. Write and verify the immutable metadata, then program the commit marker **last**. Leave confirmation and both attempts erased. Revalidate the committed candidate before activation.
6. Request the intended bank mapping and reset. The bootloader independently validates the new active image and starts its trial. Preserve the previous confirmed image until the new one is confirmed.

An interruption before activation should leave the confirmed application selected. A staged but inactive trial is not a rollback target. Revalidate it before any explicit activation retry.

## 6. STM32C5 and Zephyr integration

- **Bank selection:** Use `LL_FLASH_OB_IsBankSwapped()` (`FLASH_OPTCR.SWAP_BANK`) for the effective mapping. Unswapped: upper window = physical bank 2; swapped: upper window = bank 1. Zephyr's `flash_stm32c5x.c` already translates logical erase offsets. Do not translate them twice. Use device-relative offsets with the flash API, not absolute CPU addresses.
- **Option bytes:** Use the STM32C5 HAL2/LL sequence per RM0522 §§6.3.11 and 6.4.3, not `FLASH_OPTR`: check `FLASH_SR` (`BSY`, `DBNE`, `WBNE` all 0) → clear all prior error flags in `FLASH_CCR` → unlock `OPTKEYR` (`0x08192A3B`, `0x4C5D6E7F`) → write explicit target mapping to `FLASH_OPTSR_PRG.SWAP_BANK` via `LL_FLASH_OB_SetSwapBank()` → set `FLASH_OPTCR.OPTSTRT` → poll `FLASH_SR.BSY` → verify `FLASH_SR` error flags (including `OPTCHANGEERR`) and `OPTSR_CUR.SWAP_BANK` → relock `OPTLOCK` → issue `NVIC_SystemReset()`. `OPTSTRT` does not reset the MCU and `FLASH_OPTCR.SWAP_BANK` only updates on reset. Preserve unrelated options and WRP, keep `BOOT_LOCK` unlocked, and check `FLASH_OPSR` (`CODE_OP`) on boot if diagnosing interrupted flash/OB operations. Per RM0522 §6.4.3, if power drops during an option-byte change, hardware retains the original option-byte value.
- **Zephyr build:** Replace the board's MCUboot-style partitions with the six logical regions above. Keep `CONFIG_BOOTLOADER_MCUBOOT=n`. Select the active application as `zephyr,code-partition` with `CONFIG_USE_DT_CODE_PARTITION=y`, or explicitly set `CONFIG_FLASH_LOAD_OFFSET=0x2000` and `CONFIG_FLASH_LOAD_SIZE=0x3C000`. Verify the linked vectors and image end. Enable flash and watchdog support and test IWDG handoff.
- **Persistent settings:** This layout consumes the existing 24 KiB storage partition. Resolve calibration/settings storage and migration before deployment. If reserving space in main flash, revise both banks symmetrically, reduce the image limit and account for address remapping.

## 7. Hardware acceptance tests

- Verify both mappings, page-0 WRP, linked addresses, bootloader size and CRC timing at maximum image size. Cross-check host and MCU CRCs for lengths around 4- and 16-byte boundaries.
- Corrupt a confirmed image, invalidating a byte away from its vectors. Verify rejection on the next boot and fallback only to a fully verified confirmed image. Test malformed lengths, vectors, markers, ECC faults and two invalid banks.
- Interrupt power during erase, download, commit, attempt recording and confirmation, including with VBAT absent. Check that incomplete images never execute and trial attempts remain bounded.
- Test trial watchdog expiry, two non-watchdog resets, successful confirmation and subsequent cold boots. Confirm no metadata writes on normal confirmed boots.
- On a recoverable bench setup, test interrupted option-byte programming and reset in both directions. Verify mapping, protection, recovery and motor-output inhibition before field use.