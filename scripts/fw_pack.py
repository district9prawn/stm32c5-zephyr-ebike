#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
STM32C552 Dual-Bank Firmware Packager & Factory Image Builder.

Produces:
  1. OpenCyphal OTA package (.pkg): 32-byte boot_pkg_manifest + linked app .bin
  2. Active metadata block (.bin / Intel HEX at 0x0803E000) for dev SWD flashing
  3. Merged dev image (app at 0x08002000 + confirmed metadata at 0x0803E000)
  4. Full dual-bank factory image (mirrored 8 KiB bootloaders at 0x08000000 and
     0x08040000, confirmed app at 0x08002000, confirmed metadata at 0x0803E000,
     and optional Bank 2 factory fallback copy).
"""

import argparse
import pathlib
import struct
import sys
import zlib

# Must match common/boot_contract.h bit-for-bit
BOOT_FLASH_BASE = 0x08000000
BOOT_BANK_SIZE = 0x00040000
BOOT_LOADER_SIZE = 0x00002000
BOOT_APP_OFFSET = 0x00002000
BOOT_APP_MIN_SIZE = 256
BOOT_APP_MAX_SIZE = 0x0003C000
BOOT_META_OFFSET = 0x0003E000
BOOT_SRAM_BASE = 0x20000000
BOOT_SRAM_END = 0x20020000

BOOT_META_MAGIC = 0x424D3543
BOOT_PKG_MAGIC = 0x50463543
BOOT_FORMAT_VERSION_1 = 1
BOOT_TARGET_ID_STM32C552 = 0xC552EB01
BOOT_CRC32_CHECK_VALUE = 0xCBF43926

MARKER_COMMIT = struct.pack("<4I", 0x434F4D4D, 0x49545F31, 0xA55A3CC3, 0x5AA5C33C)
MARKER_CONFIRM = struct.pack("<4I", 0x434F4E46, 0x49524D31, 0x96696996, 0x69969669)
MARKER_ERASED = b"\xFF" * 16


def crc32_iso_hdlc(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def verify_crc_convention() -> None:
    check = crc32_iso_hdlc(b"123456789")
    if check != BOOT_CRC32_CHECK_VALUE:
        raise RuntimeError(f"CRC-32/ISO-HDLC check failed: 0x{check:08X}")


def validate_app_binary(app_bytes: bytes) -> tuple[int, int]:
    size = len(app_bytes)
    if size < BOOT_APP_MIN_SIZE or size > BOOT_APP_MAX_SIZE:
        raise ValueError(
            f"App binary size {size} out of range [{BOOT_APP_MIN_SIZE}, {BOOT_APP_MAX_SIZE}]"
        )

    msp, reset_vec = struct.unpack_from("<2I", app_bytes, 0)
    if (msp & 0x7) != 0 or msp < (BOOT_SRAM_BASE + 8) or msp > BOOT_SRAM_END:
        raise ValueError(f"Invalid initial MSP: 0x{msp:08X}")

    if (reset_vec & 1) == 0:
        raise ValueError(f"Reset vector missing Thumb bit: 0x{reset_vec:08X}")

    reset_addr = reset_vec & ~1
    app_start = BOOT_FLASH_BASE + BOOT_APP_OFFSET
    if reset_addr < app_start or reset_addr >= (app_start + size):
        raise ValueError(
            f"Reset vector 0x{reset_vec:08X} outside linked range "
            f"[0x{app_start:08X}, 0x{app_start + size:08X})"
        )

    return msp, reset_vec


def build_header(
    magic: int, image_size: int, fw_version: int, image_crc: int, target_id: int
) -> bytes:
    body = struct.pack(
        "<7I",
        magic,
        BOOT_FORMAT_VERSION_1,
        image_size,
        fw_version,
        image_crc,
        target_id,
        0,
    )
    hdr_crc = crc32_iso_hdlc(body)
    return body + struct.pack("<I", hdr_crc)


def build_metadata_record(
    image_size: int,
    fw_version: int,
    image_crc: int,
    target_id: int,
    confirmed: bool,
) -> bytes:
    hdr = build_header(BOOT_META_MAGIC, image_size, fw_version, image_crc, target_id)
    confirm_blk = MARKER_CONFIRM if confirmed else MARKER_ERASED
    # Offsets: 0x00..0x1F hdr, 0x20 commit, 0x30 confirm, 0x40 att1, 0x50 att2
    return hdr + MARKER_COMMIT + confirm_blk + MARKER_ERASED + MARKER_ERASED


def write_intel_hex(path: pathlib.Path, segments: list[tuple[int, bytes]]) -> None:
    lines: list[str] = []
    cur_upper = None

    for base_addr, payload in sorted(segments, key=lambda s: s[0]):
        offset = 0
        total = len(payload)
        while offset < total:
            addr = base_addr + offset
            upper = (addr >> 16) & 0xFFFF
            if upper != cur_upper:
                cur_upper = upper
                rec = bytes([2, 0, 0, 4, (upper >> 8) & 0xFF, upper & 0xFF])
                csum = (-sum(rec)) & 0xFF
                lines.append(f":{rec.hex().upper()}{csum:02X}")

            # Stay within 16 bytes and do not cross 64 KiB boundary
            chunk_len = min(16, total - offset, 0x10000 - (addr & 0xFFFF))
            chunk = payload[offset : offset + chunk_len]
            low = addr & 0xFFFF
            rec = bytes([chunk_len, (low >> 8) & 0xFF, low & 0xFF, 0]) + chunk
            csum = (-sum(rec)) & 0xFF
            lines.append(f":{rec.hex().upper()}{csum:02X}")
            offset += chunk_len

    lines.append(":00000001FF")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def parse_version(val: str) -> int:
    return int(val, 0) & 0xFFFFFFFF


def main() -> int:
    parser = argparse.ArgumentParser(description="STM32C552 dual-bank firmware packager")
    parser.add_argument("--app-bin", required=True, type=pathlib.Path, help="Linked Zephyr .bin")
    parser.add_argument("--boot-bin", type=pathlib.Path, help="Bare-metal bootloader .bin (<= 8 KiB)")
    parser.add_argument("--fw-version", default="0x00010000", type=parse_version, help="32-bit FW version")
    parser.add_argument(
        "--target-id",
        default=hex(BOOT_TARGET_ID_STM32C552),
        type=parse_version,
        help="32-bit target ID",
    )
    parser.add_argument("--out-pkg", type=pathlib.Path, help="Output OpenCyphal .pkg file")
    parser.add_argument("--out-app-hex", type=pathlib.Path, help="Output dev app+confirmed-meta .hex")
    parser.add_argument("--out-factory-hex", type=pathlib.Path, help="Output dual-bank factory .hex")
    parser.add_argument(
        "--mirror-factory-app",
        action="store_true",
        help="Also populate Bank 2 with the same confirmed factory app + metadata",
    )
    args = parser.parse_args()

    verify_crc_convention()

    app_bytes = args.app_bin.read_bytes()
    msp, reset_vec = validate_app_binary(app_bytes)
    image_size = len(app_bytes)
    image_crc = crc32_iso_hdlc(app_bytes)

    print(
        f"[fw_pack] app={args.app_bin.name} size={image_size} B (0x{image_size:X}) "
        f"crc32=0x{image_crc:08X} msp=0x{msp:08X} reset=0x{reset_vec:08X} "
        f"ver=0x{args.fw_version:08X}"
    )

    if args.out_pkg:
        manifest = build_header(
            BOOT_PKG_MAGIC, image_size, args.fw_version, image_crc, args.target_id
        )
        args.out_pkg.parent.mkdir(parents=True, exist_ok=True)
        args.out_pkg.write_bytes(manifest + app_bytes)
        print(f"[fw_pack] wrote OTA package : {args.out_pkg} ({len(manifest) + image_size} B)")

    meta_confirmed = build_metadata_record(
        image_size, args.fw_version, image_crc, args.target_id, confirmed=True
    )

    if args.out_app_hex:
        args.out_app_hex.parent.mkdir(parents=True, exist_ok=True)
        write_intel_hex(
            args.out_app_hex,
            [
                (BOOT_FLASH_BASE + BOOT_APP_OFFSET, app_bytes),
                (BOOT_FLASH_BASE + BOOT_META_OFFSET, meta_confirmed),
            ],
        )
        print(f"[fw_pack] wrote dev app+meta: {args.out_app_hex}")

    if args.out_factory_hex:
        if not args.boot_bin:
            raise ValueError("--out-factory-hex requires --boot-bin")
        boot_bytes = args.boot_bin.read_bytes()
        if len(boot_bytes) == 0 or len(boot_bytes) > BOOT_LOADER_SIZE:
            raise ValueError(
                f"Bootloader size {len(boot_bytes)} B exceeds 8 KiB limit ({BOOT_LOADER_SIZE} B)"
            )
        # Pad bootloader mirror to exact 8 KiB with 0xFF so both banks match byte-for-byte
        boot_padded = boot_bytes + (b"\xFF" * (BOOT_LOADER_SIZE - len(boot_bytes)))

        segments = [
            (BOOT_FLASH_BASE, boot_padded),
            (BOOT_FLASH_BASE + BOOT_APP_OFFSET, app_bytes),
            (BOOT_FLASH_BASE + BOOT_META_OFFSET, meta_confirmed),
            (BOOT_FLASH_BASE + BOOT_BANK_SIZE, boot_padded),
        ]
        if args.mirror_factory_app:
            segments.append((BOOT_FLASH_BASE + BOOT_BANK_SIZE + BOOT_APP_OFFSET, app_bytes))
            segments.append((BOOT_FLASH_BASE + BOOT_BANK_SIZE + BOOT_META_OFFSET, meta_confirmed))

        args.out_factory_hex.parent.mkdir(parents=True, exist_ok=True)
        write_intel_hex(args.out_factory_hex, segments)
        print(
            f"[fw_pack] wrote factory HEX : {args.out_factory_hex} "
            f"(boot={len(boot_bytes)} B mirrored in Bank 1 & Bank 2)"
        )

    return 0


if __name__ == "__main__":
    sys.exit(main())
