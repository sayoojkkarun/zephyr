#!/usr/bin/env python3
#
# Copyright (c) 2026 Aerlync Labs Inc.
#
# SPDX-License-Identifier: Apache-2.0
"""Print the CRC-32/MPEG-2 of a linked Zephyr image's text region.

The first build pass links with CONFIG_IEC60730B_SAFETY_TEST_FLASH_CRC=0.
This script reads that ELF and the second pass compiles the result in. The
value lives in .rodata, outside the region it covers, so the second pass
leaves the text region unchanged.
"""

import argparse
import sys

from elftools.elf.elffile import ELFFile

START_SYMBOL = "__text_region_start"
END_SYMBOL = "__text_region_end"
POLY = 0x04C11DB7


def crc32_mpeg2(data, seed=0xFFFFFFFF):
    """CRC-32/MPEG-2: MSB first, no reflection, no final XOR."""
    crc = seed
    for byte in data:
        crc ^= byte << 24
        for _ in range(8):
            if crc & 0x80000000:
                crc = ((crc << 1) ^ POLY) & 0xFFFFFFFF
            else:
                crc = (crc << 1) & 0xFFFFFFFF
    return crc


def symbol_value(elf, name):
    """Address of a symbol from any symbol table in the ELF."""
    for section in elf.iter_sections():
        if section.header["sh_type"] != "SHT_SYMTAB":
            continue
        matches = section.get_symbol_by_name(name)
        if matches:
            return matches[0]["st_value"]
    raise SystemExit(f"symbol '{name}' not found, is the ELF stripped?")


def file_offset(elf, vaddr, size):
    """File offset of an address range inside one loadable segment."""
    for segment in elf.iter_segments():
        if segment["p_type"] != "PT_LOAD":
            continue
        base = segment["p_vaddr"]
        if base <= vaddr and vaddr + size <= base + segment["p_filesz"]:
            return segment["p_offset"] + (vaddr - base)
    raise SystemExit(f"0x{vaddr:x}..0x{vaddr + size:x} is not inside one loadable segment")


def text_crc(elf_path, seed=0xFFFFFFFF):
    """CRC of the text region of a linked ELF, with the region bounds."""
    with open(elf_path, "rb") as stream:
        elf = ELFFile(stream)
        start = symbol_value(elf, START_SYMBOL)
        end = symbol_value(elf, END_SYMBOL)

        if end <= start:
            raise SystemExit(f"empty text region 0x{start:x}..0x{end:x}")

        stream.seek(file_offset(elf, start, end - start))
        text = stream.read(end - start)

    if len(text) != end - start:
        raise SystemExit("short read of the text region")

    return crc32_mpeg2(text, seed), start, end


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--elf", required=True, help="linked ELF to read")
    parser.add_argument(
        "--seed",
        type=lambda text: int(text, 0),
        default=0xFFFFFFFF,
        help="must match CONFIG_IEC60730B_TEST_FLASH_CRC32_SEED",
    )
    parser.add_argument("--verbose", action="store_true", help="print the region on stderr")
    args = parser.parse_args()

    crc, start, end = text_crc(args.elf, args.seed)

    if args.verbose:
        print(f"text region 0x{start:x}..0x{end:x} ({end - start} bytes)", file=sys.stderr)

    print(f"0x{crc:08x}")


if __name__ == "__main__":
    main()
