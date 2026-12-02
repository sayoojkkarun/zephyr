#!/usr/bin/env python3
#
# Copyright (c) 2026 Aerlync Labs Inc.
#
# SPDX-License-Identifier: Apache-2.0
"""Build the IEC60730B demo in two passes and optionally flash it.

The first pass builds with no expected flash CRC. The CRC of its text region
is then built into the second pass. Run it from inside the west workspace.
"""

import argparse
import subprocess
import sys
from pathlib import Path

from compute_text_crc import text_crc

SAMPLE_DIR = Path(__file__).resolve().parent.parent
BOARD = "frdm_mcxn236"
CRC_OPTION = "CONFIG_IEC60730B_SAFETY_TEST_FLASH_CRC"
SEED_OPTION = "CONFIG_IEC60730B_TEST_FLASH_CRC32_SEED"
DEFAULT_SEED = 0xFFFFFFFF

# Safe state action after a critical failure. The subsystem refuses CONTINUE
# for a critical test unless CONFIG_SAFETY_TEST_STRICT_CRITICAL is off.
ACTIONS = {
    "continue": {
        "CONFIG_SAFETY_TEST_STRICT_CRITICAL": "n",
        "CONFIG_APP_SAFE_STATE_ACTION_CONTINUE": "y",
    },
    "reboot": {
        "CONFIG_SAFETY_TEST_STRICT_CRITICAL": "y",
        "CONFIG_APP_SAFE_STATE_ACTION_RESET": "y",
    },
    "halt": {
        "CONFIG_SAFETY_TEST_STRICT_CRITICAL": "y",
        "CONFIG_APP_SAFE_STATE_ACTION_HALT": "y",
    },
}

EXAMPLES = """\
examples:
  %(prog)s                          build only, continue on a critical failure
  %(prog)s --flash                  build and flash
  %(prog)s --action reboot          reboot on a critical failure
  %(prog)s --action halt --flash    halt on a critical failure, build and flash
  %(prog)s -d build-halt            build only, in another build directory
"""


def run(cmd):
    """Run a command, echoing it, and stop on failure."""
    print("+ " + " ".join(cmd), flush=True)
    if subprocess.run(cmd, check=False).returncode != 0:
        sys.exit(f"command failed: {' '.join(cmd)}")


def build(build_dir, crc, action, pristine):
    """One build pass with the given expected CRC."""
    cmd = ["west", "build", "-b", BOARD, "-d", str(build_dir), str(SAMPLE_DIR)]
    if pristine:
        cmd += ["-p", "always"]
    cmd += ["--", f"-D{CRC_OPTION}=0x{crc:08x}"]
    cmd += [f"-D{name}={value}" for name, value in ACTIONS[action].items()]
    run(cmd)


def configured_seed(build_dir):
    """CRC seed the image was built with."""
    prefix = SEED_OPTION + "="
    config = build_dir / "zephyr" / ".config"
    for line in config.read_text(encoding="utf-8").splitlines():
        if line.startswith(prefix):
            return int(line[len(prefix) :], 0)
    return DEFAULT_SEED


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog=EXAMPLES,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        allow_abbrev=False,
    )
    parser.add_argument("--flash", action="store_true", help="flash the board after building")
    parser.add_argument(
        "--action",
        choices=ACTIONS,
        default="continue",
        help="what the board does after a critical test fails (default: continue)",
    )
    parser.add_argument(
        "--strict",
        dest="action",
        action="store_const",
        const="reboot",
        help="same as --action reboot",
    )
    parser.add_argument(
        "-d",
        "--build-dir",
        type=Path,
        default=Path("build"),
        help="build directory (default: build)",
    )
    args = parser.parse_args()

    elf = args.build_dir / "zephyr" / "zephyr.elf"

    # Set the CRC to 0 explicitly so a value cached by an earlier run cannot leak in.
    build(args.build_dir, 0, args.action, pristine=True)

    seed = configured_seed(args.build_dir)
    crc, _, _ = text_crc(elf, seed)
    print(f"text region CRC 0x{crc:08x}", flush=True)

    build(args.build_dir, crc, args.action, pristine=False)

    check, _, _ = text_crc(elf, seed)
    if check != crc:
        sys.exit(f"second pass changed the text region: 0x{check:08x}, expected 0x{crc:08x}")

    if args.flash:
        run(["west", "flash", "-d", str(args.build_dir)])


if __name__ == "__main__":
    main()
