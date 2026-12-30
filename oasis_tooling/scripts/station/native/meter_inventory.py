# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Generate the native verifier's inventory from the launch configuration."""

import runpy
import sys
from pathlib import Path


def generate(source: Path, dest: Path) -> None:
    banks: tuple[tuple[int, ...], ...] = runpy.run_path(str(source))["BANKS"]
    if len(banks) != 2 or any(
        len(row) != 7 or any(type(v) is not int or not 0 <= v < 2**26 for v in row)
        for row in banks
    ):
        raise ValueError("Require two complete Station banks without ECC bits")
    rows: str = ",\n".join("{" + ", ".join(map(hex, row)) + "}" for row in banks)
    dest.write_text("constexpr uint32_t inventory[2][7] = {\n" + rows + "};\n")


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
