################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read the single fan of an ASUS F3Ka with the verified BIOS 212 table."""

from __future__ import annotations

import hashlib
import json
import os
import time
from collections.abc import Callable
from pathlib import Path


# This exact DSDT defines TAH0 at EC offset 0x93 and the TACH conversion
DSDT_SHA256: str = "6e34a6f37a95cbedb3e0628eabdd167dd7fa312a2d7ea336a38b556441849fd2"
TAH0: int = 0x93
IO: Path = Path("/sys/kernel/debug/ec/ec0/io")
SAMPLE: Path = Path("/run/oasis-f3ka/fan.json")
SENSOR: str = "asus_f3ka/TAH0/cpu_fan"
# Stop reporting after three missed one-second observations
MAX_AGE_NS: int = 3_000_000_000


def rpm(period: int) -> int:
    """Mirror EC0.TACH(0), returning whole revolutions per minute."""
    if not 0 <= period <= 0xFFFF:
        raise ValueError("Invalid TAH0 word")
    if period in (0, 0xFFFF):
        return 0
    # ACPI divides 60,000,000 by the period, prescaler 128 and two pulses
    # per revolution, truncating before the firmware's final factor of ten
    value: int = (60_000_000 // (period * 128 * 2)) * 10
    # RFAN rejects floor(RPM/100) + 1 above 60
    if value >= 6000:
        raise ValueError("Outside firmware range")
    return value


def sample(clock_ns: Callable[[], int], path: Path = SAMPLE) -> dict[str, float]:
    """Return a live tachometer reading or omit this sensor."""
    try:
        # The BIOS freezes TAH0 during a manual override. The bounded
        # controller supplies the alternate TACH reading during that time.
        manual: Path = path.with_name("manual.json")
        if manual.exists():
            override: dict[str, int] = json.loads(manual.read_text())
            if (
                0 <= clock_ns() - override["stamp_ns"] <= MAX_AGE_NS
                and 0 <= override["rpm"] < 6000
            ):
                return {SENSOR: float(override["rpm"])}
            return {}
        row: dict[str, int] = json.loads(path.read_text())
        if 0 <= clock_ns() - row["stamp_ns"] <= MAX_AGE_NS:
            return {SENSOR: float(rpm(row["period"]))}
    except (KeyError, OSError, TypeError, ValueError):
        pass
    return {}


def read_period(fd: int) -> int:
    # The EC transfers one byte at a time. Reject an unstable high byte.
    high: bytes = os.pread(fd, 1, TAH0 + 1)
    raw: bytes = os.pread(fd, 2, TAH0)
    if len(raw) != 2 or raw[1:] != high:
        raise OSError("Incomplete or changing tachometer word")
    return int.from_bytes(raw, "little")


def main() -> None:
    """Run as a dedicated isolated service. Never expose the EC to ROS."""
    dmi: Path = Path("/sys/class/dmi/id")
    table: Path = Path("/sys/firmware/acpi/tables/DSDT")
    if (
        (dmi / "board_name").read_text().strip() != "F3Ka"
        or (dmi / "bios_version").read_text().strip() != "212"
        or hashlib.sha256(table.read_bytes()).hexdigest() != DSDT_SHA256
    ):
        raise SystemExit("Unverified F3Ka firmware")
    if Path("/sys/module/ec_sys/parameters/write_support").read_text().strip() != "N":
        raise SystemExit("Require read-only ec_sys")
    tmp: Path = SAMPLE.with_suffix(".new")
    fd: int = os.open(IO, os.O_RDONLY | os.O_CLOEXEC)
    try:
        while True:
            try:
                period: int = read_period(fd)
                data: dict[str, int] = {
                    "stamp_ns": time.time_ns(),
                    "period": period,
                    "rpm": rpm(period),
                }
                tmp.write_text(json.dumps(data) + "\n")
                tmp.replace(SAMPLE)
            except (ValueError, OSError):
                SAMPLE.unlink(missing_ok=True)
            time.sleep(1)
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
