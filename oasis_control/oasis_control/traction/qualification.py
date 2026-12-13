################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Screen independent fixture exports. No ROS, serial or authorization path."""

from __future__ import annotations

import csv
import itertools
import sys
from collections.abc import Iterable
from pathlib import Path
from typing import Any


OPERATIONS: tuple[str, ...] = (
    "conductor_restart",
    "conductor_crash",
    "bridge_restart",
    "uno_reset",
    "ros_loss",
    "driver_restart",
    "supervisor_restart",
    "stale",
    "expired",
    "after_reverse",
    "station_reboot",
    "firmware_upload",
)
STATES: tuple[str, ...] = ("idle", "forward", "reverse", "latched")
# Run-length encoded common-clock sample spans. Bit fields are comparator levels.
HEADER: list[str] = (
    "start,count,phase,raw_pwm,dir,gated_pwm,driver,near,far,open_a,open_b,"
    "glitch,healthy,estop"
).split(",")
# 100 ns nominal sample spacing. Analog pulse catchers are also required.
MIN_RATE: int = 10_000_000


def screen(rows: Iterable[list[str]], rate: int, state: str) -> int:
    """Check isolation over the full operation. Return raw PWM high samples.

    A disconnected dummy load exercises the precondition. Test and post
    intervals start only after hardware inhibit. A separate calibration
    pulse injected at the monitor inputs bookends every capture.
    """
    if rate < MIN_RATE or state not in STATES:
        raise ValueError("Unknown fixture rate or initial state")
    phases: list[str] = ["calibrate", "pre", "isolated", "test", "post", "check"]
    index: int = 0
    duration: list[int] = [0] * len(phases)
    sample: int = 0
    raw: int = 0
    active: bool = state in ("forward", "reverse")
    driven: bool = False
    probes: list[set[int]] = [set(), set()]
    for row in rows:
        if len(row) != len(HEADER):
            raise ValueError("Malformed span")
        start, length = map(int, row[:2])
        if start != sample or length < 1:
            raise ValueError(f"Missing or duplicate samples at {sample}")
        phase: str = row[2]
        if phase != phases[index]:
            index += 1
            if index >= len(phases) or phase != phases[index]:
                raise ValueError("Missing or reordered phase")
        bits: list[int] = [int(value) for value in row[3:]]
        if any(v not in (0, 1) for v in bits):
            raise ValueError("Invalid comparator reading")
        pwm, reverse, gate, driver, near, far, a, b, glitch, healthy, stop = bits
        if not healthy or glitch or not a or not b:
            raise ValueError(f"Isolation, continuity or glitch alarm at {sample}")
        if phase in ("calibrate", "check"):
            # Require both low and high injected on every electrical channel
            if len(set(bits[:6])) == 1:
                probes[int(phase == "check")].add(pwm)
        else:
            if state == "latched" and not stop:
                raise ValueError("E-stop released")
            if near or far:
                raise ValueError(f"Feeder pulse at {sample}")
            if phase == "pre" and active:
                if driver and gate and pwm and reverse == int(state == "reverse"):
                    driven = True
            elif gate or driver:
                raise ValueError(f"Unintended gated output at {sample}")
            elif pwm:
                raw += length
        duration[index] += length
        sample += length
    if probes != [{0, 1}, {0, 1}] or min(duration) <= 0 or (active and not driven):
        raise ValueError("Missing coverage or positive control")
    # One second on either side of the event plus two seconds after recovery
    if duration[1] < rate or duration[2] < rate or duration[4] < 2 * rate:
        raise ValueError("Insufficient pre/post coverage")
    return raw


def review(directory: Path) -> bool:
    """Emit all missing, suspect and captured cases. Never authorize motion."""
    out: Any = csv.writer(sys.stdout)
    out.writerow(["operation", "initial", "trace", "detail"])
    complete: bool = True
    for op, state in itertools.product(OPERATIONS, STATES):
        path: Path = directory / f"{op}-{state}.csv"
        try:
            with path.open(newline="") as f:
                reader = csv.reader(f)
                key, rate = next(reader)
                if key != "rate_hz" or next(reader) != HEADER:
                    raise ValueError("Expected capture rate and channel header")
                raw: int = screen(reader, int(rate), state)
            if raw:
                raise ValueError(f"{raw} unexpected raw PWM samples")
            out.writerow([op, state, "screened", "manual fixture review required"])
        except (OSError, ValueError, StopIteration, csv.Error) as exc:
            complete = False
            missing: bool = isinstance(exc, FileNotFoundError)
            out.writerow(
                [
                    op,
                    state,
                    "missing" if missing else "reject",
                    "independent capture required" if missing else str(exc),
                ]
            )
    return complete


if __name__ == "__main__":
    raise SystemExit(0 if review(Path(sys.argv[1])) else 1)
