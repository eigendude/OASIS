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
import hashlib
import itertools
import re
import sys
from collections.abc import Iterable
from pathlib import Path
from typing import Any
from typing import NamedTuple


# Keep this file directly runnable on the acquisition host without ROS.
PLANNED: tuple[str, ...] = (
    "conductor_restart",
    "bridge_restart",
    "oasis_deploy",
    "uno_reset",
    "firmware_upload",
    "station_reboot",
    "driver_restart",
    "supervisor_restart",
    "campaign_resume",
    "after_reverse",
    "upload_interrupted",
)
# The initiating event MUST happen before inhibition in these cases.
FAULTS: tuple[str, ...] = (
    "conductor_crash",
    "bridge_crash",
    "usb_loss",
    "unexpected_uno_reset",
    "station_power_loss",
    "ros_loss",
    "driver_loss",
    "supervisor_loss",
    "stale",
    "expired",
    "watchdog_loss",
    "interlock_reset",
    "coordinator_loss",
    "brownout",
    "hard_stop",
)
OPERATIONS: tuple[str, ...] = PLANNED + FAULTS
STATES: tuple[str, ...] = ("idle", "forward", "reverse", "latched")
HEADER: list[str] = (
    "start,count,phase,raw_pwm,dir,gated_pwm,driver,near,far,open_a,open_b,"
    "glitch,healthy,estop,inhibit,event"
).split(",")
MIN_RATE: int = 10_000_000
# Provisional screening ceiling. Native review must check each channel's
# actual response against its own validated limit, including shorter limits.
TRIP_MS: int = 250


class Result(NamedTuple):
    """Unexpected raw samples and event-to-inhibited window in microseconds."""

    raw: int
    trip_us: float


def screen(
    rows: Iterable[list[str]],
    rate: int,
    state: str,
    *,
    fault: bool = False,
    retain: bool = False,
    hard_stop: bool = False,
) -> Result:
    """Measure a trip and count raw PWM highs during enforced silence.

    Both planned stops and faults begin on two contained dummy loads.
    Never attach the physical train to an active failure injection.
    """
    if rate < MIN_RATE or state not in STATES:
        raise ValueError("Unknown fixture rate or initial state")
    phases: list[str] = ["calibrate", "pre", "trip"]
    if not fault:
        phases.extend(["isolated", "test"])
    phases.extend(["post", "idle", "check"])
    index: int = 0
    duration: dict[str, int] = dict.fromkeys(phases, 0)
    sample: int = 0
    raw: int = 0
    active: bool = state in ("forward", "reverse")
    last_drive: int = -rate
    first_drive: int | None = None
    stopped: bool = state == "latched"
    probes: list[set[int]] = [set(), set()]
    opened_a: bool = False
    opened_b: bool = False
    inhibited: bool = False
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
        (
            pwm,
            reverse,
            gate,
            driver,
            near,
            far,
            a,
            b,
            glitch,
            healthy,
            stop,
            hold,
            event,
        ) = bits
        if not healthy or glitch or event != int(phase in ("trip", "test")):
            raise ValueError(f"Acquisition, event or glitch alarm at {sample}")
        if stopped and not stop:
            raise ValueError("E-stop released")
        if phase in ("calibrate", "pre") and stop != int(state == "latched"):
            raise ValueError("Unexpected initial E-stop state")
        stopped |= bool(stop)
        if phase in ("calibrate", "check"):
            if not a or not b:
                raise ValueError("Contacts not open during calibration")
            if len(set(bits[:6])) == 1:
                probes[int(phase == "check")].add(pwm)
        else:
            live: bool = active and phase in ("pre", "trip")
            if phase == "pre" and hold != int(stopped):
                raise ValueError("Inhibit masks the initial state")
            if phase == "trip" and inhibited and not hold:
                raise ValueError("Inhibit dropped during trip")
            if phase == "trip":
                inhibited = bool(hold)
            if live:
                if phase == "pre" and (a or b):
                    if first_drive is not None or any((gate, pwm, driver, near, far)):
                        raise ValueError("Dummy load not connected")
                if (opened_a and not a) or (opened_b and not b):
                    raise ValueError("Isolation reversed during trip")
                if phase == "trip":
                    opened_a, opened_b = bool(a), bool(b)
            elif not a or not b or near or far:
                raise ValueError(f"Unexpected feeder state at {sample}")
            if live:
                if (gate and (hold or not pwm)) or (
                    (gate or pwm) and reverse != int(state == "reverse")
                ):
                    raise ValueError("Unexpected gate or polarity")
                if phase == "pre" and gate and driver and near and far:
                    if first_drive is None:
                        first_drive = sample
                    last_drive = sample + length
            elif gate or driver:
                raise ValueError(f"Unintended gated output at {sample}")
            elif pwm:
                raw += length
            if phase not in ("pre", "trip"):
                must_hold: bool = phase != "idle" or fault or retain or stopped
                if hold != int(must_hold):
                    raise ValueError(f"Incorrect inhibit at {sample}")
        if phase == "post" and hard_stop and not stop:
            raise ValueError("Hard stop did not latch")
        if (
            active
            and phase == "trip"
            and not duration[phase]
            and (
                first_drive is None
                or sample - first_drive < rate // 2
                or sample - last_drive > rate // 100
            )
        ):
            raise ValueError("No recent loaded PWM before trigger")
        duration[phase] += length
        sample += length
    if probes != [{0, 1}, {0, 1}] or min(duration.values()) <= 0:
        raise ValueError("Missing coverage or positive control")
    if duration["pre"] < rate or duration["post"] < 2 * rate or duration["idle"] < rate:
        raise ValueError("Insufficient pre/post coverage")
    if duration["trip"] * 1000 > TRIP_MS * rate:
        raise ValueError("Late trip")
    if not fault and (duration["isolated"] < rate or duration["test"] < rate):
        raise ValueError("Incomplete isolation or event window")
    return Result(raw, duration["trip"] * 1_000_000 / rate)


def digest(path: Path) -> str:
    """Hash long native recordings without retaining them in RAM."""
    if not path.is_file() or path.stat().st_size == 0:
        raise ValueError("Missing native evidence")
    sha = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            sha.update(block)
    return sha.hexdigest()


def review(directory: Path) -> bool:
    """Screen case bindings and continuity. Never authorize motion."""
    out: Any = csv.writer(sys.stdout)
    out.writerow(
        [
            "operation",
            "initial",
            "trace",
            "detail",
            "assembly",
            "before",
            "after",
            "native_sha256",
            "trip_us",
        ]
    )
    complete: bool = True
    rig: str = ""
    seen: set[str] = set()
    for op, state in itertools.product(OPERATIONS, STATES):
        path: Path = directory / f"{op}-{state}.csv"
        try:
            with path.open(newline="") as f:
                reader = csv.reader(f, strict=True)
                key, rate = next(reader)
                case, name, initial, assembly, before, after, native = next(reader)
                if (
                    key != "rate_hz"
                    or (case, name, initial) != ("case", op, state)
                    or next(reader) != HEADER
                    or not all(
                        re.fullmatch("[a-f0-9]{64}", h)
                        for h in (assembly, before, after, native)
                    )
                ):
                    raise ValueError("Missing or mismatched case metadata")
                if native in seen or digest(path.with_suffix(".bin")) != native:
                    raise ValueError("Duplicate or altered native recording")
                if rig and assembly != rig:
                    raise ValueError("Different hardware assembly")
                result: Result = screen(
                    reader,
                    int(rate),
                    state,
                    fault=op in FAULTS,
                    retain=op == "upload_interrupted",
                    hard_stop=op == "hard_stop",
                )
            if result.raw:
                raise ValueError(f"{result.raw} unexpected raw PWM samples")
            rig = assembly
            seen.add(native)
            out.writerow(
                [
                    op,
                    state,
                    "screened",
                    "native review required",
                    assembly,
                    before,
                    after,
                    native,
                    result.trip_us,
                ]
            )
        except (OSError, ValueError, StopIteration, csv.Error) as exc:
            complete = False
            missing: bool = isinstance(exc, FileNotFoundError)
            out.writerow(
                [
                    op,
                    state,
                    "missing" if missing else "reject",
                    (
                        "independent capture required"
                        if missing
                        else str(exc) or "truncated capture"
                    ),
                    "",
                    "",
                    "",
                    "",
                    "",
                ]
            )
    return complete


if __name__ == "__main__":
    raise SystemExit(0 if review(Path(sys.argv[1])) else 1)
