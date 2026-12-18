################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Motor 01 physical inputs. No simulation values or permission at startup."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Any

import numpy as np

from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.measurement.electrical import center_mv
from oasis_control.train.control import DISPATCH
from oasis_control.train.control import PERIOD
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Limits
from oasis_control.train.control import Motion
from oasis_control.train.estimate import Dynamics
from oasis_control.train.motor01 import Setting
from oasis_control.train.motor01 import Study
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane


# Rear position in mm right of print center. Last usable entry and
# acceleration allowance are specific to the registered 201 mm face
STATION_PLANE: Plane = Plane(40, 105, 120)

# An 8 ms capture at 4 MS/s spans at least six complete Timer0 cycles.
# D4 is bit zero and D5 bit one. The prefix is the local monotonic end ns
BLOCK: int = 32_000
WINDOW: float = 0.008

# One slot, local and bridge dispatch and independent firmware expiry.
# USB transport and the hardware cutoff still require measurement
RESERVE: float = PERIOD + 2 * DISPATCH + WATCHDOG


def pin_count(data: bytes) -> int:
    """Decode a contiguous, forward D4/D5 sample window. Reject mixed cycles."""
    if len(data) != BLOCK:
        raise ValueError("incomplete pin block")
    if data.count(0) == BLOCK:
        return 0
    raw: np.ndarray = np.frombuffer(data, dtype=np.uint8)
    if np.any(raw & 0xFD):
        raise ValueError("direction or invalid pin level")
    edges: np.ndarray = np.flatnonzero(raw[1:] != raw[:-1]) + 1
    if raw[0]:
        edges = edges[1:]
    period: np.ndarray = np.diff(edges[::2])
    if len(period) < 6 or np.any(abs(period - 4096) > 48):
        raise ValueError("inconsistent PWM period")
    # Fast PWM is high for OCR0B + 1 of 256 ticks. Allow up to a quarter
    # of a bin for sampling and measurement error, never round a boundary
    high: np.ndarray = np.diff(edges)[::2][: len(period)]
    counts: np.ndarray = 256 * high / period - 1
    n: int = round(float(counts[0]))
    if not 0 < n < 255 or np.any(abs(counts - n) > 0.25):
        raise ValueError("ambiguous PWM width")
    return n


def positive(x: Any) -> float:
    if type(x) not in (int, float) or not isfinite(x) or x <= 0:
        raise ValueError("expected positive finite measurement")
    return float(x)


@dataclass(frozen=True)
class Run:
    """Fresh run and its independent time and per-feeder exposure ceilings."""

    control: Controller | Motion
    counts: frozenset[int]
    seconds: float
    amp2_seconds: float

    @property
    def motion(self) -> Motion:
        return (
            self.control.motion
            if isinstance(self.control, Controller)
            else self.control
        )


def configure(data: dict[str, Any], check: bool) -> Run:
    """A single bounded start needs no lap model, brake fit or speed ladder."""
    required: tuple[str, ...] = (
        "motor",
        "mode",
        "counts",
        "start",
        "max_volts",
        "breakaway",
        "max_amps",
        "suspect_a",
        "max_a2_s",
        "exposure",
        "seconds",
    )
    if not check:
        required += (
            "loaded",
            "speeds",
            "ladder",
            "acceleration",
            "drift",
            "retry_budget",
            "parking",
        )
    missing: list[str] = [key for key in required if data.get(key) is None]
    if missing:
        raise ValueError("missing fields " + ", ".join(missing))
    if data["motor"] != "01" or data["mode"] != ("check" if check else "study"):
        raise ValueError("wrong motor or operation")
    duration: float = positive(data["seconds"])
    budget: float = positive(data["max_a2_s"])
    cap: float = positive(data["max_amps"])
    warning: float = positive(data["suspect_a"])
    volts: float = positive(data["max_volts"])
    start: int = data["start"]
    stall: float = positive(data["breakaway"])
    exposure: float = positive(data["exposure"])
    counts: frozenset[int] = frozenset(data["counts"])
    if (
        any(
            type(n) is not int or not 0 < n < 256 or center_mv(n) > volts * 1000
            for n in data["counts"]
        )
        or type(start) is not int
        or start not in counts
        or volts > MAX_MOTOR_VOLTAGE
        or warning >= cap
        or stall > exposure
        or duration <= RESERVE
        or budget <= cap**2 * RESERVE
    ):
        raise ValueError("inconsistent drive or exposure limits")
    if check:
        roll: int = data.get("roll", start)
        if type(roll) is not int or roll > start or counts != {start, roll}:
            raise ValueError("need a launch and at most one lower rolling test")
        # A lower count may test sustained motion after witnessed departure.
        # No second start, lap prediction, scoring or automatic parking
        limits: Limits = Limits(
            start,
            start,
            roll,
            volts,
            cap,
            warning,
            start,
            Dynamics({}, 0, 0, 0, 0),
            0,
            0,
            stall,
            exposure,
            duration,
            0,
            0,
        )
        return Run(Motion(limits), counts, duration, budget)

    p: dict[str, Any] = data["parking"]
    speeds: dict[int, float] = {int(k): positive(v) for k, v in data["speeds"].items()}
    if counts != speeds.keys() or type(p["return_drive"]) is not bool:
        raise ValueError("need measured speeds and through permission")
    model: Dynamics = Dynamics(
        speeds,
        positive(data["acceleration"]),
        positive(p["brake"]),
        positive(data["drift"]),
        positive(p["coast_spread"]),
    )
    limits = Limits(
        start,
        data["loaded"],
        p["approach"],
        volts,
        cap,
        warning,
        p["crawl"],
        model,
        positive(p["goal"]),
        positive(p["tolerance"]),
        stall,
        exposure,
        positive(data["retry_budget"]),
        positive(p["verify"]),
        positive(p["approach_budget"]),
        p["return_drive"],
    )
    ladder: tuple[Setting, ...] = tuple(
        Setting(n, positive(low), positive(high), positive(a))
        for n, low, high, a in data["ladder"]
    )
    if (
        len(ladder) < 2
        or any(
            type(s.pwm) is not int or s.pwm not in counts or s.max_a > cap
            for s in ladder
        )
        or any(
            type(n) is not int or n not in counts
            for n in (limits.loaded, limits.approach, limits.crawl)
        )
        or limits.loaded < start
        or speeds[limits.crawl] > speeds[limits.approach]
    ):
        raise ValueError("unqualified drive or approach")
    control: Controller = Controller(
        Motion(limits), Study(ladder), Passages(STATION_PLANE)
    )
    return Run(control, counts, duration, budget)
