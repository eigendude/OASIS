################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Reproducible local route experiment. All high-speed margins are synthetic."""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from dataclasses import dataclass
from math import exp
from math import sin
from math import tau
from pathlib import Path
from typing import Any

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.control import PERIOD
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Limits
from oasis_control.train.control import Motion
from oasis_control.train.motor01 import Setting
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.report import Report


# Synthetic 6.4 m closed route. Only 55 and 57 are anchored in witnessed pace
SECONDS: dict[int, float] = {
    46: 61,
    55: 44.416,
    57: 42.198,
    59: 39,
    61: 36,
    64: 32,
    68: 26,
    72: 22,
    75: 19.8,
}
LENGTH: float = 6400
# Synthetic coast time and registered parking band in mm
BRAKE: float = 0.12
GOAL: float = 50
# 50 ms tick, 6400 mm in 19.8 seconds plus 10% plant headroom
MAX_SPEED: float = 360


def experiment() -> Controller:
    # Test plant admits +/-20% lap variation, 300 mA operating margin and
    # hard 350 mA cutoff. Permit one missed return at the slowest setting
    ladder: tuple[Setting, ...] = tuple(
        Setting(n, SECONDS[n] * 0.8, SECONDS[n] * 1.2, 0.30)
        for n in (55, 59, 64, 68, 72, 75)
    )
    # Loaded count 61 corresponds to the historical 2.95 V hill request.
    # 3.1 s covers the observed 3.071 s start. Limit test exposure to two
    # starts and one loaded recovery lasting at most the slowest route leg
    limits: Limits = Limits(
        59,
        61,
        46,
        3.7,
        0.35,
        BRAKE,
        GOAL,
        15,
        3.1,
        6.2,
        (61 / 255) ** 2 * SECONDS[46] * 1.2,
        MAX_SPEED,
        SECONDS[46] * 2.4,
    )
    return Controller(Motion(limits), Study(ladder))


@dataclass
class Plant:
    """PWM watchdog, filtered taps, acceleration, grade, pickup and coast."""

    distance: float = -GOAL
    speed: float = 0
    volts: float = 0
    written: float = -1
    count: int = 0
    armed: bool = False
    last: float = 0

    def write(self, now: float, pwm: int) -> None:
        if now - self.written >= WATCHDOG:
            self.armed = False
        if not pwm:
            self.armed = True
        self.written = now
        self.count = pwm if self.armed else 0

    def advance(self, now: float, fault: str = "") -> Inputs:
        dt: float = now - self.last
        self.last = now
        if now - self.written >= WATCHDOG:
            self.armed = False
            self.count = 0
        # Nominal measured sag for the rebuilt boxcar
        applied: float = 0.92 * center_mv(self.count) / 1000
        self.volts += (applied - self.volts) * (1 - exp(-dt / 0.07353))
        fraction: float = (self.distance / LENGTH) % 1
        # Artificial grade loads the first tenth of the loop
        drag: float = 0.85 if fraction < 0.1 else 1
        stuck: bool = fault == "stall" or fault == "hill" and self.count < 61
        open_circuit: bool = fault == "pickup"
        target: float = (
            LENGTH / SECONDS[self.count] * drag
            if self.count and not (stuck or open_circuit)
            else 0
        )
        # Test inertia reaches ~98% cruise in two seconds
        self.speed += (target - self.speed) * (
            1 - exp(-dt / (0.5 if target else BRAKE))
        )
        self.distance += self.speed * dt
        x: float = LENGTH / 2 - (self.distance + LENGTH / 2) % LENGTH
        visible: bool = abs(x) <= 120
        frame: View = View(x if visible else None, not visible)
        # Two different idle bands, nonunique load split and independent noise
        share: float = 0.035 * sin(fraction * tau)
        feed: Feed = Feed(0.115, 0.052)
        if self.count and not open_circuit:
            feed = Feed(0.18, 0.14) if stuck else Feed(0.10 + share, 0.11 - share)
        return Inputs(
            now,
            (
                None
                if fault == "feedback"
                else Sample(now, now, now, Rail(self.count, self.volts))
            ),
            None if fault == "feed" else Sample(now, now, now, feed),
            None if fault == "camera" else Sample(now, now, now, frame),
            fault != "endpoint",
            fault != "authority",
            True,
            (
                fault
                if fault
                in (
                    "manual",
                    "estop",
                    "thermal",
                    "derailment",
                    "3 foot failure",
                    "Codex",
                )
                else ""
            ),
        )


def run(faults: bool = False, log: Path | None = None) -> dict[str, Any]:
    c: Controller = experiment()
    p: Plant = Plant()
    report: Report = Report()
    history: list[str] = []
    # An hour of virtual time catches non-progress regressions
    for cycle in range(int(3600 / PERIOD)):
        t: float = cycle * PERIOD
        fault: str = ""
        if faults:
            if t < 5:
                fault = "hill"
            elif 60 <= t < 60.5:
                fault = "feedback"
            elif 150 <= t < 150.5:
                fault = "freeze"
            elif 200 <= t < 210:
                fault = "camera"
        i: Inputs = p.advance(t, fault)
        if fault == "freeze":
            continue
        d: Decision = c.tick(i)
        report.record(i, d, c)
        if i.endpoint:
            p.write(t, d.pwm)
        if log:
            history.append(json.dumps([asdict(i), asdict(d)]))
        if d.phase in ("hold", "parked"):
            break
    if log:
        with log.open("x") as stream:
            stream.writelines(line + "\n" for line in history)
    return dict(kind="simulation", park_mm=c.motion.pose.x, **report.summary(c))


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--faults", action="store_true")
    parser.add_argument("--log", type=Path)
    args: argparse.Namespace = parser.parse_args()
    print(json.dumps(run(args.faults, args.log), indent=2))
