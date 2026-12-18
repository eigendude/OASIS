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
from oasis_control.train.estimate import Dynamics
from oasis_control.train.motor01 import Setting
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane
from oasis_control.train.report import Report


# Synthetic 6.4 m closed route. Only 55 and 57 are anchored in witnessed pace
SECONDS: dict[int, float] = {
    # Deliberately hypothetical stable crawl for the last approach only
    38: 400,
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


def experiment(*, plane: Plane = Plane()) -> Controller:
    # Test plant admits +/-20% lap variation, 300 mA operating margin and
    # hard 350 mA cutoff. The verification timeout only applies at zero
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
        # Between the largest normal (145 mA) and jammed (180 mA) plant load
        0.16,
        38,
        Dynamics({n: LENGTH / s for n, s in SECONDS.items()}, 0.5, BRAKE, 0.25, 0.04),
        GOAL,
        15,
        3.1,
        6.2,
        (61 / 255) ** 2 * SECONDS[46] * 1.2,
        SECONDS[46] * 2.4,
        # One full slow circuit plus grade and response margin per attempt
        SECONDS[38] * 1.2,
        return_drive=True,
    )
    return Controller(Motion(limits), Study(ladder), Passages(plane))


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


def restore(log: Path, c: Controller, report: Report) -> Plant:
    """Rebuild the decision state first. Reject gaps or policy drift."""
    p: Plant = Plant()
    with log.open() as stream:
        for seq, line in enumerate(stream):
            row: dict[str, Any] = json.loads(line)
            if row["seq"] != seq:
                raise ValueError("Incomplete journal")
            data: dict[str, Any] = row["inputs"]
            for name, cls in (("rail", Rail), ("feed", Feed), ("view", View)):
                sample: dict[str, Any] | None = data[name]
                if sample:
                    sample["value"] = cls(**sample["value"])
                    data[name] = Sample(**sample)
            for key in ("views", "history"):
                data[key] = tuple(
                    Sample(x["source"], x["received"], x["done"], View(**x["value"]))
                    for x in data.get(key, [])
                )
            i: Inputs = Inputs(**data)
            d: Decision = c.tick(i)
            if asdict(d) != row["decision"]:
                raise ValueError(f"Decision mismatch at {seq}")
            report.record(i, d, c)
            p = Plant(**row["plant"])
            report.cycles = seq + 1
    if not report.cycles:
        raise ValueError("Empty journal")
    return p


def run(
    faults: bool = False,
    log: Path | None = None,
    *,
    resume: float | None = None,
    until: float = 3600,
) -> dict[str, Any]:
    """Resume a virtual experiment after an explicit, unpowered clock gap."""
    c: Controller = experiment()
    report: Report = Report()
    p: Plant = Plant()
    first: int = 0
    if resume is not None:
        if log is None or resume < WATCHDOG:
            raise ValueError("Need a journal and at least one watchdog interval")
        p = restore(log, c, report)
        if report.phase in ("hold", "parked"):
            raise ValueError("Closed experiment")
        first = round((p.last + resume) / PERIOD)
        # Leave the endpoint alone during the outage
        for gap in range(round(p.last / PERIOD) + 1, first):
            p.advance(gap * PERIOD)
    stream = log.open("a" if resume is not None else "x", buffering=1) if log else None
    try:
        for cycle in range(first, int(until / PERIOD)):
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
            try:
                d: Decision = c.tick(i)
            except Exception as exc:
                if stream:
                    stream.write(
                        json.dumps(
                            {
                                "seq": report.cycles,
                                "inputs": asdict(i),
                                "error": repr(exc),
                                "plant": asdict(p),
                            }
                        )
                        + "\n"
                    )
                raise
            report.record(i, d, c)
            if i.endpoint:
                p.write(t, d.pwm)
            if stream:
                stream.write(
                    json.dumps(
                        {
                            "seq": report.cycles,
                            "inputs": asdict(i),
                            "decision": asdict(d),
                            "plant": asdict(p),
                        }
                    )
                    + "\n"
                )
            report.cycles += 1
            if d.phase in ("hold", "parked"):
                break
    finally:
        if stream:
            stream.close()
    return dict(kind="simulation", park_mm=c.motion.pose.x, **report.summary(c))


if __name__ == "__main__":
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--faults", action="store_true")
    parser.add_argument("--log", type=Path)
    parser.add_argument("--resume", type=float, metavar="DOWNTIME_S")
    parser.add_argument("--until", type=float, default=3600)
    args: argparse.Namespace = parser.parse_args()
    print(
        json.dumps(
            run(args.faults, args.log, resume=args.resume, until=args.until), indent=2
        )
    )
