################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline reliability accounting from ordered decisions and their evidence."""

from __future__ import annotations

from dataclasses import asdict
from dataclasses import dataclass
from dataclasses import field
from typing import Any

from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.motor01 import Lap


@dataclass
class Incident:
    reason: str
    detected: float
    detection_s: float | None
    zero: float | None = None
    motion_s: float | None = None
    progress_s: float | None = None
    failed: bool = False


@dataclass
class Report:
    cycles: int = 0
    laps: list[Lap] = field(default_factory=list)
    start: float | None = None
    last: float = 0
    phase: str = ""
    powered: bool = False
    active: float = 0
    waiting: float = 0
    acquiring: float = 0
    launches: int = 0
    returns: int = 0
    avoidable: int = 0
    interventions: dict[str, int] = field(
        default_factory=lambda: {"manual": 0, "Codex": 0}
    )
    events: list[Incident] = field(default_factory=list)

    def record(self, i: Inputs, d: Decision, c: Controller) -> None:
        if c.study.scored > len(self.laps):
            self.laps.append(c.study.laps[-1])
        now: float = i.now
        if self.start is None:
            self.start = self.last = now
        dt: float = now - self.last
        # Bound any unknown powered tail by the independent cutoff
        active: float = min(dt, WATCHDOG) if self.powered else 0
        self.active += active
        self.waiting += dt - active
        if self.phase == "acquire":
            self.acquiring += dt
        if d.phase == "launch" and self.phase != "launch":
            self.launches += 1
        if d.phase == "rolling" and self.phase == "launch":
            self.returns += 1
        if d.phase in ("recover", "hold") and self.phase != d.phase:
            if self.events and self.events[-1].progress_s is None:
                self.events[-1].failed = True
            self.events.append(
                Incident(
                    d.reason,
                    now,
                    now - d.evidence if d.evidence is not None else 0.0,
                    failed=d.phase == "hold",
                )
            )
            if d.reason in ("manual", "estop", "Codex"):
                self.interventions["Codex" if d.reason == "Codex" else "manual"] += 1
            if self.powered and d.reason in SOFTWARE:
                self.avoidable += 1
        if self.events:
            e: Incident = self.events[-1]
            if (
                e.zero is None
                and c.motion.zero is not None
                and c.motion.zero >= e.detected
            ):
                e.zero = c.motion.zero
            if (
                e.zero is not None
                and e.motion_s is None
                and c.motion.pose.forward > e.zero
                and d.pwm
            ):
                e.motion_s = c.motion.pose.forward - e.zero
            if (
                not e.failed
                and e.progress_s is None
                and d.phase == "rolling"
                and d.crossing
            ):
                e.progress_s = now - e.detected
        self.phase, self.last, self.powered = d.phase, now, bool(d.pwm)

    def summary(self, c: Controller) -> dict[str, Any]:
        elapsed: float = self.last - (self.start or 0)
        laps: int = c.study.scored
        lost: dict[str, float] = {"software": 0, "physical": 0, "unclassified": 0}
        for n, e in enumerate(self.events):
            end: float = (
                self.events[n + 1].detected if n + 1 < len(self.events) else self.last
            )
            key: str = (
                "software"
                if e.reason in SOFTWARE
                else "physical" if e.reason in PHYSICAL else "unclassified"
            )
            lost[key] += e.progress_s if e.progress_s is not None else end - e.detected
        return {
            "phase": self.phase,
            "elapsed_s": elapsed,
            "active_s": self.active,
            "zero_s": self.waiting,
            "acquiring_s": self.acquiring,
            "lost_s": lost,
            "incidents": [asdict(e) for e in self.events],
            "recoveries": sum(e.progress_s is not None for e in self.events),
            "failed_recoveries": sum(e.failed for e in self.events),
            "interventions": self.interventions,
            "launches": self.launches,
            "returns": self.returns,
            "return_rate": self.returns / self.launches if self.launches else None,
            "laps_per_hour": 3600 * laps / elapsed if elapsed else None,
            "avoidable_per_lap": self.avoidable / laps if laps else None,
            "excluded": c.study.excluded,
            "exclusions": dict(c.study.exclusions),
            "progress": asdict(c.progress),
            "crossings": c.passages.reliable,
            "rejected_passages": dict(c.passages.rejected),
            "lost_evidence": dict(c.passages.lost),
            "laps": [asdict(l) for l in self.laps],
        }


SOFTWARE: set[str] = {
    "scheduler",
    "feedback",
    "feed",
    "endpoint",
    "restart",
}
PHYSICAL: set[str] = {
    "loaded stall",
    "loaded start",
    "overcurrent",
    "thermal",
    "derailment",
    "3 foot failure",
}
