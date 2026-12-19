################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Ordered passage evidence and finite study effort, independent of live pose."""

from __future__ import annotations

from bisect import bisect_left
from collections import Counter
from dataclasses import dataclass
from dataclasses import field
from math import isfinite
from operator import attrgetter

from oasis_control.train.estimate import BATCH
from oasis_control.train.estimate import LAG
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View


# Allow two additional seconds for historical delivery. Two independent
# 15 Hz readers can contribute 180 distinct exposures during that interval
HISTORY: float = LAG + 2
# When a milestone is overdue, retain two more seconds for late work.
# At most 240 distinct frames plus a batch of scheduling slack
EXTENDED: float = HISTORY + 2
DEPTH: int = 240 + BATCH
# Validated interpolation horizon, in seconds
SPAN: float = 1.0
# Round the 53.3 mm/s² equivalent residual on the fit set up to 80.
# This is a curvature allowance, not a physical acceleration guarantee
CURVATURE: float = 80.0
# One control tick, in seconds
PRECISION: float = 0.05


@dataclass(frozen=True)
class Plane:
    """One fixed registration for every interval in the study.

    Position and last usable entry coordinate are mm right of print
    center. Curvature is the empirical interpolation allowance in mm/s².
    """

    position: float = 0
    entry: float = float("inf")
    curvature: float = CURVATURE

    def __post_init__(self) -> None:
        """Require space for a resolved approach before the plane."""
        if not (
            isfinite(self.position)
            and self.entry > self.position + NOISE_MM
            and isfinite(self.curvature)
            and self.curvature > 0
        ):
            raise ValueError("Invalid measurement plane")


def uncertainty(seconds: float, travel: float, curvature: float) -> float:
    """Empirical timestamp radius in seconds for a resolved rear bracket."""
    if not 0 < seconds <= SPAN or not isfinite(travel) or travel <= 0:
        return float("inf")
    # Linear interpolation of a curve with bounded second derivative has
    # peak deviation A dt² / 8. Convert the total mm allowance at secant speed
    return (NOISE_MM + curvature * seconds**2 / 8) * seconds / travel


@dataclass
class Passages:
    """Leftward crossings only. Watermark, timestamps and error in seconds."""

    plane: Plane = Plane()
    # Slow spatial returns need both signs, without a flying time claim
    spatial: bool = False
    pending: list[Sample[View]] = field(default_factory=list)
    watermark: float = -1
    lag: float = HISTORY
    start: float = -1
    launches: list[float] = field(default_factory=list)
    clear: float | None = None
    armed: bool = False
    covered: bool = False
    before: tuple[float, float] | None = None
    reason: str = ""
    last_rejection: str = ""
    last_observed: float | None = None
    radius: float | None = None
    reliable: int = 0
    rejected: Counter[str] = field(default_factory=Counter)
    lost: Counter[str] = field(default_factory=Counter)

    def reject(self, reason: str) -> None:
        self.last_rejection = reason
        self.rejected[reason] += 1
        self.before = None
        self.armed = self.covered = False
        self.reason = ""

    def observe(self, f: Sample[View]) -> float | None:
        t: float = f.source
        x: float | None = f.value.rear
        self.last_observed = t
        if f.value.clear is True and x is None:
            if self.covered:
                self.reject(self.reason or "missing departure")
            # Clear observations establish absence, not a velocity. Require
            # two consecutive clear views within one retained history
            if self.clear is not None and 0 < t - self.clear <= HISTORY:
                self.armed = True
            self.clear = t
            return None
        self.clear = None
        if not self.armed:
            return None
        if x is None or not isfinite(x) or f.value.clear is not False:
            if self.covered:
                # Discard the old bracket. A newly resolved approach can
                # still supply both signs without bridging this gap
                self.before = None
                self.reason = "lost correspondence"
            return None
        self.covered = True
        if x > self.plane.entry:
            self.before = None
            self.reason = "outside calibrated entry"
            return None
        x -= self.plane.position
        if x > NOISE_MM:
            if self.before and x > self.before[1] + 2 * NOISE_MM:
                self.reject("reversal")
                return None
            self.before = (t, x)
            self.reason = ""
            return None
        if x >= -NOISE_MM:
            # Retain the last definitely positive exposure across the noise band
            self.reason = "ambiguous sign"
            return None
        if not self.before:
            self.reject(self.reason or "missing approach")
            return None
        u, y = self.before
        self.radius = uncertainty(t - u, y - x, self.plane.curvature)
        if t - u > SPAN or (not self.spatial and self.radius > PRECISION):
            self.reject("bracket span" if t - u > SPAN else "timestamp uncertainty")
            return None
        self.armed = self.covered = False
        self.before = None
        self.reason = ""
        self.reliable += 1
        return u + (t - u) * y / (y - x)

    def advance_launch(self, t: float) -> None:
        # Keep frames from before a recovery until their scoring deadline.
        # Never reuse a pre-launch clear pair to count a new departure
        while self.launches and self.launches[0] <= t:
            self.start = self.launches.pop(0)
            self.clear = self.before = None
            self.armed = self.covered = False
            self.reason = ""

    def update(
        self, now: float, start: float, frames: tuple[Sample[View], ...]
    ) -> float | None:
        """Only drain a bounded batch. Never overwrite unresolved evidence."""
        if start > (self.launches[-1] if self.launches else self.start):
            self.launches.append(start)
            if self.start < 0:
                self.advance_launch(start)
        if len(frames) > 2 * BATCH:
            self.lost["ingress"] += len(frames)
            self.invalidate(now)
            return None
        for f in frames:
            if f.done is None or not 0 <= f.source <= f.received <= f.done <= now:
                self.lost["clock or pending"] += 1
                continue
            if f.source < self.start:
                continue
            # The first decision after a timely completion may run past
            # the delay bound. Never reopen a previously finalized stamp
            if f.source <= self.watermark or f.done > f.source + self.lag:
                self.lost["late"] += 1
                continue
            n: int = bisect_left(self.pending, f.source, key=attrgetter("source"))
            if n < len(self.pending) and self.pending[n].source == f.source:
                if self.pending[n].value != f.value:
                    self.pending[n] = Sample(
                        f.source, f.received, f.done, View(None, None)
                    )
                    self.lost["conflict"] += 1
                continue
            if len(self.pending) == DEPTH:
                self.lost["capacity"] += 1
                self.invalidate(now)
                return None
            self.pending.insert(n, f)
        self.watermark = max(self.watermark, now - self.lag)
        edge: float | None = None
        for _ in range(BATCH):
            if not self.pending or self.pending[0].source > self.watermark:
                self.advance_launch(self.watermark)
                return edge
            self.advance_launch(self.pending[0].source)
            hit: float | None = self.observe(self.pending.pop(0))
            if hit is not None:
                if edge is not None:
                    self.invalidate(now)
                    return None
                edge = hit
        if self.pending and self.pending[0].source <= self.watermark:
            self.invalidate(now)
            return None
        return edge

    def invalidate(self, now: float) -> None:
        self.pending.clear()
        self.advance_launch(now)
        self.watermark = now
        self.clear = None
        self.reject("evidence overflow")


@dataclass
class Progress:
    """Effort since pair completion and last improvement within this setting."""

    entered: float | None = None
    advanced: float = 0
    since: float = 0
    # Open-loop travel at nominal speed. No credit or clearance uses it
    nominal_mm: float = 0
    best: int = 0
    focus: bool = False
    needed: str = "settled anchor"
    timed_out: bool = False

    def step(
        self, now: float, dt: float, speed: float, slowest: float, rank: int, park: bool
    ) -> bool:
        """Count each milestone once. Reacquiring an anchor cannot renew effort."""
        if self.entered is None:
            self.entered = self.advanced = now
        self.nominal_mm += dt * speed
        if rank > self.best:
            self.best = rank
            self.advanced = now
            self.nominal_mm = 0
        self.needed = (
            "verified stop"
            if park
            else ("settled anchor", "first interval", "adjacent interval")[rank]
        )
        self.since = now - self.advanced
        # After one overdue pass use all available recent observations.
        # Allow two complete three-pass attempts, or two parking approaches
        self.focus |= self.since > slowest + HISTORY or rank < self.best
        self.timed_out = (
            now - self.entered > (2 if park else 6) * slowest + HISTORY + SPAN
        )
        return self.timed_out
