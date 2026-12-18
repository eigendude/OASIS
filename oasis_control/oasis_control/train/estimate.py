################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Source-time replay with a bounded live window and a separate scoring cursor."""

from __future__ import annotations

from bisect import bisect_left
from collections import deque
from copy import copy
from dataclasses import dataclass
from dataclasses import field
from math import exp
from math import isfinite
from operator import attrgetter

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View


# Retain four seconds for correction (80 decisions at 20 Hz). No promise of
# exact live reconstruction beyond that memory budget
LAG: float = 4.0
CAPACITY: int = 100
BATCH: int = 32


@dataclass(frozen=True)
class Estimate:
    """Local rear position and signed velocity now, error radius in mm."""

    x: float
    v: float
    radius: float
    source: float


@dataclass(frozen=True)
class Response:
    """End of interval in seconds, previous demand and independent response."""

    end: float
    demand: int
    applied: int | None
    volts: float | None


@dataclass(frozen=True)
class Dynamics:
    """A single consist's leftward speed magnitudes (mm/s) and time constants."""

    speeds: dict[int, float]
    acceleration: float
    brake: float
    # Error allowance per predicted mm and spread of effective braking time
    drift: float
    coast_spread: float

    def predict(
        self,
        x: float,
        v: float,
        source: float,
        history: deque[Response],
        baseline: float = 0,
    ) -> Estimate | None:
        """Propagate a corrected exposure forward across actual drive changes."""
        if (
            not self.speeds
            or not history
            or source < history[-1].end - LAG
            or source > history[-1].end
        ):
            return None
        if source < history[0].end and len(history) == CAPACITY:
            return None
        start: float = x
        resting: bool = v == 0
        t: float = source
        radius: float = NOISE_MM
        prior: int | None = None
        for r in history:
            if r.end <= t:
                continue
            dt: float = r.end - t
            t = r.end
            if dt > LAG or r.volts is None or not isfinite(r.volts):
                return None
            # Select a calibrated speed curve only with matching rail response.
            # Never populate the independent applied field from a request
            setting: int | None = r.applied
            if setting is None:
                if not Rail(None, r.volts).matches(r.demand):
                    return None
                setting = r.demand
            if setting:
                if setting not in self.speeds:
                    return None
                # Rail sag is relative to the measured count-bin voltage.
                # Bound correction during ADC settling after a command change
                nominal: float = 0.92 * center_mv(setting) / 1000
                gain: float = min(1.1, max(0.9, r.volts / nominal))
                target: float = -self.speeds[setting] * gain
                tau: float = self.acceleration
            else:
                target = 0
                tau = self.brake
            # Integrate first-order velocity exactly over each held segment
            change: float = (target - v) * (1 - exp(-dt / tau))
            dx: float = target * dt - change * tau
            if r.demand != setting:
                radius += abs(target - v) * dt
            if prior != setting and not setting:
                radius += abs(v) * self.coast_spread
            prior = setting
            # A two-point velocity is centered half a frame interval behind
            # the anchor. Allow for that lag during acceleration and braking
            radius += abs(change) * baseline / 2 + abs(dx) * self.drift
            x += dx
            v += change
        # Voltage alone cannot prove breakaway. Include remaining at rest
        if resting:
            radius = max(radius, abs(x - start) + NOISE_MM)
        return Estimate(x, v, radius, source)


@dataclass
class Timeline:
    """Retain ordered, distinct exposures. Only finalized edges earn credit."""

    frames: list[Sample[View]] = field(default_factory=list)
    committed: Pose = field(default_factory=Pose)
    pose: Pose = field(default_factory=Pose)
    history: deque[Response] = field(default_factory=lambda: deque(maxlen=CAPACITY))
    estimate: Estimate | None = None
    dropped: int = 0
    duplicates: int = 0
    reordered: int = 0
    quality: str = "missing"
    watermark: float = -1

    def insert(self, f: Sample[View], now: float) -> None:
        if f.done is None or f.done > now:
            self.quality = "queued"
            return
        if not 0 <= f.source <= f.received <= f.done <= now:
            self.quality = "clock"
            return
        if f.source <= self.watermark or now - f.source > LAG:
            self.dropped += 1
            self.quality = "outside history"
            return
        n: int = bisect_left(self.frames, f.source, key=attrgetter("source"))
        if n < len(self.frames) and self.frames[n].source == f.source:
            self.duplicates += 1
            if self.frames[n].value != f.value:
                self.frames[n] = Sample(f.source, f.received, f.done, View(None, None))
                self.quality = "conflict"
            return
        self.reordered += int(n < len(self.frames))
        self.frames.insert(n, f)
        if len(self.frames) > CAPACITY:
            # Refuse to invent an edge over an overwritten history
            self.frames.pop(0)
            self.committed = Pose()
            self.dropped += 1
        self.quality = "available"

    def update(
        self, response: Response, frames: tuple[Sample[View], ...], model: Dynamics
    ) -> float | None:
        now: float = response.end
        if self.history and self.history[-1].end >= now:
            raise ValueError("Response clock regression")
        self.history.append(response)
        self.dropped += max(0, len(frames) - BATCH)
        for f in frames[-BATCH:]:
            self.insert(f, now)
        self.watermark = now - LAG
        if not frames and self.frames and self.frames[-1].source < self.watermark:
            self.quality = "outside history"
        edge: float | None = None
        while self.frames and self.frames[0].source <= self.watermark:
            hit: float | None = self.committed.observe(self.frames.pop(0))
            if hit is not None:
                edge = hit
        # Speculative local pose uses every measured exposure immediately.
        # Reconstruct on a correction without rolling back any control state
        if frames or edge is not None:
            self.pose = copy(self.committed)
            for f in self.frames:
                self.pose.observe(f)
        p: Pose = self.pose
        self.estimate = None
        if (
            p.x is not None
            and p.time >= self.watermark
            and p.covered
            and (p.velocity is not None or p.still())
        ):
            self.estimate = model.predict(
                p.x,
                0 if p.still() else p.velocity or 0,
                p.time,
                self.history,
                p.baseline,
            )
        return edge
