################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded, source-ordered evidence for the local train controller."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Generic
from typing import TypeVar


T = TypeVar("T")

# At 15 Hz allow two missing exposures before breaking correspondence
FRAME_GAP: float = 3 / 15
# Half a second spans at most 200 mm at the simulated 400 mm/s ceiling.
# Require a continuous, visible panel for interpolation across that gap
TRACK_GAP: float = 0.5
# Wider brackets are useful only for crossing interpolation. Thinning the
# archived approaches to 800 ms kept edge error under one 50 ms tick
CROSSING_GAP: float = 0.8
# Rest must span five nominal exposures, within the registered noise band
REST: float = 5 / 15
NOISE_MM: float = 2.0


@dataclass(frozen=True)
class Sample(Generic[T]):
    """All times in seconds on one local timeline. None done means queued."""

    source: float
    received: float
    done: float | None
    value: T


@dataclass(frozen=True)
class View:
    """Registered rear position, mm right of print center. None means unseen."""

    rear: float | None
    clear: bool | None


@dataclass(frozen=True)
class Rail:
    """Signed applied count if known, and differential volts."""

    count: int | None
    volts: float


@dataclass(frozen=True)
class Feed:
    """Stamp-matched Station and far RMS amperes and any hardware alarm."""

    station: float
    far: float
    alarm: bool = False

    def loaded(self) -> bool:
        # Outside both quiet examples' upper bands plus noise margin
        return self.station > 0.135 or self.far > 0.065


@dataclass
class Channel(Generic[T]):
    last: Sample[T] | None = None
    quality: str = "missing"

    def age(self, now: float) -> float:
        return now - self.last.source if self.last else float("inf")

    def accept(self, sample: Sample[T] | None, now: float, limit: float) -> bool:
        if not sample:
            if self.last and self.age(now) > limit:
                self.quality = "expired"
            return False
        if sample.done is None or sample.done > now:
            self.quality = "queued"
        elif not 0 <= sample.source <= sample.received <= sample.done <= now:
            self.quality = "clock"
        elif self.last and sample.source <= self.last.source:
            self.quality = "reordered"
        elif now - sample.source > limit:
            self.quality = "delayed"
        else:
            self.last = sample
            self.quality = "fresh"
            return True
        return False


@dataclass
class Pose:
    """Retain the last local estimate through occlusion, braking and recovery."""

    x: float | None = None
    time: float = -float("inf")
    velocity: float | None = None
    baseline: float = 0
    anchor: float = 0
    since: float = 0
    moving: float = -float("inf")
    forward: float = -float("inf")
    advances: int = 0
    armed: bool = False
    crossed: float = -float("inf")
    approach: bool = False
    covered: bool = False
    clear_since: float | None = None
    conflict: bool = False

    def still(self) -> bool:
        """Source-time displacement only. Caller must check intervening drive."""
        return self.covered and self.time - self.since >= REST

    def resting(self, now: float) -> bool:
        """Recent optical rest for diagnostic display only."""
        return self.still() and 0 <= now - self.time <= FRAME_GAP

    def observe(self, frame: Sample[View]) -> float | None:
        """Return interpolated exposure of a leftward rear crossing, once."""
        v: View = frame.value
        t: float = frame.source
        x: float | None = v.rear
        self.conflict = x is not None and (not isfinite(x) or v.clear is True)
        continuous: bool = self.covered
        self.covered = x is not None and v.clear is False and not self.conflict
        if not self.covered or x is None:
            self.approach = False
            if v.clear and not self.conflict:
                if self.clear_since is None:
                    self.clear_since = t
                elif 0 < t - self.clear_since <= TRACK_GAP:
                    self.armed = True
                else:
                    self.clear_since = t
            else:
                self.clear_since = None
            return None
        self.clear_since = None
        dt: float = t - self.time
        crossing: float | None = None
        if (
            self.armed
            and continuous
            and self.x is not None
            and 0 < dt <= CROSSING_GAP
            and self.x > 0 >= x
            and (
                (dt <= TRACK_GAP and self.approach)
                or (self.x > NOISE_MM and x < -NOISE_MM)
            )
        ):
            crossing = self.time + self.x * dt / (self.x - x)
            self.crossed = crossing
            self.armed = False
        if self.x is None or not continuous or not 0 < dt <= TRACK_GAP:
            self.advances = 0
            self.anchor, self.since = x, t
            self.velocity = None
            self.approach = False
        else:
            dx: float = x - self.x
            self.velocity = dx / dt
            self.baseline = dt
            if abs(x - self.anchor) > NOISE_MM:
                self.moving = t
                self.advances = self.advances + 1 if x < self.anchor else 0
                if self.advances >= 2:
                    self.forward = t
                self.anchor, self.since = x, t
            self.approach = dx < 0 and (dx < -NOISE_MM or self.advances >= 2) and x > 0
        self.time, self.x = t, x
        if self.still():
            # Leaving a stationary covered mark is not a return
            self.armed = False
            self.advances = 0
        return crossing
