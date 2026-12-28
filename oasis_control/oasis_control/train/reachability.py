# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Robust one-dimensional motion screens in unwrapped rear metres."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Interval:
    """Closed support [lo, hi] on one unwrapped branch, both in metres."""

    lo: float
    hi: float

    def __post_init__(self) -> None:
        """Reject invalid or disjoint endpoints."""
        if not -math.inf < self.lo <= self.hi < math.inf:
            raise ValueError("Invalid support interval")

    def meet(self, other: Interval) -> Interval | None:
        """Common positions, preserving empty and single-point results."""
        a: float = max(self.lo, other.lo)
        b: float = min(self.hi, other.hi)
        return Interval(a, b) if a <= b else None

    def covers(self, other: Interval) -> bool:
        """Require the entire interval, including both edges."""
        return self.lo <= other.lo and other.hi <= self.hi

    def add(self, travel: Interval) -> Interval:
        """All possible signed endpoints without wrapping."""
        return Interval(self.lo + travel.lo, self.hi + travel.hi)

    def starts(self, travel: Interval) -> Interval | None:
        """Origins where every travel outcome ends in this interval."""
        lo: float = self.lo - travel.lo
        hi: float = self.hi - travel.hi
        return Interval(lo, hi) if lo <= hi else None


@dataclass(frozen=True)
class Leg:
    """A sweep from rest and a separately qualified success subset.

    Both intervals contain signed offsets in metres from the actual
    starting rear. Sweep includes origin, overshoot, loss of pickup and
    failed withdrawal cases through the protective stop. Success contains
    possible independently verified terminal offsets and excludes failures.
    None means there is no support for planning a successor.
    """

    sweep: Interval
    success: Interval | None

    def __post_init__(self) -> None:
        """Success cannot exceed the full protected sweep."""
        if not self.sweep.lo <= 0 <= self.sweep.hi or (
            self.success is not None and not self.sweep.covers(self.success)
        ):
            raise ValueError("Incomplete protected sweep")

    def origins(
        self, physical: Interval, visible: Interval, following: Interval | None = None
    ) -> Interval | None:
        """Require physical clearance and evidence throughout this leg.

        Each corridor already applies to the rear. Remove body overhangs
        once when building physical. For an optional following leg, require
        every successful endpoint to be in its allowed origins. A failed
        movement ends the sequence irrespective of remaining room.
        """
        common: Interval | None = physical.meet(visible)
        if common is None:
            return None
        allowed: Interval | None = common.starts(self.sweep)
        if allowed is None or following is None:
            return allowed
        if self.success is None:
            return None
        continuation: Interval | None = following.starts(self.success)
        return allowed.meet(continuation) if continuation else None


def sequence(
    physical: Interval, visible: Interval, legs: tuple[Leg, ...], allowance_m: float
) -> Interval | None:
    """Work backward, then charge the common origin allowance once.

    The caller supplies total signed movement ranges across the applicable
    surfaces and histories. Position error shared across the path must not
    also enter each relative movement. Re-evaluate actual rest after every
    leg. Feasible geometry confers no motion or continuation authority.
    """
    if not 0 <= allowance_m < math.inf or not legs:
        raise ValueError("Missing sequence or invalid allowance")
    required: Interval | None = None
    for leg in reversed(legs):
        required = leg.origins(physical, visible, required)
        if required is None:
            return None
    assert required is not None
    return required.starts(Interval(-allowance_m, allowance_m))
