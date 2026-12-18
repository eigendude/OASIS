################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Source-time measurements. Positive displacement follows the chosen axis."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import pairwise
from math import isfinite


@dataclass(frozen=True)
class Delivery:
    observation_ns: int
    published_ns: int | None
    received_ns: int | None
    callback_ns: int

    def delays_ns(self) -> tuple[int | None, int | None, int | None]:
        """Capture to publication, DDS transit and queue delay. Keep clock skew."""
        clocks: tuple[int | None, ...] = (
            self.observation_ns,
            self.published_ns,
            self.received_ns,
            self.callback_ns,
        )
        a, b, c = (
            end - start if start and end else None for start, end in pairwise(clocks)
        )
        return a, b, c


@dataclass(frozen=True)
class Position:
    stamp_ns: int
    mm: float


def _validate(points: list[Position], gap_ns: int) -> None:
    if (
        gap_ns <= 0
        or not points
        or any(p.stamp_ns <= 0 or not isfinite(p.mm) for p in points)
    ):
        raise ValueError("Invalid position series")
    if any(not 0 < b.stamp_ns - a.stamp_ns <= gap_ns for a, b in pairwise(points)):
        raise ValueError("Discontinuous position series")


def breakaway(
    points: list[Position],
    first_duty_ns: int,
    direction: int,
    noise_mm: float,
    gap_ns: int,
) -> int | None:
    """First of two sustained displacements from the last pre-drive sample."""
    _validate(points, gap_ns)
    if direction not in (-1, 1) or noise_mm <= 0 or not isfinite(noise_mm):
        raise ValueError("Need direction and a measured noise floor")
    prior: list[Position] = [p for p in points if p.stamp_ns <= first_duty_ns]
    if not prior or first_duty_ns - prior[-1].stamp_ns > gap_ns:
        raise ValueError("Missing baseline")
    base: float = prior[-1].mm
    for a, b in pairwise(points[len(prior) :]):
        if (a.mm - base) * direction > noise_mm and (b.mm - a.mm) * direction > 0:
            return a.stamp_ns - first_duty_ns
    return None


@dataclass(frozen=True)
class Coast:
    estimate_mm: float
    low_mm: float
    high_mm: float


def coast(points: list[Position], zero_ns: int, gap_ns: int) -> Coast:
    """Signed travel from interpolated zero duty to independently verified rest.

    Bounds assume monotone travel between the bracketing exposures only.
    They exclude calibration and synchronization uncertainty.
    """
    _validate(points, gap_ns)
    rest: float = points[-1].mm
    for a, b in pairwise(points):
        if a.stamp_ns <= zero_ns <= b.stamp_ns:
            fraction: float = (zero_ns - a.stamp_ns) / (b.stamp_ns - a.stamp_ns)
            estimate: float = rest - (a.mm + fraction * (b.mm - a.mm))
            if fraction in (0, 1):
                return Coast(estimate, estimate, estimate)
            return Coast(estimate, rest - max(a.mm, b.mm), rest - min(a.mm, b.mm))
    raise ValueError("No camera bracket at zero duty")
