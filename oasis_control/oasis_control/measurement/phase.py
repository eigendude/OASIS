################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exposure timing relative to a separately bracketed source event."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass


@dataclass(frozen=True)
class Interval:
    """Inclusive lower and upper epochs or relative times in integer ns."""

    lo: int
    hi: int

    def __post_init__(self) -> None:
        """Reject fractional, unordered or ambiguous timestamps."""
        if type(self.lo) is not int or type(self.hi) is not int or self.hi < self.lo:
            raise ValueError("invalid integer interval")

    def relative(self, origin: Interval, relative_error_ns: int = 0) -> Interval:
        """Bound a difference, retaining any unshared timing uncertainty.

        Cancel a known shared clock offset before forming the two intervals.
        Add any remaining differential clock bound once. An unbounded
        residual cannot be represented by this interval.
        """
        if type(relative_error_ns) is not int or relative_error_ns < 0:
            raise ValueError("expected a nonnegative clock allowance")
        return Interval(
            self.lo - origin.hi - relative_error_ns,
            self.hi - origin.lo + relative_error_ns,
        )

    def arcs(self, period_ns: int) -> tuple[Interval, ...]:
        """Split support crossing phase zero without losing negative samples."""
        if type(period_ns) is not int or period_ns < 1:
            raise ValueError("expected a positive integer period")
        if self.hi - self.lo >= period_ns - 1:
            return (Interval(0, period_ns - 1),)
        a: int = self.lo % period_ns
        b: int = self.hi % period_ns
        if a <= b:
            return (Interval(a, b),)
        return (Interval(0, b), Interval(a, period_ns - 1))


@dataclass(frozen=True)
class PhaseCoverage:
    """Circular sampling statistics for one anchor per independent trial.

    phase_ns holds midpoint phases modulo period_ns. Histogram counts use
    equal half-open bins. possible counts each trial once per overlapping
    bin. definite counts a trial only if confined to one bin. largest_gap_ns
    includes the wrap to the first phase. An empty sample leaves a whole
    period uncovered. None of these measures is a temporal resolution.
    """

    period_ns: int
    phase_ns: tuple[int, ...]
    histogram: tuple[int, ...]
    possible: tuple[int, ...]
    definite: tuple[int, ...]
    largest_gap_ns: int


def coverage(intervals: Sequence[Interval], period_ns: int, bins: int) -> PhaseCoverage:
    """Count exposure phases with uncertainty and circular wraparound."""
    if type(period_ns) is not int or type(bins) is not int or not 0 < bins <= period_ns:
        raise ValueError("expected a positive integer period and bin count")
    phases: list[int] = []
    histogram: list[int] = [0] * bins
    possible: list[int] = [0] * bins
    definite: list[int] = [0] * bins
    for sample in intervals:
        center: int = ((sample.lo + sample.hi) // 2) % period_ns
        phases.append(center)
        histogram[center * bins // period_ns] += 1
        first: int = sample.lo * bins // period_ns
        last: int = sample.hi * bins // period_ns
        for j in range(first, min(last + 1, first + bins)):
            possible[j % bins] += 1
        if first == last or bins == 1:
            definite[first % bins] += 1
    ordered: list[int] = sorted(phases)
    gap: int = period_ns
    if ordered:
        gap = max(
            b - a for a, b in zip(ordered, ordered[1:] + [ordered[0] + period_ns])
        )
    return PhaseCoverage(
        period_ns,
        tuple(phases),
        tuple(histogram),
        tuple(possible),
        tuple(definite),
        gap,
    )


def upper_gap_ns(intervals: Sequence[Interval], period_ns: int) -> int:
    """Bound the largest gap under any selection from the intervals.

    If an arc is empty, shrinking both edges by the largest interval
    radius leaves an arc containing no midpoint. This argument also
    covers changes in the order of triggers and wrapping at zero.
    Exposure integration and response variability still limit resolution.
    """
    nominal: int = coverage(intervals, period_ns, 1).largest_gap_ns
    radius: int = max(((v.hi - v.lo + 1) // 2 for v in intervals), default=0)
    return min(period_ns, nominal + 2 * radius)
