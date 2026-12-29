################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local optical support around a bracketed independent event."""

from __future__ import annotations

from bisect import bisect_left
from collections.abc import Sequence
from dataclasses import dataclass

from oasis_control.measurement.phase import Interval


@dataclass(frozen=True)
class EdgeSupport:
    """Indices in the original observation sequence and signed timing bounds.

    The pair brackets the event midpoint. Only the nearer midpoint is
    counted as a phase observation. Both exposures retain their uncertainty.
    An event crossing a neighboring midpoint has ambiguous ordering.
    """

    before: int
    after: int
    nearest: int
    spacing_ns: int
    relative: Interval
    ambiguous_order: bool


def edge_support(
    exposures: Sequence[Interval],
    edge: Interval,
    max_spacing_ns: int,
    differential_ns: int = 0,
) -> EdgeSupport | None:
    """Find measured neighbors in irregular time, rejecting unsupported gaps.

    Use integer nanoseconds on a common clock. Exposure bounds include
    shutter extent and independent centering error. Supply the remaining
    relative clock bound once in differential_ns. No periodic extension,
    fitted phase, or wrapping is used to find the neighboring observations.
    """
    if (
        type(max_spacing_ns) is not int
        or max_spacing_ns <= 0
        or type(differential_ns) is not int
        or differential_ns < 0
    ):
        raise ValueError("invalid timing bound")

    # Twice the midpoint retains half-nanosecond distinctions at Unix epochs
    centers: list[int] = [x.lo + x.hi for x in exposures]
    if any(x >= y for x, y in zip(centers, centers[1:])):
        raise ValueError("exposures must be strictly ordered")
    t: int = edge.lo + edge.hi
    j: int = bisect_left(centers, t)
    if j == len(centers) or len(centers) < 2:
        return None
    if centers[j] == t and j + 1 < len(centers):
        # At an exact tie take the shorter adjacent observed interval
        if j == 0 or centers[j + 1] - t < t - centers[j - 1]:
            j += 1
    if j == 0:
        return None
    i: int = j - 1
    gap: int = (centers[j] - centers[i] + 1) // 2
    if gap > max_spacing_ns:
        return None
    nearest: int = i if t - centers[i] <= centers[j] - t else j
    a: Interval = exposures[i].relative(edge, differential_ns)
    b: Interval = exposures[j].relative(edge, differential_ns)
    return EdgeSupport(
        i, j, nearest, gap, a if nearest == i else b, a.hi >= 0 or b.lo <= 0
    )


def phase_separation(a: Interval, b: Interval, period_ns: int) -> Interval:
    """Bound the shorter circular separation of two uncertain signed times.

    Subtract any common timing effect before this comparison. The distance
    function turns at integer and half periods. Test the endpoints and any
    intervening extrema, rounding the upper bound outwards.
    """
    if type(period_ns) is not int or period_ns < 1:
        raise ValueError("expected positive integer period")
    delta: Interval = a.relative(b)
    left: int = delta.lo % period_ns
    right: int = delta.hi % period_ns
    da: int = min(left, period_ns - left)
    db: int = min(right, period_ns - right)
    wraps: bool = delta.lo // period_ns != delta.hi // period_ns
    peak: bool = (2 * delta.lo + period_ns - 1) // (2 * period_ns) <= (
        2 * delta.hi - period_ns
    ) // (2 * period_ns)
    return Interval(
        0 if wraps else min(da, db), (period_ns + 1) // 2 if peak else max(da, db)
    )
