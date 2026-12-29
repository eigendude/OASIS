################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check circular exposure support against exhaustive integer timestamps."""
from __future__ import annotations

import pytest

from oasis_control.measurement.phase import Interval
from oasis_control.measurement.phase import PhaseCoverage
from oasis_control.measurement.phase import coverage
from oasis_control.measurement.phase import upper_gap_ns


def test_relative() -> None:
    """Keep exact ns beyond double precision and across phase zero."""
    origin: int = 1798501166337937979
    a: Interval = Interval(origin - 2, origin + 3).relative(
        Interval(origin, origin + 2)
    )
    assert a == Interval(-4, 3)
    q: PhaseCoverage = coverage([a], 100, 4)
    assert q.possible == (1, 0, 0, 1)
    assert q.definite == (0, 0, 0, 0)
    assert q.largest_gap_ns == 100
    assert coverage([], 100, 7).largest_gap_ns == 100
    assert (
        coverage([Interval(i, i) for i in range(0, 100, 10)], 100, 10).largest_gap_ns
        == 10
    )
    with pytest.raises(ValueError):
        coverage([], 10, 0)
    with pytest.raises(ValueError):
        Interval(4, 3)


def test_all_bins() -> None:
    """Exhaustive fractional bin boundaries, wraps and multi-cycle windows."""
    for period in (7, 16):
        for bins in (1, 3, 5):
            for lo in range(-period, period):
                for hi in range(lo, lo + 2 * period):
                    q: PhaseCoverage = coverage([Interval(lo, hi)], period, bins)
                    hits: set[int] = {
                        k % period * bins // period for k in range(lo, hi + 1)
                    }
                    assert sum(q.histogram) == 1
                    assert q.possible == tuple(int(i in hits) for i in range(bins))
                    assert q.definite == tuple(int(hits == {i}) for i in range(bins))


def test_relative_support() -> None:
    t = 1798501166337937979
    frame = Interval(t - 2, t + 5)
    x = frame.relative(Interval(t, t + 2), 3)
    assert x == Interval(-7, 8)
    assert x.arcs(20) == (Interval(0, 8), Interval(13, 19))
    assert x.arcs(16) == (Interval(0, 15),)
    with pytest.raises(ValueError):
        x.relative(frame, -1)


def test_integer_circle() -> None:
    for period in range(1, 13):
        for start in range(-period, period):
            for width in range(2 * period):
                x = Interval(start, start + width)
                indices = {k % period for k in range(start, start + width + 1)}
                assert indices == {
                    k for arc in x.arcs(period) for k in range(arc.lo, arc.hi + 1)
                }


def test_uncertain_gap() -> None:
    """Also check all choices under a reversal of midpoint order."""
    assert upper_gap_ns([], 20) == 20
    assert upper_gap_ns([Interval(-1, 1), Interval(10, 10)], 20) == 12
    assert upper_gap_ns([Interval(4, 5), Interval(15, 15)], 20) == 13
    values = [Interval(-1, 1), Interval(0, 2), Interval(5, 6), Interval(10, 12)]
    limit = upper_gap_ns(values, 16)
    for a in range(-1, 2):
        for b in range(3):
            for c in range(5, 7):
                for d in range(10, 13):
                    samples = [Interval(t, t) for t in (a, b, c, d)]
                    assert coverage(samples, 16, 4).largest_gap_ns <= limit
