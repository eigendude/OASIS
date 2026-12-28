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
