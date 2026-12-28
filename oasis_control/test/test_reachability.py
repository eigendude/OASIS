# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Pathwise support for signed movements through a partial camera view."""

import pytest

from oasis_control.train.reachability import Interval
from oasis_control.train.reachability import Leg
from oasis_control.train.reachability import sequence


def test_distinct_support() -> None:
    """Neither visibility nor a narrow success interval relaxes failure containment."""
    body = Interval(0.04, 0.312)
    stripe = Interval(0.1166, 0.3685)
    whole = Interval(0.1166, 0.2175)
    up = Leg(Interval(0, 0.095), Interval(0.018, 0.041))
    down = Leg(Interval(-0.060, 0), Interval(-0.04, -0.012))
    assert sequence(body, whole, (up, down), 0.002) is None
    support = sequence(body, stripe, (up, down), 0.002)
    assert support is not None
    assert support.lo == pytest.approx(0.1606)
    assert support.hi == pytest.approx(0.215)
    # A stalled first leg still ends the mission. Including stall in
    # success requires a wider support margin before any continuation
    stalled = Leg(up.sweep, Interval(0, 0.041))
    robust = sequence(body, stripe, (stalled, down), 0.002)
    assert robust is not None
    assert robust.lo == pytest.approx(0.1786)
    unknown = Leg(up.sweep, None)
    assert sequence(body, stripe, (unknown,), 0.002) == sequence(
        body, stripe, (up,), 0.002
    )
    assert sequence(body, stripe, (unknown, down), 0.002) is None


def test_all_orders() -> None:
    """Enumerate endpoint and sweep extrema independently of the inverse calculation."""
    span = Interval(-10, 20)
    a = Leg(Interval(-1, 7), Interval(4, 6))
    b = Leg(Interval(-6, 0), Interval(-6, -4))
    for legs in [(a, b, a), (b, a, b), (a, a, b), (b, b, a)]:
        valid = sequence(span, Interval(-6, 17), legs, 1)
        for start in range(-10, 21):
            starts: set[float] = {start - 1, start + 1}
            ok = True
            for leg in legs:
                assert leg.success
                for x in starts:
                    ok &= -6 <= x + leg.sweep.lo and x + leg.sweep.hi <= 17
                starts = {
                    x + y for x in starts for y in (leg.success.lo, leg.success.hi)
                }
            assert bool(valid and valid.covers(Interval(start, start))) == ok


def test_degenerate() -> None:
    """Support must include the starting point and be finite."""
    p = Interval(0, 0)
    assert p.starts(p) == p and p.add(p) == p
    assert p.meet(Interval(2, 3)) is None
    assert Leg(p, None).origins(p, Interval(2, 3)) is None
    for x in [float("inf"), float("nan"), -1]:
        with pytest.raises(ValueError):
            sequence(p, p, (Leg(p, None),), x)
    with pytest.raises(ValueError):
        Leg(Interval(1, 2), None)
    with pytest.raises(ValueError):
        Leg(Interval(-1, 0), Interval(-2, -1))
    with pytest.raises(ValueError):
        Interval(2, 1)
