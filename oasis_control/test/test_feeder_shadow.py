# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline measurement provenance, compensation and cut boundaries."""
import math
from dataclasses import replace

import pytest

from oasis_control.train.feeder_shadow import Report
from oasis_control.train.feeder_shadow import physical
from oasis_control.train.feeder_shadow import translated
from oasis_control.train.reachability import Interval


def test_observed_only() -> None:
    r = Report(5, 6, 9, 10, 4, (5,), 322 << 16 | 65535, 322 * 35.7 / 32768, False)
    assert r.available(10) and not r.available(9)
    assert r.q16_a() == 322 * 35.7 / 65536
    assert replace(r, legacy_a=None).q16_a() is None
    assert not replace(r, received_ns=None).available(20)
    assert not replace(r, received_ns=4).available(20)
    assert replace(r, filtered=True, word20=None, members_ns=None).q16_a() == r.q16_a()
    for bad in (0x80000000, 0xFFFFFFFF, -1, 321 << 16):
        with pytest.raises(ValueError):
            replace(r, word20=bad)
    with pytest.raises(ValueError):
        replace(r, schema="unknown")
    with pytest.raises(ValueError):
        replace(r, filtered=True)
    with pytest.raises(ValueError):
        replace(r, members_ns=(5, 5))


@pytest.mark.parametrize("size", [1, 2, 3, 15])
def test_inclusive(size: int) -> None:
    edge = math.ceil(0.35 * size * 32768 / 35.7)
    for n in (edge - 1, edge, edge + 1):
        x = n * 35.7 / 32768 / size
        assert (x >= 0.35) == (x / 2 >= 0.175) == (n >= edge)


def test_signed_shift_and_gain() -> None:
    b = 0.063
    for u in (-0.18, 0, 0.18):
        y = abs(u - b)
        z = translated(y, b)
        assert z.lo - 1e-14 <= abs(u) <= z.hi + 1e-14
        p = physical(y, b, Interval(0.9, 1.1), 0.02)
        assert p.lo <= abs(u) <= p.hi
    with pytest.raises(ValueError):
        physical(0.1, b, Interval(0, 1), 0.03)
    with pytest.raises(ValueError):
        translated(-0.1, b)
