################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Measured neighbors must survive irregular clocks and aliasing."""

import pytest

from oasis_control.measurement.edge_phase import edge_support
from oasis_control.measurement.edge_phase import phase_separation
from oasis_control.measurement.phase import Interval


def test_actual_neighbors() -> None:
    epoch: int = 1798510908463223164
    seq: list[Interval] = [
        Interval(epoch + i - 3, epoch + i + 3) for i in (0, 66, 120, 252)
    ]
    edge: Interval = Interval(epoch + 75, epoch + 77)
    out = edge_support(seq, edge, 80, 2)
    assert out is not None
    assert (out.before, out.after, out.nearest, out.spacing_ns) == (1, 2, 1, 54)
    assert out.relative == Interval(-16, -4)
    assert not out.ambiguous_order
    assert edge_support(seq, Interval(epoch + 130, epoch + 146), 80) is None
    assert edge_support(seq, Interval(epoch - 6, epoch - 1), 80) is None
    exact = edge_support(seq, seq[1], 60)
    assert exact and exact.ambiguous_order and exact.nearest == 1
    with pytest.raises(ValueError):
        edge_support(seq[::-1], edge, 80)
    with pytest.raises(ValueError):
        edge_support(seq, edge, 80, -1)


def test_phase_bounds() -> None:
    assert phase_separation(Interval(0, 0), Interval(68, 72), 70) == Interval(0, 2)
    assert phase_separation(Interval(-5, 5), Interval(25, 45), 70) == Interval(20, 35)
    for period in range(2, 17):
        for lo in range(-22, 23):
            for hi in range(lo, lo + period + 2):
                span = phase_separation(Interval(lo, hi), Interval(0, 0), period)
                exact: list[int] = [
                    min(k % period, -k % period) for k in range(lo, hi + 1)
                ]
                assert span.lo == min(exact)
                assert max(exact) <= span.hi <= max(exact) + period % 2
