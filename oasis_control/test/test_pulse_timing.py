################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Applied history and camera support on an integer wall clock."""

import pytest

from oasis_control.train.bidirectional import Dynamics
from oasis_control.train.bidirectional import Edge
from oasis_control.train.bidirectional import Segment
from oasis_control.train.bidirectional import State
from oasis_control.train.bidirectional import propagate
from oasis_control.train.longitudinal import Motor
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.pulse_timing import AppliedPulse
from oasis_control.train.pulse_timing import PulseBrackets
from oasis_control.train.rail_load import four_contact


T: int = 1798498352745527478


def test_brackets() -> None:
    """Keep sub-float-resolution ns and shutter endpoint ambiguities."""
    a: Edge = Edge(T, T + 2, T + 7)
    b: Edge = Edge(T + 15, T + 12, T + 20)
    pair: PulseBrackets = PulseBrackets(a, b)
    assert pair.support(T + 8, T + 14) == (True, True)
    assert pair.support(T + 4, T + 14) == (False, True)
    assert pair.support(T + 8, T + 16) == (False, True)
    assert pair.support(T + 2, T + 14) == (False, False)
    assert pair.support(T + 3, T + 20) == (False, False)
    assert len(pair.corners()) == 4
    assert pair.corners()[0] == AppliedPulse(T + 2, T + 15)
    assert pair.corners()[-1] == AppliedPulse(T + 7, T + 20)
    assert len(PulseBrackets(Edge(T, T, T), Edge(T + 1, T + 1, T + 1)).corners()) == 1
    with pytest.raises(ValueError):
        PulseBrackets(b, a)
    with pytest.raises(ValueError):
        pair.support(T + 2, T)
    with pytest.raises(ValueError):
        AppliedPulse.future(T, -1, 0)
    with pytest.raises(ValueError):
        AppliedPulse(T, True)


@pytest.mark.parametrize("sign", [-1, 1])
def test_clipping(sign: int) -> None:
    """A propagated query starts after application and skips prior motion."""
    m: Dynamics = Dynamics(
        Plant(
            (Motor(0.25, 1.2),),
            Vehicle(0.8, 0.2, 0.2, 0, 0, 0, 0.03),
            four_contact(),
            12.0,
            0.001,
        ),
        1.0,
    )
    x: State = State(0.176, sign * 0.03)
    pulse: AppliedPulse = AppliedPulse.future(T, 20_000_000, 150_000_000)
    off: Segment = Segment(0, 0, "brake")
    on: Segment = Segment(0, sign * 3.0, "drive")

    def at(start: int, end: int) -> State:
        return pulse.replay(
            m,
            x,
            T + start * 1_000_000,
            T + end * 1_000_000,
            before=off,
            during=on,
            after=off,
        )

    def check(start: int, end: int, parts: list[Segment]) -> None:
        y: State = at(start, end)
        z: State = propagate(m, x, parts)
        assert y.s == pytest.approx(z.s, abs=1e-7)
        assert y.v == pytest.approx(z.v, abs=1e-7)

    check(0, 10, [Segment(0.01, 0, "brake")])
    check(40, 90, [Segment(0.05, on.volts, "drive")])
    check(70, 200, [Segment(0.1, on.volts, "drive"), Segment(0.03, 0, "brake")])
    check(
        0,
        200,
        [
            Segment(0.02, 0, "brake"),
            Segment(0.15, on.volts, "drive"),
            Segment(0.03, 0, "brake"),
        ],
    )
    check(180, 200, [Segment(0.02, 0, "brake")])
    assert at(50, 50) == x
    with pytest.raises(ValueError):
        at(51, 50)
    with pytest.raises(ValueError):
        pulse.replay(
            m,
            x,
            T,
            T + 1,
            before=off,
            during=Segment(0.02, on.volts, "drive"),
            after=off,
        )
