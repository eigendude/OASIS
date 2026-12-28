# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exercise the offline boundary between a decision and its revisions."""

from dataclasses import replace

import pytest

from oasis_control.train.bidirectional import Dynamics
from oasis_control.train.bidirectional import Edge
from oasis_control.train.bidirectional import Segment
from oasis_control.train.bidirectional import State
from oasis_control.train.bidirectional import propagate
from oasis_control.train.decision_replay import Change
from oasis_control.train.decision_replay import Estimate
from oasis_control.train.decision_replay import History
from oasis_control.train.longitudinal import Motor
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.rail_load import four_contact


T: int = 1798498352745527478
MS: int = 1000000
OFF: Segment = Segment(0, 0, "brake")
ON: Segment = Segment(0, 3, "drive")
A: Change = Change(Edge(T + 2 * MS, T + MS, T + 4 * MS), T + 7 * MS, T + 3 * MS, ON)
B: Change = Change(
    Edge(T + 54 * MS, T + 55 * MS, T + 60 * MS), T + 68 * MS, T + 56 * MS, OFF
)
LOG: History = History(T, T + MS, T + 120 * MS, OFF, (A, B))


def test_receipts() -> None:
    """Pending commands withhold the estimate even after the physical edge."""
    for stamp in [0, 1, 4, 6, 55, 60, 67, 121]:
        with pytest.raises(ValueError):
            LOG.inputs(T, T + stamp * MS)
    assert LOG.inputs(T + 3 * MS, T + 7 * MS) == (replace(ON, seconds=4 * MS * 1e-9),)
    assert LOG.inputs(T + 54 * MS, T + 68 * MS) == (
        replace(ON, seconds=2 * MS * 1e-9),
        replace(OFF, seconds=12 * MS * 1e-9),
    )
    assert LOG.inputs(T + 68 * MS, T + 68 * MS) == ()
    other: History = replace(LOG, changes=(A, replace(B, drive=Segment(0, 0, "open"))))
    assert LOG.inputs(T, T + 54 * MS) == other.inputs(T, T + 54 * MS)


def test_clocks() -> None:
    """Epoch precision, tape order, input source and availability matter."""
    with pytest.raises(ValueError):
        replace(A, at_ns=T + 2 * MS - 1)
    with pytest.raises(ValueError):
        replace(A, receipt_ns=T + 4 * MS - 1)
    with pytest.raises(ValueError):
        replace(B, drive=replace(OFF, seconds=0.01))
    with pytest.raises(ValueError):
        replace(LOG, changes=(B, A))
    with pytest.raises(ValueError):
        replace(LOG, initial=replace(OFF, seconds=0.01))
    with pytest.raises(ValueError):
        LOG.inputs(T - 1, T + MS)
    with pytest.raises(ValueError):
        LOG.inputs(True, T + MS)
    with pytest.raises(ValueError):
        Estimate(State(0.15, 0), T, T + 2, T + 1)


@pytest.mark.parametrize("sign", [-1, 1])
def test_as_of(sign: int) -> None:
    """Exposure and confirmation age never enter twice."""
    model: Dynamics = Dynamics(
        Plant(
            (Motor(0.25, 1.2),),
            Vehicle(0.8, 0.2, 0.2, 0, 0, 0, 0.03),
            four_contact(),
            12.0,
            0.001,
        ),
        1.0,
    )
    mode: Segment = replace(ON, volts=sign * 3.0)
    log: History = replace(LOG, changes=(replace(A, drive=mode), B))
    x: Estimate = Estimate(
        State(0.176, 0.02 * sign), T + 45 * MS, T + 44 * MS, T + 69 * MS
    )
    with pytest.raises(ValueError):
        log.forecast(model, x, T + 68 * MS)
    future: Segment = replace(OFF, seconds=0.1)
    y: State = log.forecast(model, x, T + 70 * MS, (future,))
    expected: State = propagate(
        model,
        x.state,
        [replace(mode, seconds=0.011), replace(OFF, seconds=0.014), future],
    )
    assert y.s == pytest.approx(expected.s, abs=1e-9)
    assert y.v == pytest.approx(expected.v, abs=1e-9)
    # Revised estimates of earlier states are unavailable retroactively.
    revised: Estimate = replace(x, through_ns=T + 75 * MS, received_ns=T + 80 * MS)
    with pytest.raises(ValueError):
        log.forecast(model, revised, T + 70 * MS)
