################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bridge RMS transients, sustained load and narrow grant binding."""

from __future__ import annotations

from test.test_clear import STEP
from test.test_lap import left_start

import pytest

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import topics
from oasis_control.train.bridge_load import Feeder
from oasis_control.train.bridge_load import profile
from oasis_control.train.grant import _purpose
from oasis_control.train.lap import LeftDock


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("channel", [0, 1])
@pytest.mark.parametrize("case", ["peak", "moving", "stalled", "sustained"])
def test_independent_limits(supervisor: bool, channel: int, case: str) -> None:
    t = left_start(supervisor)
    assert isinstance(t.plan, LeftDock)
    for i in range(1, 35):
        v = -i * 0.08
        t.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=-2.95,
            limited_voltage=-2.95,
            ramped_voltage=v,
            measured_voltage=0.92 * v,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        if i >= 30:
            current = [0.30, 0.15]
            current[channel] = (
                (0.55, 0.21)[channel] if case == "peak" else (0.53, 0.19)[channel]
            )
            if case in ("moving", "sustained"):
                t.rear = 148 + (i - 30) * 4
            if case == "moving" and i >= 33:
                current = [0.38, 0.15]
            t.currents(*current)
        requests = t.frame()
        if t.role.reason:
            assert all(r.voltage == 0 for r in requests)
            break
    if case == "moving":
        assert not t.role.reason and t.plan.progress >= 3
        return
    topic = topics.METERS[channel]
    assert t.role.reason == "lap_load_limit:" + topic
    summary = t.plan.feeders[topic].report()
    assert (
        summary["trip"]
        == {
            "peak": "peak",
            "stalled": "high_load_no_progress",
            "sustained": "sustained_load",
        }[case]
    )
    assert (
        summary["high_ms"]
        == {"peak": 0, "stalled": 2, "sustained": 3}[case] * STEP / 1e6
    )


def test_span_and_bad_stamp() -> None:
    meter = Feeder(topics.METERS[0])
    assert not meter.sample(1, 0.455, True, 0)
    assert not meter.sample(150000001, 0.455, True, 4)
    assert meter.sample(300000001, 0.455, True, 8)
    assert meter.trip == "sustained_load"
    meter = Feeder(topics.METERS[1])
    assert not meter.sample(1, 0.18, True, 0)
    assert meter.sample(1, 0.18, True, 0)
    assert meter.trip == "meter_discontinuity"


def test_bridge_limits_bound_to_local_grants() -> None:
    clear = "reposition e live driver sup cam clear"
    covered = clear.replace("clear", "covered")
    for mode, entry in (
        ("dock_left", clear),
        ("lap", clear),
        ("covered_step", covered),
    ):
        assert profile() in _purpose(entry, mode)
    for mode in ("lap", "flying", "wall_return"):
        assert profile() not in _purpose(covered, mode)
