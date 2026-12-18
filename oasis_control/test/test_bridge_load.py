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
@pytest.mark.parametrize("moving", [True, False])
def test_loaded_start(supervisor: bool, moving: bool) -> None:
    t = left_start(supervisor)
    assert isinstance(t.plan, LeftDock)
    for i in range(1, 40):
        v = -min(2.95, i * 0.08)
        t.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=-2.95,
            limited_voltage=-2.95,
            ramped_voltage=v,
            measured_voltage=-1.98 if i == 30 else v * 0.92,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        if i >= 26:
            t.currents(0.61, 0.31)
        if moving and i >= 32:
            t.rear = 148 + (i - 31) * 5
        requests = t.frame()
        if t.role.reason:
            assert all(r.voltage == 0 for r in requests)
            break
    assert t.plan.effective_since
    assert t.plan.feeders[topics.METERS[0]].peak == 0.61
    if moving:
        assert not t.role.reason and t.plan.progress >= 5
        assert t.plan.target == -2.45
    else:
        assert t.role.reason == "reverse_no_progress"
        assert 750_000_000 <= t.now - t.plan.effective_since < 750_000_000 + STEP


def test_trace_discontinuity() -> None:
    meter = Feeder()
    assert not meter.sample(1, 0.52)
    assert not meter.sample(100000001, 0.54)
    assert meter.report()["span_ms"] == 100
    assert meter.sample(100000001, 0.54) == "meter_discontinuity"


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
