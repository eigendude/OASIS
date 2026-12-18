################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Test an explicitly authorized covered correction."""

from __future__ import annotations

from test.test_clear import DRIVER
from test.test_clear import SUPERVISOR
from test.test_flying import Flight

import pytest

from oasis_control.train.clear import Clearance
from oasis_control.train.recovery import Pickup
from oasis_control.train.step import CoveredStep


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize(
    "issue", ["placed_stop", "manual_takeover", "edge_lost", "forward_no_progress"]
)
def test_step(supervisor: bool, issue: str) -> None:
    t = Flight(supervisor)
    step = CoveredStep("camera")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, step)
    t.plan = step  # type: ignore[assignment]
    t.extra = {"side_x": 335, "side_mm": 13.0, "side_score": 0.96, "side_dy": 0}
    t.start()
    if issue == "manual_takeover":
        t.buttons["a"] = True
    if issue == "edge_lost":
        t.extra["side_score"] = 0.12
    for i in range(1, 32):
        if issue == "placed_stop":
            t.extra.update(side_x=335 - i * 20, side_mm=13.0 - 8 * i)
            if i == 6:
                t.end = 548
        t.frame()
        if t.role.reason or step.hold:
            break
    if issue == "placed_stop":
        assert step.hold and step.target == 0 and step.phase == "placed_stop"
    else:
        assert t.role.reason == issue


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize(
    "case",
    [
        "unsupported",
        "stall",
        "progress",
        "offset",
        "occluded",
        "corner",
        "outside",
        "unverified",
    ],
)
def test_covered_breakaway(supervisor: bool, case: str) -> None:
    from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT

    t = Flight(supervisor)
    step = CoveredStep("camera")
    pickup = Pickup(("01",))
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, step, pickup=pickup)
    t.plan = step  # type: ignore[assignment]
    t.front = 399 if case == "offset" else 361
    t.rear = None
    t.extra = {
        "side_x": 408,
        "side_mm": 40.93,
        "side_score": 0.86,
        "side_dy": 3,
        "front_supported": case != "unsupported",
    }
    if case in ("corner", "outside"):
        t.front = 354
        t.extra.update(
            side_x=400 if case == "corner" else 396, side_mm=37.89, side_dy=1
        )
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if case in ("unsupported", "offset", "outside"):
        assert t.role.reason == "initial_position_outside_view" and not step.began
        return
    assert step.target == 2.95
    if case == "unverified":
        t.currents(0.15, 0.06)
    else:
        t.currents(0.17, 0.09)
    for i in range(1, 39):
        v = min(2.95, i * 0.08)
        t.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=2.95,
            limited_voltage=2.95,
            ramped_voltage=v,
            measured_voltage=max(0, v - 0.18),
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        t.frame()
        if case == "unverified" and t.role.reason:
            assert t.role.reason == "load_unverified"
            return
    assert not t.role.reason and pickup.verified
    if case == "stall":
        for _ in range(4):
            t.frame()
        assert t.role.reason == "forward_no_progress"
        return
    t.extra.update(
        side_x=391 if case == "corner" else 399,
        side_mm=34.4 if case == "corner" else 37.5,
    )
    t.frame()
    assert not t.role.reason and step.target == 2.2
    t.status.update(requested_voltage=2.2, limited_voltage=2.2)
    for x in range(385, 263, -20):
        t.extra.update(side_x=x, side_mm=40 - (405 - x) * 0.39)
        if x == 265:
            t.end = 598
            t.extra["return_lower"] = case in ("progress", "corner")
        t.frame()
    assert step.tapered and not step._allowed(2.95)
    assert not t.role.reason and step.hold == (case in ("progress", "corner"))

    if step.hold:
        t.status.update(
            requested_voltage=0,
            limited_voltage=0,
            ramped_voltage=0,
            measured_voltage=0,
            duty_cycle=0,
        )
        t.currents(0.12, 0.05)
        t.frame()
        assert not pickup.verified and not pickup.loss
        assert not t.role.reason and step.hold


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("front", [284, 325, None])
def test_lip_requires_both_landmarks(supervisor: bool, front: int | None) -> None:
    t = Flight(supervisor)
    step = CoveredStep("camera")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, step)
    t.plan = step  # type: ignore[assignment]
    t.front, t.rear = front, None
    t.extra = {"side_x": 321, "side_mm": 7.48, "side_score": 0.88, "side_dy": 11}
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if front != 284:
        assert t.role.reason == "initial_position_outside_view" and not step.began
        return
    assert step.target == 2.95 and not t.role.reason
    t.extra["side_dy"] = 22
    t.frame()
    assert t.role.reason == "edge_lost"
