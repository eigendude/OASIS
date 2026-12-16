################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay fresh reports through the two independent roles without ROS."""

from __future__ import annotations

import json
from test.test_clear import DRIVER
from test.test_clear import STEP
from test.test_clear import SUPERVISOR
from test.test_clear import Trial

import pytest

from oasis_control.traction.control import Operation as Op
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import topics
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.record import Record
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import MOTION
from oasis_control.train.reposition import REVERSE
from oasis_control.train.reposition import RoundTrip


class Trip(Trial):
    def __init__(self, supervisor: bool = False, count: int = 1) -> None:
        super().__init__(supervisor)
        self.plan: RoundTrip = RoundTrip(count, "camera")
        self.role = Clearance(supervisor, DRIVER, SUPERVISOR, self.now, self.plan)
        self.x: int = 400

    def frame(self, omit: str = "") -> list[Request]:
        stamp: int = self.now + STEP
        if omit != MOTION:
            payload: str = json.dumps(
                {
                    "stamp_ns": stamp,
                    "x": self.x,
                    "mm": self.x * 0.4 - 120,
                    "fingerprint": stamp,
                    "recording": True,
                }
            )
            self.role.observe(
                Record(MOTION, stamp, {"data": payload}, stamp, publisher="camera"),
                stamp,
            )
        return super().frame(omit)

    def launch(self) -> None:
        self.place()
        if not self.plan.batch:
            self.buttons["a"] = True
            self.status.update(phase="pressed")
            self.frame()
            self.buttons["a"] = False
        self.status.update(phase="confirmed")
        self.frame()
        self.frame()
        assert self.plan.phase == "forward", self.role.reason

    def drive(self) -> None:
        target: float = self.plan.target
        ramp: float = 0.05 if target > 0 else -0.05
        self.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=target,
            limited_voltage=target,
            ramped_voltage=ramp,
            duty_cycle=ramp * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        self.frame()
        assert self.plan.active, self.role.reason

    def brake(self) -> None:
        self.drive()
        self.x += -30 if self.plan.forward else 30
        self.data[topics.CHECKERBOARD]["data"] = self.plan.forward
        decisions: list[Request] = self.frame()
        assert decisions[-1] == (
            Request(Op.PERMIT, "boot")
            if self.role.supervising
            else Request(Op.SET_VOLTAGE, "token", 0.0)
        )
        self.status.update(
            requested_voltage=0.0,
            limited_voltage=0.0,
            ramped_voltage=0.0,
            duty_cycle=0.0,
        )

    def agree(self) -> None:
        for _ in range(30):
            decisions: list[Request] = self.frame()
            assert decisions and all(not q.voltage for q in decisions)
        assert self.plan.vote and self.plan.hold and not self.role.reason
        self.plan.agreed = True
        self.frame()


@pytest.mark.parametrize("count", [0, 1, 5])
def test_repeat_only_after_both_stops(count: int) -> None:
    rig: Trip = Trip(count=count)
    rig.launch()
    for _ in range(max(count, 1)):
        assert rig.plan.target == FORWARD and rig.role.session == "token"
        rig.brake()
        rig.agree()
        assert rig.plan.target == REVERSE and rig.role.session == "token"
        rig.brake()
        rig.agree()
    assert rig.role.reason == "repositioned"
    assert rig.frame() == []


@pytest.mark.parametrize("reverse", [False, True])
def test_independent_motion_deadline(reverse: bool) -> None:
    rig: Trip = Trip(True)
    rig.launch()
    if reverse:
        rig.brake()
        rig.agree()
    rig.drive()
    for _ in range(61):
        rig.frame()
    assert rig.role.reason == ("reverse_timeout" if reverse else "forward_timeout")
    assert not rig.frame()


@pytest.mark.parametrize(
    "fault",
    [
        "rolling",
        "voltage",
        "bounce",
        "estop",
        "takeover",
        "ownership",
        "stale",
        "camera",
        "wrong_way",
        "fault",
        "no_vote",
    ],
)
def test_no_reverse_on_uncertain_rest(fault: str) -> None:
    rig: Trip = Trip()
    rig.launch()
    rig.brake()
    if fault == "voltage":
        rig.status.update(measured_voltage=0.5)
    if fault == "bounce":
        rig.data[topics.CHECKERBOARD]["data"] = False
    if fault == "estop":
        rig.status.update(estop=True)
    if fault == "takeover":
        rig.buttons["x"] = True
    if fault == "ownership":
        rig.status.update(session="")
    if fault == "wrong_way":
        rig.x += 20
    if fault == "fault":
        rig.status.update(driver_fault=True)
    for i in range(62):
        if fault == "rolling" and i % 4 == 0:
            rig.x -= 2
        commands: list[Request] = rig.frame(
            {"stale": topics.METERS[0], "camera": MOTION}.get(fault, "")
        )
        assert all(not r.voltage for r in commands)
    if fault == "camera":
        assert not rig.role.reason and rig.plan.view.waiting and rig.plan.forward
        assert not rig.plan.vote
        rig.agree()
        assert not rig.plan.forward
        return
    assert rig.role.reason and rig.plan.forward
    assert rig.frame() == []


def test_reject_frozen_camera_and_held_confirmation() -> None:
    rig: Trip = Trip()
    rig.launch()
    stamp: int = rig.now
    rig.role.observe(
        Record(MOTION, stamp, {"data": "{}"}, stamp, publisher="camera"), stamp
    )
    assert rig.role.reason == "invalid_camera_sample"
    rig = Trip()
    rig.place()
    rig.buttons["a"] = True
    rig.frame()
    assert rig.role.reason == "manual_takeover"
    with pytest.raises(ValueError):
        RoundTrip(6, "camera")


@pytest.mark.parametrize(
    "arrival,dispatch,reason",
    [
        (190, 270, ""),
        (260, 270, ""),
        (195, 320, ""),
    ],
)
def test_camera_queued_at_dispatch(arrival: int, dispatch: int, reason: str) -> None:
    rig: Trip = Trip()
    rig.launch()
    stamp: int = rig.plan.view.stamp
    # Source advanced by 67 ms. Test callback age and actual delivery
    # independently, without issuing a renewal in the interim
    data: str = json.dumps(
        {
            "stamp_ns": stamp + 67_000_000,
            "x": 400,
            "mm": 40,
            "fingerprint": 19,
            "recording": True,
        }
    )
    rec: Record = Record(
        MOTION,
        stamp + dispatch * 10**6,
        {"data": data},
        stamp + 170_000_000,
        stamp + arrival * 10**6,
        "camera",
    )
    assert rig.plan.view.update(rec, rec.received_ns, True) == reason
    assert rig.plan.expired(stamp + 317_000_000) == "camera_timeout"


@pytest.mark.parametrize("supervisor", [False, True])
def test_return_edge_keeps_zero_until_stable(supervisor: bool) -> None:
    rig: Trip = Trip(supervisor, 2)
    rig.launch()
    rig.brake()
    rig.agree()
    rig.brake()
    # Reproduce a return stop followed by one clear report during
    # electrical settling. Many other callbacks observe the same report.
    rig.status.update(measured_voltage=-1.0, placement_stable=False)
    rig.data[topics.CHECKERBOARD]["data"] = True
    decisions: list[Request] = rig.frame()
    assert rig.plan.clear_stamp == rig.now
    assert not rig.role.reason and rig.plan.hold and not rig.plan.vote
    assert decisions and all(not q.voltage for q in decisions)
    rig.data[topics.CHECKERBOARD]["data"] = False
    rig.status.update(measured_voltage=0.0)
    rig.frame()
    assert rig.plan.rest and not rig.plan.vote
    rig.status.update(placement_stable=True)
    rig.agree()
    assert rig.plan.trial == 2 and rig.plan.target == FORWARD


@pytest.mark.parametrize("fault", ["second", "late", "powered", "placement", "held"])
def test_uncertain_return_ends_batch(fault: str) -> None:
    rig: Trip = Trip(count=2)
    rig.launch()
    rig.brake()
    rig.agree()
    rig.brake()
    if fault == "powered":
        rig.status.update(requested_voltage=REVERSE, limited_voltage=REVERSE)
    elif fault == "late":
        rig.frame()
    else:
        rig.status.update(measured_voltage=-1.0)
    rig.data[topics.CHECKERBOARD]["data"] = True
    rig.frame()
    if fault == "placement":
        rig.data[topics.CHECKERBOARD]["data"] = False
        rig.status.update(measured_voltage=0.0, placement_stable=False)
    for _ in range(35):
        assert all(
            not q.voltage
            for q in rig.frame(topics.CHECKERBOARD if fault == "held" else "")
        )
    assert rig.role.reason and rig.plan.trial == 1 and not rig.plan.vote
    assert not rig.frame()


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize("meter", list(topics.METERS))
@pytest.mark.parametrize("reverse", [False, True])
def test_no_progress_under_load(supervisor: bool, meter: str, reverse: bool) -> None:
    rig: Trip = Trip(supervisor, 5)
    rig.launch()
    if reverse:
        rig.brake()
        rig.agree()
    rig.drive()
    for current in (0.468, 0.490, 0.510):
        rig.data[meter]["current"] = current
        rig.frame()
        assert not rig.role.reason
    rig.x += 2 if reverse else -2
    rig.data[meter]["current"] = 0.525
    assert rig.frame() == [
        Request(Op.WITHDRAW, "boot") if supervisor else Request(Op.CANCEL, "token")
    ]
    assert rig.role.reason == "high_load_no_progress:" + meter
    rig.data[meter]["current"] = 0.0
    assert rig.frame() == []
    assert rig.plan.trial == 1


def test_load_progress_and_interrupted_evidence() -> None:
    rig: Trip = Trip()
    rig.launch()
    rig.drive()
    meter: str = topics.METERS[0]
    rig.data[meter]["current"] = 0.49
    for _ in range(6):
        rig.x -= 5
        rig.frame()
    rig.data[meter]["current"] = 0.44
    rig.frame()
    rig.data[meter]["current"] = 0.49
    for _ in range(3):
        rig.frame()
    rig.frame(omit=meter)
    for _ in range(3):
        rig.frame()
    assert not rig.role.reason
    rig.frame()
    assert rig.role.reason == "high_load_no_progress:" + meter


def test_load_resets_at_stop_and_reversal() -> None:
    rig: Trip = Trip()
    rig.launch()
    rig.data[topics.METERS[1]]["current"] = 0.31
    rig.brake()
    rig.agree()
    rig.drive()
    rig.frame()
    rig.frame()
    assert not rig.role.reason
    rig.frame()
    assert rig.role.reason == "high_load_no_progress:" + topics.METERS[1]


def test_bridge_limits_are_fixed() -> None:
    assert FORWARD == 2.2
    assert REVERSE == -2.95
    rig: Trip = Trip()
    rig.launch()
    rig.drive()
    rig.status.update(requested_voltage=2.6, limited_voltage=2.6)
    rig.frame()
    assert rig.role.reason == "outside_leg_limits"


def test_unexplained_zero_still_ends_batch() -> None:
    rig: Trip = Trip(True, 5)
    rig.launch()
    rig.drive()
    rig.status.update(
        requested_voltage=0.0, limited_voltage=0.0, ramped_voltage=0.0, duty_cycle=0.0
    )
    assert rig.frame() == [Request(Op.WITHDRAW, "boot")]
    assert rig.role.reason == "unexpected_zero"
    assert not rig.frame()


@pytest.mark.parametrize(
    "source,receipt,wall,valid",
    [
        (170_063, 170_000, 170_400, True),
        (171_000, 170_000, 171_000, True),
        (171_001, 170_000, 172_000, False),
        (170_063, 170_000, 170_010, False),
        (250_020, 250_000, 250_500, True),
        (170_000, 170_000, 317_000, False),
        (67_010, 66_999, 67_050, False),
    ],
)
def test_remote_motion_publication_clock(
    source: int, receipt: int, wall: int, valid: bool
) -> None:
    rig: Trip = Trip()
    rig.launch()
    previous: int = rig.plan.view.stamp
    frame: int = previous + 67_000_000
    data: str = json.dumps(
        {"stamp_ns": frame, "x": 400, "mm": 40, "fingerprint": 19, "recording": True}
    )
    rec: Record = Record(
        MOTION,
        previous + wall * 1000,
        {"data": data},
        previous + source * 1000,
        previous + receipt * 1000,
        "camera",
    )
    result: str = rig.plan.view.update(rec, rec.received_ns, True)
    if wall == 317_000:
        assert result == "" and rig.plan.view.stamp == previous
        return
    assert result == ("" if valid else "invalid_camera_stream")
    if valid:
        assert rig.plan.view.until == frame + 250_000_000
    else:
        assert rig.plan.view.stamp == previous
