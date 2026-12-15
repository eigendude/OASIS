################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Use two independent clocks and no ROS participants or output hardware."""

from __future__ import annotations

import json
from pathlib import Path
from test.test_clear import DRIVER
from test.test_clear import STEP
from test.test_clear import SUPERVISOR
from test.test_clear import Trial
from test.test_lap import Circuit

import pytest

from oasis_control.traction.control import Operation
from oasis_control.traction.reservation import Intent
from oasis_control.train import topics
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.flying import Flying
from oasis_control.train.grant import Grant
from oasis_control.train.grant import accept
from oasis_control.train.grant import issue_lap
from oasis_control.train.grant import purpose_matches
from oasis_control.train.initialization import Initialization
from oasis_control.train.record import Record
from oasis_control.train.reposition import MOTION


class Flight(Circuit):
    def __init__(self, supervisor: bool = False, single: bool = False) -> None:
        super().__init__(supervisor)
        self.plan: Flying = Flying("camera", single=single)
        self.role = Clearance(supervisor, DRIVER, SUPERVISOR, self.now, self.plan)
        self.shift: int | None = -20
        self.end: int | None = None

    def frame(self, omit: str = "") -> list[Request]:
        stamp: int = self.now + STEP
        if omit != MOTION:
            m: str = json.dumps(
                {
                    "stamp_ns": stamp,
                    "recording": True,
                    "fingerprint": stamp,
                    "rail_version": 1,
                    "exit_mm": -108,
                    "x": self.rear,
                    "mm": None if self.rear is None else self.rear * 0.4 - 120,
                    "front_x": self.front,
                    "front_mm": None if self.front is None else self.front * 0.4 - 120,
                    "flow_from_ns": self.now,
                    "flow_count": 10,
                    "flow_px": self.shift,
                    "return_x": self.end,
                    "return_mm": None if self.end is None else self.end * 0.4 - 120,
                }
            )
            self.role.observe(
                Record(MOTION, stamp, {"data": m}, stamp, publisher="camera"), stamp
            )
        return Trial.frame(self, omit)

    def cruise(self) -> None:
        requests: list[Request] = self.frame()
        assert not self.role.reason, self.role.reason
        assert self.plan.target == 2.55
        assert all(
            r.voltage == 2.55 for r in requests if r.operation == Operation.SET_VOLTAGE
        )

    def enter(self) -> None:
        # About 55 seconds, with interval lengths below the plateau limit
        for a, b in [
            (0.15, 0.09),
            (0.11, 0.10),
            (0.09, 0.18),
            (0.10, 0.15),
            (0.14, 0.10),
            (0.18, 0.09),
        ]:
            self.currents(a, b)
            for _ in range(108):
                self.cruise()
        for x in (550, 520, 490, 460, 430, 400, 380):
            self.front = x
            self.cruise()
        self.data[topics.CHECKERBOARD]["data"] = False
        self.cruise()
        assert self.plan.view.bridge
        self.front = None

    def cross(self) -> None:
        self.enter()
        for _ in range(8):
            self.cruise()
        self.end = 540
        self.cruise()
        assert not self.plan.verified
        for x in (520, 500):
            self.end = x
            self.cruise()
        assert self.plan.verified

    def depart(self) -> None:
        for x in range(480, 39, -20):
            self.end = x
            self.data[topics.CHECKERBOARD]["data"] = x <= 200
            self.cruise()
        self.end = None
        self.cruise()
        assert self.plan.view.away and not self.plan.route.stage


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize("single", [False, True])
def test_continuous(supervisor: bool, single: bool) -> None:
    t: Flight = Flight(supervisor, single)
    t.leave()
    for i in range(1, t.plan.required + 1):
        t.cross()
        assert t.plan.count == i
        if i < t.plan.required:
            t.depart()
    events = [e for e in t.plan.events if e["phase"] == "moving_return"]
    assert events[0]["interval_ns"] is None
    assert len(events) == (1 if single else 6)
    assert all(e["interval_ns"] > 50_000_000_000 for e in events[1:])
    t.end = 480
    assert all(not r.voltage for r in t.frame())
    assert t.plan.hold
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        duty_cycle=0,
        measured_voltage=0,
    )
    t.end = 450
    for _ in range(30):
        t.frame()
    assert t.plan.vote and not t.role.reason, t.role.reason
    t.plan.agreed = True
    t.plan.await_release = supervisor
    if supervisor:
        t.status.update(epoch="new", session="", stop_reason="release")
    t.frame()
    assert t.role.reason == t.plan.success


@pytest.mark.parametrize(
    "issue",
    [
        "unstable_crossing",
        "crossing_flow_lost",
        "rear_not_acquired",
        "manual_takeover",
        "possible_contact_loss",
        "camera_timeout",
    ],
)
def test_abort(issue: str) -> None:
    t: Flight = Flight()
    t.leave()
    t.enter()
    if issue == "unstable_crossing":
        t.data[topics.CHECKERBOARD]["data"] = True
    if issue == "crossing_flow_lost":
        t.shift = None
    if issue == "manual_takeover":
        t.buttons["a"] = True
    if issue == "possible_contact_loss":
        t.currents(0.11, 0.05)
    if issue == "camera_timeout":
        for _ in range(3):
            t.frame(MOTION)
    for _ in range(16):
        t.frame()
        if t.role.reason:
            break
    assert t.role.reason == issue
    assert t.plan.count == 0


def test_long_purpose(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    g: Grant = Grant(
        "12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered", True
    )
    path: Path = tmp_path / (g.epoch + ".active")
    with pytest.raises(ValueError):
        issue_lap(tmp_path, g, 20)
    issue_lap(tmp_path, g, 20, experiment="flying")
    assert accept(tmp_path, g.epoch, 30, True) == g
    assert purpose_matches(path, g.line, "flying")
    for wrong in ("lap", "reposition", "flyby", "dock_left"):
        assert not purpose_matches(path, g.line, wrong)


def test_running_gate_uses_live_input_deadline_only() -> None:
    gate: Initialization = Initialization(preapproved=True)
    gate.begin("s", 1, 1, "pad")
    gate.evidence(1, 0.0)
    for i in range(1, 6500):
        now: int = i * 100_000_000
        assert not gate.report(Intent("pad", False, True, now, now, now))
        assert not gate.evaluate(now, now, True)
        if gate.authorized_ns and not gate.running:
            gate.started(now, now)
    assert gate.running and gate.exclusive
    assert (
        gate.evaluate(now + 250_000_000, now + 250_000_000, True) == "operator_timeout"
    )


@pytest.mark.parametrize(
    "reason,expected",
    [
        ("manual_takeover", "operator"),
        ("operator_estop", "safety"),
        ("invalid_camera_sample", "technical"),
        ("session_timeout", "administrative"),
    ],
)
def test_interruption(reason: str, expected: str) -> None:
    from oasis_control.train.outcome import outcome

    assert outcome(reason, verified=True) == {
        "outcome": "failure",
        "failure_class": expected,
    }
    assert outcome("flying_complete", verified=False)["outcome"] == "failure"
    assert outcome("flying_complete", verified=True)["outcome"] == "success"


@pytest.mark.parametrize("supervisor", [True, False])
def test_single_reveal_does_not_commit_departure(supervisor: bool) -> None:
    t = Flight(supervisor, False)
    t.start()
    for x, clear in ((257, True), (233, False), (213, False), (190, True)):
        t.rear = x
        t.data[topics.CHECKERBOARD]["data"] = clear
        t.frame()
        t.frame(topics.CHECKERBOARD)
        assert not t.plan.departed and not t.plan.view.allow_exit
        assert not t.role.reason
    t.rear = 165
    t.frame()
    assert t.plan.departed and t.plan.view.allow_exit
    t.data[topics.CHECKERBOARD]["data"] = False
    t.frame()
    assert t.role.reason == "unverified_return"


@pytest.mark.parametrize("supervisor", [True, False])
def test_rolling_reveal_needs_two_board_samples(supervisor: bool) -> None:
    t = Flight(supervisor, False)
    t.leave()
    t.cross()
    for x in range(480, 199, -20):
        t.end = x
        t.data[topics.CHECKERBOARD]["data"] = x in (240, 200)
        t.cruise()
        assert not t.plan.clear
    t.end = 180
    t.cruise()
    assert t.plan.clear and t.plan.count == 1
    t.data[topics.CHECKERBOARD]["data"] = False
    t.frame()
    assert t.role.reason == "unstable_departure"
