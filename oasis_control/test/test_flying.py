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
from typing import Any

import pytest

from oasis_control.traction.control import Operation
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.traction.reservation import Intent
from oasis_control.train import topics
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.cruise import open_segment
from oasis_control.train.flying import CrossingView
from oasis_control.train.flying import Flying
from oasis_control.train.flying import forecast
from oasis_control.train.grant import Grant
from oasis_control.train.grant import accept
from oasis_control.train.grant import issue_lap
from oasis_control.train.grant import mission_matches
from oasis_control.train.grant import purpose_matches
from oasis_control.train.grant import release_position
from oasis_control.train.initialization import Initialization
from oasis_control.train.lap_score import Exposure
from oasis_control.train.lap_score import Streak
from oasis_control.train.lap_score import witnessed_edge
from oasis_control.train.mission import StationMission
from oasis_control.train.pace import Pace
from oasis_control.train.pace import dispatch
from oasis_control.train.record import Record
from oasis_control.train.recovery import Pickup
from oasis_control.train.reposition import MOTION


class Flight(Circuit):
    def __init__(self, supervisor: bool = False, single: bool = False) -> None:
        super().__init__(supervisor)
        self.plan: Flying = Flying("camera", single=single)
        self.role = Clearance(supervisor, DRIVER, SUPERVISOR, self.now, self.plan)
        self.shift: int | None = -20
        self.end: int | None = None

    extra: dict[str, object] = {}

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
                    **self.extra,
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

    def enter(self, edge_x: int = 380) -> None:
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
        for x in (550, 520, 490, 460, 430, 410):
            self.front = x
            self.cruise()
        self.front = edge_x
        self.data[topics.CHECKERBOARD]["data"] = False
        self.cruise()
        if edge_x <= 380:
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
@pytest.mark.parametrize("offline", [False, True])
def test_continuous(supervisor: bool, single: bool, offline: bool) -> None:
    class WirelessFlight(Flight):
        def frame(self, omit: str = "") -> list[Request]:
            return super().frame(topics.INPUT if offline else omit)

    t: Flight = WirelessFlight(supervisor, single)
    if offline:
        t.role = Clearance(
            supervisor, DRIVER, SUPERVISOR, t.now, t.plan, optional_pad=True
        )
        t.status["operator_address"] = ""
    t.leave()
    for i in range(1, t.plan.required + 1):
        t.cross()
        assert t.plan.count == i
        if i < t.plan.required:
            t.depart()
    events = [e for e in t.plan.events if e["phase"] == "moving_return"]
    assert events[0]["interval_ns"] is None
    if offline:
        assert topics.INPUT not in t.role.inputs.deadlines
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


@pytest.mark.parametrize("supervisor", [False, True])
def test_cruise_gap(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.leave()
    t.status.update(
        ramped_voltage=2.55,
        duty_cycle=2.55 * MOTOR_DUTY_CYCLE_PER_VOLT,
        measured_voltage=2.32,
    )
    for i in range(28):
        t.currents(0.165 - i * 0.001, 0.085 + i * 0.001)
        t.cruise()
    for i in range(3):
        t.currents(0.137 - i * 0.001, 0.113 + i * 0.001)
        t.frame(MOTION)
    assert t.plan.vision_lost and not t.role.reason
    assert t.plan.view.stamp < t.now - 250_000_000
    t.cruise()
    assert not t.plan.vision_lost
    assert [e["phase"] for e in t.plan.events][-2:] == [
        "vision_unavailable",
        "vision_restored",
    ]
    for i in range(24):
        t.currents(0.132 - i * 0.001, 0.118 + i * 0.001)
        t.frame(MOTION)
        if t.role.reason:
            break
    assert t.role.reason == "vision_recovery_timeout"


@pytest.mark.parametrize("supervisor", [False, True])
def test_constant_load_cannot_cover_gap(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.leave()
    t.status.update(
        ramped_voltage=2.55,
        duty_cycle=2.55 * MOTOR_DUTY_CYCLE_PER_VOLT,
        measured_voltage=2.32,
    )
    t.currents(0.17, 0.105)
    for _ in range(34):
        t.cruise()
    for _ in range(4):
        t.frame(MOTION)
    assert t.role.reason == "vision_progress_unverified"


@pytest.mark.parametrize("supervisor", [False, True])
def test_absent_edge_breaks_score_only(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.leave()
    t.cross()
    t.depart()
    for a, b in [
        (0.15, 0.09),
        (0.11, 0.1),
        (0.09, 0.18),
        (0.1, 0.15),
        (0.14, 0.10),
        (0.18, 0.09),
    ]:
        t.currents(a, b)
        for _ in range(55):
            t.cruise()
    for x in (550, 520, 490, 460, 430, 400, 380, 350, 320):
        t.front = x
        t.cruise()
    t.front = None
    for _ in range(6):
        t.cruise()
    for x in (540, 520, 500):
        t.end = x
        t.cruise()
    assert t.plan.verified and not t.plan.count
    assert t.plan.events[-1]["phase"] == "unknown_crossing"
    t.depart()
    t.cross()
    assert t.plan.count == 1
    assert t.plan.events[-1]["interval_ns"] is None


def test_original_exposures() -> None:
    frames = [
        Exposure(t * 70_000_000, i == 0, 425 - i * 15)
        for i, t in enumerate(range(1, 5))
    ]
    assert witnessed_edge(reversed(frames)) == 140_000_000
    assert witnessed_edge(frames[1:]) is None
    assert witnessed_edge([Exposure(1, False, 440), *frames]) is None
    assert witnessed_edge(frames + [frames[0]]) is None
    assert (
        witnessed_edge([Exposure(q.stamp_ns, q.visible, 400) for q in frames]) is None
    )
    score = Streak()
    intervals = [score.append(n) for n in [1, 3, None, 8, 9, 10, 11, 12]]
    assert intervals == [None, 2, None, None, 1, 1, 1, 1] and score.count == 5


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize(
    "fault", ["b", "trigger", "overload", "no_pair", "stale_frame"]
)
def test_cruise_gap_protections(supervisor: bool, fault: str) -> None:
    t = Flight(supervisor)
    t.leave()
    t.status.update(
        ramped_voltage=2.55,
        duty_cycle=2.55 * MOTOR_DUTY_CYCLE_PER_VOLT,
        measured_voltage=2.32,
    )
    for i in range(28):
        t.currents(0.165 - i * 0.001, 0.085 + i * 0.001)
        t.cruise()
    for i in range(3):
        t.currents(0.137 - i * 0.001, 0.113 + i * 0.001)
        t.frame(MOTION)
    assert t.plan.vision_lost and not t.role.reason
    if fault == "b":
        t.buttons["b"] = True
    elif fault == "trigger":
        t.data[topics.INPUT]["analog_buttons"][0]["magnitude"] = 0.3
    elif fault == "overload":
        t.data[topics.METERS[0]]["overcurrent"] = True
    elif fault == "no_pair":
        t.role.tick(t.now + 250_000_000)
        assert t.role.reason.startswith("stale:")
        return
    else:
        stamp = t.plan.view.stamp + 1
        m = {
            "stamp_ns": stamp,
            "fingerprint": stamp,
            "recording": True,
            "front_x": 523,
            "front_mm": 65,
            "rail_version": 1,
        }
        t.role.observe(
            Record(MOTION, t.now, {"data": json.dumps(m)}, t.now, publisher="camera"),
            t.now,
        )
        assert t.plan.view.away and t.plan.vision_lost and t.plan.view.until < t.now
        assert not t.plan.view.approach and not t.role.reason
        return
    t.frame(MOTION)
    assert t.role.reason.startswith(
        {
            "b": "operator_estop",
            "trigger": "manual_takeover",
            "overload": "invalid_meter",
        }[fault]
    )


@pytest.mark.parametrize("supervisor", [False, True])
def test_dark_empty_board_requires_distinct_reports(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.leave()
    t.status.update(
        ramped_voltage=2.55,
        duty_cycle=2.55 * MOTOR_DUTY_CYCLE_PER_VOLT,
        measured_voltage=2.32,
    )
    for _ in range(20):
        t.cruise()
    assert t.plan.route.stage == 1
    t.data[topics.CHECKERBOARD]["data"] = False
    t.cruise()
    assert not t.plan.count and t.plan.unconfirmed_board
    t.data[topics.CHECKERBOARD]["data"] = True
    t.cruise()
    assert not t.plan.unconfirmed_board
    t.data[topics.CHECKERBOARD]["data"] = False
    t.cruise()
    t.frame()
    assert t.role.reason == "unverified_return"


@pytest.mark.parametrize("supervisor", [True, False])
def test_one_disputed_report_marks_unknown(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.leave()
    t.enter()
    t.data[topics.CHECKERBOARD]["data"] = True
    t.cruise()
    t.data[topics.CHECKERBOARD]["data"] = False
    for _ in range(7):
        t.cruise()
    for x in (540, 520, 500):
        t.end = x
        t.cruise()
    assert t.plan.verified and not t.plan.count
    t.depart()
    t.cross()
    assert t.plan.count == 1


def test_last_front_sample_can_transfer_to_measured_flow() -> None:
    a = [Exposure(i * 70_000_000, i == 1, 410 - i * 20) for i in range(1, 4)]
    for n, dx, count in [(0, -18, 10), (210000000, 0, 10), (210000000, -18, 4)]:
        assert (
            witnessed_edge([*a, Exposure(280000000, False, None, n, dx, count)]) is None
        )
    assert (
        witnessed_edge([*a, Exposure(280000000, False, None, 210000000, -18, 10)])
        == 140000000
    )


@pytest.mark.parametrize("supervisor", [False, True])
def test_dispute_before_transfer(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.leave()
    t.enter(398)
    t.front = 385
    t.data[topics.CHECKERBOARD]["data"] = True
    t.cruise()
    assert t.plan.disputed and t.plan.unknown and not t.plan.view.bridge
    t.data[topics.CHECKERBOARD]["data"] = False
    t.front = 371
    t.cruise()
    assert not t.plan.disputed and t.plan.view.bridge
    t.front = None
    for _ in range(8):
        t.cruise()
    for x in (540, 520, 500):
        t.end = x
        t.cruise()
    assert t.plan.verified and not t.plan.count
    assert "unknown_crossing" in [e["phase"] for e in t.plan.events]
    t.depart()


@pytest.mark.parametrize("advance", [True, False])
def test_disputed_corner_requires_motion_and_renewed_occlusion(advance: bool) -> None:
    t = Flight()
    t.leave()
    t.enter(398)
    t.front = 385 if advance else 398
    t.data[topics.CHECKERBOARD]["data"] = True
    t.frame()
    if advance:
        assert not t.role.reason
        t.front = 371
        t.frame()
    assert t.role.reason == "unstable_crossing" and t.plan.count == 0


def test_grant_pins_park_instruction(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    g = Grant("12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered", True)
    path = tmp_path / (g.epoch + ".active")
    with pytest.raises(ValueError):
        issue_lap(tmp_path, g, 20, experiment="flying", park_after=7)
    issue_lap(tmp_path, g, 20, experiment="flying", park_after=2)
    assert accept(tmp_path, g.epoch, 30, True) == g
    assert mission_matches(path, g.line, 2)
    assert not any(mission_matches(path, g.line, n) for n in (0, 1, 6))
    assert not mission_matches(path, g.line + " ", 2)
    path.with_suffix(".mission").unlink()
    assert not mission_matches(path, g.line, 2)


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize("laps", [1, 2])
def test_park_mission(supervisor: bool, laps: int) -> None:
    t = Flight(supervisor)
    t.plan = Flying("camera", park_after=laps)
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.leave()
    if laps == 2:
        t.cross()
        t.depart()
    for a, b in [(0.15, 0.09), (0.11, 0.10), (0.1, 0.15), (0.14, 0.10), (0.18, 0.09)]:
        t.currents(a, b)
        for _ in range(108):
            t.cruise()
    for x in (550, 520, 490, 460, 430, 410):
        t.front = x
        t.cruise()
    t.front = 380
    t.data[topics.CHECKERBOARD]["data"] = False
    t.frame()
    assert t.plan.target == 2.2 and t.plan.count == laps - 1
    t.front = None
    t.status.update(
        requested_voltage=2.2,
        limited_voltage=2.2,
        ramped_voltage=2.2,
        duty_cycle=2.2 * MOTOR_DUTY_CYCLE_PER_VOLT,
        measured_voltage=2.0,
    )
    for _ in range(8):
        t.frame()
    for rear in (540, 515, 490, 465):
        t.end = rear
        t.frame()
        if t.plan.hold:
            break
    assert not t.role.reason and t.plan.count == laps
    assert t.plan.target == 0 and t.plan.hold
    assert t.plan.events[-1]["speed_px_s"] > 0
    assert t.plan.events[-1]["prediction"]["rest_x"] < rear
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        duty_cycle=0,
        measured_voltage=0,
    )
    for rear in (445, 420):
        t.end = rear
        t.frame()
    for _ in range(30):
        t.frame()
    assert t.plan.vote and not t.role.reason, t.role.reason
    t.plan.agreed = True
    t.plan.await_release = supervisor
    if supervisor:
        t.status.update(epoch="new", session="", stop_reason="release")
    t.frame()
    assert t.role.reason == t.plan.success


@pytest.mark.parametrize("supervisor", [False, True])
def test_handoff_uses_the_actual_parked_end(supervisor: bool) -> None:
    # The second role pair has no session history or prior target. Give it
    # fresh frames of several valid rest poses including the two end points.
    for parked in (385, 420, 480):
        t = Flight(supervisor)
        t.rear = parked
        t.plan = Flying("camera", park_after=2)
        t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
        t.start()
        assert t.plan.events[0]["x"] == parked
        assert t.plan.origin == pytest.approx(parked * 0.4 - 120)
        assert t.plan.departure is not None
        assert t.plan.departure.distance_mm == pytest.approx(t.plan.origin + 108)
        assert t.plan.count == 0 and t.plan.target == 2.2
        for x in range(parked - 30, 40, -30):
            t.rear = x
            t.data[topics.CHECKERBOARD]["data"] = x <= 180
            t.frame()
        t.rear = None
        t.frame()
        assert not t.role.reason and t.plan.view.away
        assert t.plan.target == 2.55
        t.status.update(requested_voltage=2.55, limited_voltage=2.55)
        t.cross()
        assert t.plan.count == 1 and t.plan.target == 2.55
        t.depart()
        assert not t.role.reason


def test_forecast_counts_each_delay_once() -> None:
    # Frame selection may use half a sampling interval. Travel may not.
    result = forecast(514, 240.0, 0.118)
    assert result["decision_x"] == pytest.approx(485.68)
    assert result["command_x"] == pytest.approx(484.48)
    assert result["zero_x"] == pytest.approx(477.28)
    assert result["rest_x"] == pytest.approx(473.88)
    fast = forecast(459, 420.0, 0.129)
    assert fast["decision_x"] == pytest.approx(404.82)
    assert fast["post_zero_px"] == 49.5
    assert fast["rest_x"] == pytest.approx(340.62)


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize(
    "case", ["resume", "idle", "blind", "override", "stall", "repeat"]
)
def test_recovery_from_unchanged_pose(supervisor: bool, case: str) -> None:
    t = Flight(supervisor)
    t.rear = 406
    plan = StationMission("camera", park_after=2)
    pickup = Pickup(("01",))
    t.plan = plan
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, plan, pickup=pickup)
    t.currents(0.1, 0.08)
    t.start()
    assert pickup.verified
    t.currents(0.118, 0.050)
    t.frame()
    commands = t.frame()
    assert plan.hold and plan.correcting and not t.role.reason
    assert all(cmd.voltage == 0 for cmd in commands)
    assert supervisor or any(cmd.operation == Operation.SET_VOLTAGE for cmd in commands)

    def power(target: float, v: float) -> None:
        t.status.update(
            requested_voltage=target,
            limited_voltage=target,
            ramped_voltage=v,
            measured_voltage=v * 0.92,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )

    power(0, 0)
    for _ in range(30):
        t.frame()
        assert plan.target == 0
    assert plan.vote and not plan.final_vote and not t.role.reason
    if case == "override":
        t.buttons["a"] = True
        t.frame()
        assert t.role.reason == "manual_takeover"
        return
    plan.agreed = True
    t.frame()
    assert not t.role.reason and plan.target == -2.95 and not plan.vote
    if case == "blind":
        for _ in range(4):
            t.frame(MOTION)
        assert t.role.reason == "camera_timeout"
        return
    t.currents(0.118, 0.050) if case == "idle" else t.currents(0.2, 0.09)
    for i in range(1, 47):
        v = max(-2.95, -i * 0.08)
        power(-2.95, v)
        if case in ("resume", "repeat") and i >= 25:
            t.rear = 406 + 10 * (i - 24)
        t.frame()
        if t.role.reason or plan.hold:
            break
    if case == "idle":
        assert t.role.reason == "pickup_loss" and pickup.loss
        assert plan.needs_nudge(t.now, bool(pickup.verified))
        return
    if case == "stall":
        assert t.role.reason == "reverse_no_progress"
        return
    assert plan.target == 0 and t.rear == 436
    power(0, 0)
    for _ in range(31):
        t.frame()
    assert not t.role.reason and plan.vote and plan.target == 0
    plan.agreed = True
    t.frame()
    assert plan.origin == pytest.approx(54.4)
    assert plan.target == 2.2 and not plan.correcting and plan.count == 0
    if case == "repeat":
        for i in range(1, 24):
            power(2.2, 0.08 * i)
            t.frame()
        t.currents(0.118, 0.05)
        t.frame()
        t.frame()
        assert t.role.reason == "pickup_loss" and pickup.loss


def test_pace_identity_and_feedback(tmp_path: Path) -> None:
    (tmp_path / "motor-01").mkdir()
    profile = {
        "motor": "01",
        "consist": "rebuilt reference boxcar",
        "version": 1,
        "slow_milli_lpm": 1090,
        "fast_milli_lpm": 1190,
        "low_mv": 2430,
        "high_mv": 2550,
    }
    (tmp_path / "motor-01" / "profile.json").write_text(json.dumps(profile))
    model = dispatch("01", 1.14, None, tmp_path)
    assert model.initial == 2490
    assert model.update(2490, 60_000_000_000) == 2535
    assert model.update(2490, 42_000_000_000) == 2445
    assert model.update(2545, 60_000_000_000) == 2550
    assert Pace.parse(model.wire) == model
    with pytest.raises(ValueError):
        dispatch("01", 1.3, None, tmp_path)
    assert dispatch("01", None, 2.65, tmp_path).initial == 2650
    with pytest.raises(ValueError):
        dispatch("01", None, 2.851, tmp_path)
    (tmp_path / "motor-02").mkdir()
    (tmp_path / "motor-02" / "profile.json").write_text(json.dumps(profile))
    with pytest.raises(ValueError):
        dispatch("02", 1.14, None, tmp_path)
    tmp_path.chmod(0o700)
    g = Grant("12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered", True)
    path = tmp_path / (g.epoch + ".active")
    issue_lap(tmp_path, g, 20, experiment="flying", park_after=3, pace=model)
    assert accept(tmp_path, g.epoch, 30, True) == g
    assert mission_matches(path, g.line, 3, model)
    assert not mission_matches(path, g.line, 3)
    assert not mission_matches(path, g.line, 3, dispatch("02", None, 2.55, tmp_path))


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("target", [1090, 1160])
@pytest.mark.parametrize("low, high", [(2430, 2550), (2550, 2650)])
def test_flying_pace(supervisor: bool, target: int, low: int, high: int) -> None:
    class Timed(Flight):
        def cruise(self) -> None:
            v = self.plan.rolling_v
            self.status.update(
                requested_voltage=v,
                limited_voltage=v,
                ramped_voltage=v,
                duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
                measured_voltage=v - 0.15,
            )
            self.frame()
            assert not self.role.reason, self.role.reason

    t = Timed(supervisor)
    model = Pace("01", target, low, high, 1080, 1190)
    t.plan = StationMission("camera", park_after=3, pace=model)
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.start()
    assert t.plan.target == 2.2
    for x in (245, 215, 180, 140, 100, 60, None):
        t.rear = x
        t.data[topics.CHECKERBOARD]["data"] = x is None or x <= 180
        t.frame()
    t.cross()
    t.depart()
    assert t.plan.target == model.initial / 1000
    t.cross()
    assert t.plan.count == 2 and t.plan.next_v != t.plan.rolling_v
    t.depart()
    assert t.plan.target == t.plan.next_v
    t.frame()
    assert not t.role.reason
    for a, b in [(0.15, 0.09), (0.11, 0.1), (0.1, 0.15), (0.14, 0.1), (0.18, 0.09)]:
        t.currents(a, b)
        for _ in range(108):
            t.cruise()
    for x in (550, 520, 490, 460, 430, 410):
        t.front = x
        t.cruise()
    t.front = 380
    t.data[topics.CHECKERBOARD]["data"] = False
    t.frame()
    assert not t.role.reason and t.plan.target == 2.2
    t.front = None
    t.status.update(
        requested_voltage=2.2,
        limited_voltage=2.2,
        ramped_voltage=2.2,
        duty_cycle=2.2 * MOTOR_DUTY_CYCLE_PER_VOLT,
        measured_voltage=2.0,
    )
    for _ in range(8):
        t.frame()
    for rear in (540, 515, 490, 465):
        t.end = rear
        t.frame()
        if t.plan.hold:
            break
    assert not t.role.reason and t.plan.count == 3 and t.plan.target == 0


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("fault", ["", "repeat", "second", "lost"])
def test_established_edge_corner_flash(supervisor: bool, fault: str) -> None:
    t = Flight(supervisor)
    t.leave()
    t.enter(379)
    first = t.plan.edge
    for _ in range(2):
        t.cruise()
    assert t.plan.samples >= 3
    t.data[topics.CHECKERBOARD]["data"] = True
    t.cruise()
    assert t.plan.flash and not t.plan.count
    if fault == "repeat":
        t.frame()
        assert t.role.reason == "unstable_crossing"
        return
    t.data[topics.CHECKERBOARD]["data"] = False
    t.cruise()
    assert not t.plan.count and t.plan.samples == 1
    if fault == "second":
        t.data[topics.CHECKERBOARD]["data"] = True
        t.frame()
        assert t.role.reason == "unstable_crossing"
        return
    if fault == "lost":
        t.shift = 0
        t.frame()
        assert t.role.reason == "crossing_flow_lost"
        return
    for _ in range(4):
        t.cruise()
    for x in (540, 520, 500):
        t.end = x
        t.cruise()
    assert t.plan.verified and t.plan.count == 1 and t.plan.score.previous == first
    t.depart()
    assert not t.plan.flash and not t.plan.renewed


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize("moves", [False, True])
def test_loaded_park_edge(supervisor: bool, moves: bool) -> None:
    t = Flight(supervisor)
    t.rear = 478
    plan = StationMission("camera", park_after=1)
    t.plan = plan
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, plan)
    t.currents(0.115, 0.068)
    t.start()
    assert plan.target == 2.2
    launch = plan.launched
    t.currents(0.142, 0.086)
    t.frame()
    assert plan.target == 2.2
    t.currents(0.150, 0.091)
    t.frame()
    assert plan.early_cruise and plan.target == 2.55
    assert not plan.departed and not plan.count and plan.launched == launch
    t.status.update(requested_voltage=2.55, limited_voltage=2.55)
    for j in range(1, 20):
        v = min(2.55, 2.16 + j * 0.08)
        t.status.update(
            ramped_voltage=v,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
            measured_voltage=v * 0.92,
        )
        if moves:
            t.rear = 478 - j * 12
        t.frame()
        if t.role.reason:
            break
    if moves:
        assert not t.role.reason and plan.progress > 60
        assert plan.target == 2.55 and not plan.departed
    else:
        assert t.role.reason == "forward_no_progress"
        assert t.now - launch < 3_850_000_000


@pytest.mark.parametrize(
    "rear,laps,station,far",
    [
        (478, 1, 0.115, 0.052),
        (478, 1, 0.18, 0.051),
        (478, 1, 0.105, 0.084),
        (478, 2, 0.17, 0.09),
        (440, 1, 0.17, 0.09),
    ],
)
def test_no_early_cruise(rear: int, laps: int, station: float, far: float) -> None:
    t = Flight()
    t.rear = rear
    plan = StationMission("camera", park_after=laps)
    t.plan = plan
    t.role = Clearance(False, DRIVER, SUPERVISOR, t.now, plan)
    t.currents(0.115, 0.068)
    t.start()
    t.currents(station, far)
    for _ in range(3):
        t.frame()
    assert not plan.early_cruise


def test_release_grant(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    g = Grant("12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered", True)
    path = tmp_path / (g.epoch + ".active")
    with pytest.raises(ValueError):
        issue_lap(tmp_path, g, 20, experiment="flying", park_after=2, release_x=475)
    issue_lap(tmp_path, g, 20, experiment="flying", park_after=1, release_x=475)
    assert accept(tmp_path, g.epoch, 30, True) == g
    assert release_position(path) == 475
    assert not mission_matches(path, g.line, 1)
    assert not mission_matches(path, g.line, 1, release_x=476)
    assert mission_matches(path, g.line, 1, release_x=475)


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize(
    "case", ["resume", "wrong_pose", "override", "stuck", "idle", "blind", "excess"]
)
@pytest.mark.parametrize("pace", [None, Pace("01", 1330, 2550, 2650, 1206, 1368)])
def test_back_away_from_loaded_park(
    supervisor: bool, case: str, pace: Pace | None
) -> None:
    t = Flight(supervisor)
    t.rear = 465 if case == "wrong_pose" else 475
    plan = StationMission("camera", park_after=3 if pace else 1, pace=pace)
    plan.release_x = 475
    t.plan = plan
    t.role = Clearance(
        supervisor, DRIVER, SUPERVISOR, t.now, plan, pickup=Pickup(("01",))
    )
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if case == "wrong_pose":
        assert t.role.reason == "recovery_pose_lost"
        return
    assert plan.target == -2.95 and plan.used
    if case == "override":
        t.buttons["a"] = True
        t.frame()
        assert t.role.reason == "manual_takeover"
        return
    t.currents(0.115, 0.052) if case == "idle" else t.currents(0.2, 0.09)
    for i in range(1, 47):
        v = max(-2.95, -0.08 * i)
        t.status.update(
            phase="running",
            owner="autonomous",
            requested_voltage=-2.95,
            limited_voltage=-2.95,
            ramped_voltage=v,
            measured_voltage=0.92 * v,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        if case in ("resume", "excess") and i >= 25:
            t.rear = 475 + (i - 24) * 9
        t.frame(MOTION if case == "blind" else "")
        if plan.hold or t.role.reason:
            break
    failures = {
        "idle": "pickup_loss",
        "stuck": "reverse_no_progress",
        "blind": "camera_timeout",
    }
    if case in failures:
        assert t.role.reason == failures[case]
        return
    assert plan.hold and plan.target == 0 and not t.role.reason
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        measured_voltage=0,
        duty_cycle=0,
    )
    if case == "excess":
        t.rear = 512
        t.frame()
        assert t.role.reason == "displacement_limit"
        return
    for _ in range(31):
        t.frame()
    assert plan.vote and plan.target == 0 and not plan.final_vote and not t.role.reason
    plan.agreed = True
    t.frame()
    assert not t.role.reason and plan.target == 2.2 and plan.forward
    assert plan.count == 0 and plan.origin == pytest.approx(77.2)


@pytest.mark.parametrize("supervisor", [False, True])
def test_parked_frame_wait(supervisor: bool) -> None:
    t = Flight(supervisor)
    stamp = t.now - 257_500_000
    t.role.observe(
        Record(
            MOTION,
            t.now,
            {"data": json.dumps({"stamp_ns": stamp, "fingerprint": 1})},
            stamp + 112_500_000,
            stamp + 117_400_000,
            "camera",
        ),
        t.now,
    )
    assert t.plan.view.waiting and not t.role.reason
    assert not t.plan.view.until and not t.plan.view.window
    # READY has not triggered recording yet. Reacquisition must not
    # deadlock on the evidence it will itself enable.
    t.extra = {"recording": False}
    assert not t.role.tick(t.now)
    for _ in range(35):
        commands = t.frame()
        if commands:
            break
    assert [request.operation for request in commands] == [
        Operation.PERMIT if supervisor else Operation.ACQUIRE
    ]
    assert not t.plan.view.waiting and not t.role.reason


def test_clearance_budget() -> None:
    assert open_segment(1, 1_000_000_000, 1_099_000_000, 1)
    assert not open_segment(1, 4_700_000_000, 4_799_000_000, 1)
    assert not open_segment(1, 1_000_000_000, 1_099_000_000, 3)


def test_settings_grant(tmp_path: Path) -> None:
    p = Pace("01", 0, 2580, 2580, 0, 0, (2650, 2580))
    assert Pace.parse(p.wire) == p
    for token in (p.wire + "-2600", p.wire.replace("2650", "3000"), p.wire + "-01"):
        with pytest.raises(ValueError):
            Pace.parse(token)
    with pytest.raises(ValueError):
        StationMission("camera", park_after=4, pace=p)
    g = Grant("12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered", True)
    path = tmp_path / (g.epoch + ".active")
    issue_lap(tmp_path, g, 20, experiment="flying", park_after=6, pace=p)
    assert mission_matches(path, g.line, 6, p)
    assert not mission_matches(path, g.line, 6, Pace.parse(p.wire[:-4] + "2590"))
    single = Pace("01", 0, 2627, 2627, 0, 0)
    StationMission("camera", park_after=1, pace=single)
    for count, profile, release in ((1, single, 0), (6, p, 470)):
        root = tmp_path / str(count)
        root.mkdir(mode=0o700)
        issue_lap(
            root,
            g,
            20,
            experiment="flying",
            park_after=count,
            pace=profile,
            release_x=release,
        )
        proof = root / path.name
        assert mission_matches(proof, g.line, count, profile, release)
        assert not mission_matches(
            proof, g.line, count, Pace("01", 0, 2600, 2600, 0, 0), release
        )


@pytest.mark.parametrize("supervisor", [True, False])
def test_setting_transitions(supervisor: bool) -> None:
    class Timed(Flight):
        def cruise(self) -> None:
            v = self.plan.rolling_v
            self.status.update(
                requested_voltage=v,
                limited_voltage=v,
                ramped_voltage=v,
                duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
                measured_voltage=v - 0.15,
            )
            self.frame()
            assert not self.role.reason, self.role.reason

    t = Timed(supervisor)
    model = Pace("01", 0, 2580, 2580, 0, 0, (2650, 2580))
    t.plan = StationMission("camera", park_after=6, pace=model)
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.start()
    for x in (245, 215, 180, 140, 100, 60, None):
        t.rear = x
        t.data[topics.CHECKERBOARD]["data"] = x is None or x <= 180
        t.frame()
    for number, v in enumerate((2.58, 2.65, 2.65, 2.58, 2.58), 1):
        t.cross()
        assert t.plan.count == number
        event = [e for e in t.plan.events if e["phase"] == "moving_return"][-1]
        assert bool(event.get("transition")) == (number in (3, 5))
        t.depart()
        assert t.plan.target == v
        t.frame()
        assert not t.role.reason


@pytest.mark.parametrize("supported,expected", [(True, 315), (False, 310)])
def test_lower_rail_anchor_at_speed(supported: bool, expected: int) -> None:
    view = CrossingView("camera")
    view.x = 338
    view.begin()
    view.stamp = 1
    assert not view._point(
        {
            "rail_version": 1,
            "flow_from_ns": 0,
            "flow_px": -28,
            "flow_count": 15,
            "front_supported": supported,
            "front_x": 315,
            "return_x": None,
        },
        True,
    )
    assert view.position == expected
    view.stamp = 2
    assert not view._point(
        {
            "rail_version": 1,
            "flow_from_ns": 1,
            "flow_px": -28,
            "flow_count": 15,
            "front_supported": True,
            "front_x": expected - 19,
            "return_x": None,
        },
        True,
    )
    assert view.position == expected - 28


@pytest.mark.parametrize("supervisor", [True, False])
def test_delayed_burst_does_not_displace_pose(supervisor: bool) -> None:
    t = Flight(supervisor)
    t.frame()
    v = t.plan.view
    before = v.stamp, v.until, v.x, list(v.window)
    assert v.stamp
    for age in (314, 500, 181, 112, 400):
        stamp = v.stamp - age * 1_000_000
        t.role.observe(
            Record(
                MOTION,
                t.now,
                {
                    "data": json.dumps(
                        {"stamp_ns": stamp, "fingerprint": 1, "x": 30, "mm": -100}
                    )
                },
                stamp,
                stamp,
                "camera",
            ),
            t.now,
        )
        assert not t.role.reason
        assert before == (v.stamp, v.until, v.x, list(v.window))


@pytest.mark.parametrize("supervisor", [False, True])
def test_late_bursts_through_park(
    supervisor: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Replay reverse-ordered traffic after every frame, including the dock."""
    observe = Clearance.observe
    affected = set()

    def burst(role: Clearance, rec: Record, now: int) -> None:
        observe(role, rec, now)
        if (
            not role.plan
            or role.reason
            or rec.topic not in (MOTION, topics.CHECKERBOARD)
        ):
            return
        view = role.plan.view
        snapshot = (
            view.stamp,
            view.x,
            view.until,
            role.inputs.visible,
            role.inputs.stamps.get(topics.CHECKERBOARD),
        )
        affected.add(role.plan.phase)
        for delay in (480, 80, 345):
            old = (rec.source_ns or rec.received_ns) - delay * 1_000_000
            if old <= 0:
                continue
            payload: dict[str, Any] = {"data": not role.inputs.visible}
            if rec.topic == MOTION:
                payload = {
                    "data": json.dumps(
                        {"stamp_ns": old, "fingerprint": 55, "x": 28, "mm": 500}
                    )
                }
            observe(
                role,
                Record(
                    rec.topic, rec.received_ns, payload, old, publisher=rec.publisher
                ),
                now,
            )
            assert snapshot == (
                view.stamp,
                view.x,
                view.until,
                role.inputs.visible,
                role.inputs.stamps.get(topics.CHECKERBOARD),
            )

    monkeypatch.setattr(Clearance, "observe", burst)
    test_continuous(supervisor, False, False)
    assert {"forward", "approach", "arrival_stop"} <= affected


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize(
    "steps", [(2890, 2935), (2935, 2980), (2980, 2627), (3072, 3262), (3262, 2627)]
)
def test_higher_setting_transitions(supervisor: bool, steps: tuple[int, int]) -> None:
    class Timed(Flight):
        def cruise(self) -> None:
            v = self.plan.rolling_v
            self.status.update(
                requested_voltage=v,
                limited_voltage=v,
                ramped_voltage=v,
                duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
                measured_voltage=v - 0.15,
            )
            self.status["feedback_fresh"] = True
            self.frame()
            assert not self.role.reason, self.role.reason

    t = Timed(supervisor)
    model = Pace("01", 0, 2830, 2830, 0, 0, steps)
    t.plan = StationMission("camera", park_after=6, pace=model)
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.start()
    for x in (245, 215, 180, 140, 100, 60, None):
        t.rear = x
        t.data[topics.CHECKERBOARD]["data"] = x is None or x <= 180
        t.frame()
    a, b = (mv / 1000 for mv in steps)
    for number, v in enumerate((2.83, a, a, b, b), 1):
        t.cross()
        assert t.plan.count == number
        event = [e for e in t.plan.events if e["phase"] == "moving_return"][-1]
        assert bool(event.get("transition")) == (number in (3, 5))
        t.depart()
        assert t.plan.target == v
        t.frame()
        assert not t.role.reason

    assert [
        e["pwm"] for e in t.plan.events if e["phase"] == "rolling_step_verified"
    ] == [
        int(mv / 1000 * MOTOR_DUTY_CYCLE_PER_VOLT * 1023) for mv in steps if mv > 2850
    ]
