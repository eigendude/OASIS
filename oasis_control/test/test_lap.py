################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise the real lease decisions using isolated manual clocks and scans."""

from __future__ import annotations

import json
from pathlib import Path
from test.test_clear import DRIVER
from test.test_clear import STEP
from test.test_clear import SUPERVISOR
from test.test_clear import Trial

import pytest

from oasis_control.traction.control import Operation
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import topics
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.grant import Grant
from oasis_control.train.grant import accept
from oasis_control.train.grant import issue_lap
from oasis_control.train.grant import purpose_matches
from oasis_control.train.lap import Dock
from oasis_control.train.lap import Lap
from oasis_control.train.lap import LeftDock
from oasis_control.train.lap import Route
from oasis_control.train.record import Record
from oasis_control.train.reposition import MOTION


class Circuit(Trial):
    def __init__(self, supervisor: bool = False) -> None:
        super().__init__(supervisor)
        self.plan: Lap = Lap("camera")
        self.role = Clearance(supervisor, DRIVER, SUPERVISOR, self.now, self.plan)
        self.overlap: float | None = None
        self.guard: int | None = None
        self.rear: int | None = 270
        self.front: int | None = None
        self.supported: bool = False
        self.body = False
        self.currents(0.15, 0.08)

    def currents(self, station: float, far: float) -> None:
        for key, value in zip(topics.METERS, (station, far)):
            self.data[key]["current"] = value

    def frame(self, omit: str = "") -> list[Request]:
        stamp: int = self.now + STEP
        if omit != MOTION:
            reading: str = json.dumps(
                {
                    "stamp_ns": stamp,
                    "recording": True,
                    "fingerprint": stamp,
                    "rail_version": 1,
                    "x": self.rear,
                    "mm": (
                        None
                        if self.rear is None
                        else (
                            self.rear * 0.425 - 125
                            if self.guard
                            else self.rear * 0.4 - 120
                        )
                    ),
                    "front_x": self.front,
                    "front_supported": self.body,
                    "rear_tip_x": self.guard,
                    "rear_tip_mm": (
                        None if self.guard is None else 0.425 * (self.guard - 37) - 125
                    ),
                    "exit_mm": -108,
                    "lower_corners": self.supported,
                    "left_cell_overlap_mm": self.overlap,
                    "front_mm": None if self.front is None else self.front * 0.4 - 120,
                }
            )
            self.role.observe(
                Record(MOTION, stamp, {"data": reading}, stamp, publisher="camera"),
                stamp,
            )
        return super().frame(omit)

    def start(self) -> None:
        self.place()
        self.status.update(phase="confirmed")
        self.frame()
        self.frame()
        assert self.plan.phase == "forward", self.role.reason
        for i in range(1, 28):
            v: float = min(2.2, i * 0.08)
            self.status.update(
                phase="running",
                owner="autonomous",
                requested_voltage=2.2,
                limited_voltage=2.2,
                ramped_voltage=v,
                measured_voltage=v * 0.92,
                duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
            )
            self.frame()
        assert not self.role.reason

    def leave(self) -> None:
        self.start()
        for x in (245, 215, 180, 140, 100, 60, None):
            self.rear = x
            self.data[topics.CHECKERBOARD]["data"] = x is None or x <= 180
            self.frame()
        assert self.plan.target == 2.55
        self.status.update(requested_voltage=2.55, limited_voltage=2.55)
        assert self.plan.view.away and not self.role.reason, self.role.reason

    def travel(self) -> None:
        self.leave()
        for a, b in [
            (0.15, 0.09),
            (0.11, 0.10),
            (0.09, 0.18),
            (0.10, 0.15),
            (0.14, 0.10),
        ]:
            self.currents(a, b)
            for _ in range(52):
                self.frame()

    def approach(self) -> None:
        self.travel()
        for x in (545, 524, 493, 460, 425):
            self.front = x
            self.frame()
        assert self.plan.entered and not self.role.reason, self.role.reason


@pytest.mark.parametrize("supervising", [True, False])
def test_standing_lap(supervising: bool) -> None:
    t = Circuit(supervising)
    t.approach()
    t.data[topics.CHECKERBOARD]["data"] = False
    assert all(not r.voltage for r in t.frame())
    assert t.plan.hold and not t.plan.vote
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        duty_cycle=0,
        measured_voltage=0,
    )
    t.front = 397
    for _ in range(30):
        t.frame()
    assert t.plan.vote and not t.role.reason, t.role.reason
    t.plan.agreed = True
    t.plan.await_release = supervising
    if supervising:
        t.status.update(epoch="new", session="", stop_reason="release")
    requests = t.frame()
    assert t.role.reason == "lap_complete"
    if not supervising:
        assert requests == [Request(Operation.RELEASE, "token")]


@pytest.mark.parametrize(
    "error",
    [
        "false_departure",
        "forward_no_progress",
        "unverified_return",
        "unexpected_approach",
        "missed_arrival",
        "arrival_timeout",
        "route_progress_uncertain",
        "camera_timeout",
        "manual_takeover",
        "operator_estop",
        "possible_contact_loss",
        "invalid_meter",
        "traction_voltage_lost",
        "stale",
    ],
)
def test_lap_aborts(error: str) -> None:
    t = Circuit()
    if error in ("false_departure", "forward_no_progress"):
        t.start()
    elif error in ("missed_arrival", "arrival_timeout"):
        t.approach()
    else:
        t.leave()
    if error in ("false_departure", "unverified_return"):
        t.data[topics.CHECKERBOARD]["data"] = error == "false_departure"
    if error == "unexpected_approach":
        t.front = 510
    if error == "missed_arrival":
        for x in (380, 340, 300, 260, 220):
            t.front = x
            t.frame()
    if error == "manual_takeover":
        t.buttons["a"] = True
    if error == "operator_estop":
        t.buttons["b"] = True
    if error == "possible_contact_loss":
        t.currents(0.125, 0.055)
    if error == "invalid_meter":
        t.data[topics.METERS[0]]["overcurrent"] = True
    if error == "traction_voltage_lost":
        t.status["measured_voltage"] = 0
    omit: str = {"camera_timeout": MOTION, "stale": topics.INPUT}.get(error, "")
    for _ in range(350):
        if t.role.reason:
            break
        t.frame(omit)
    assert t.role.reason.startswith(error), t.role.reason
    assert t.frame() == []


def test_purpose_and_epoch(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    g = Grant("12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered")
    path = tmp_path / (g.epoch + ".active")
    assert not purpose_matches(path, g.line, "lap")
    issue_lap(tmp_path, g, 20)
    assert accept(tmp_path, g.epoch, 30, True) == g
    assert purpose_matches(path, g.line, "lap")
    assert not purpose_matches(path, g.line, "reposition")
    assert not purpose_matches(path, g.line + " ", "lap")
    with pytest.raises(FileExistsError):
        issue_lap(tmp_path, g, 40)
    path.with_suffix(".lap").unlink()
    assert not purpose_matches(path, g.line, "lap")


@pytest.mark.parametrize("x", [245, 488, 521, 530, 531, 244])
def test_covered_launch_range(x: int) -> None:
    t = Circuit()
    t.rear = x
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if 245 <= x <= 530:
        assert t.plan.goal == 2.2 and t.plan.began
    else:
        assert t.role.reason == "lap_pose_unknown"


def test_far_cutout_does_not_advance_section() -> None:
    # Paired mA from the Motor 01 far-feeder interruption. A median
    # including unloaded readings previously suggested a spurious return.
    scans: list[tuple[int, int]] = [
        (102, 127),
        (96, 145),
        (88, 160),
        (86, 157),
        (89, 139),
        (93, 136),
        (96, 135),
        (101, 125),
        (107, 107),
        (116, 76),
        (118, 65),
        (119, 53),
        (121, 54),
        (122, 55),
        (126, 54),
    ]
    route: Route = Route()
    route.stage = 3
    for i, pair in enumerate(scans, 1):
        for key, value in zip(topics.METERS, pair):
            issue = route.sample(key, i * 100_000_000, value / 1000, True)
            assert route.stage == 3
            assert issue == (
                "possible_contact_loss"
                if i == len(scans) and key == topics.METERS[1]
                else ""
            )


def start_dock(supervising: bool, x: int = 541) -> Circuit:
    t = Circuit(supervising)
    t.plan = Dock("camera")
    t.role = Clearance(supervising, DRIVER, SUPERVISOR, t.now, t.plan)
    t.front = x
    t.rear = None
    t.data[topics.CHECKERBOARD]["data"] = True
    t.start()
    return t


@pytest.mark.parametrize("supervising", [False, True])
def test_dock_only(supervising: bool) -> None:
    t = start_dock(supervising)
    for x in (532, 502, 471, 438, 398, 378, 346):
        t.front = x
        t.frame()
    t.data[topics.CHECKERBOARD]["data"] = False
    assert all(not r.voltage for r in t.frame())
    t.front = 312
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        duty_cycle=0,
        measured_voltage=0,
    )
    for _ in range(30):
        t.frame()
    assert t.plan.vote and not t.role.reason, t.role.reason
    t.plan.agreed = True
    t.frame()
    assert t.role.reason == "docked"


@pytest.mark.parametrize("supervising", [False, True])
@pytest.mark.parametrize(
    "reason",
    [
        "edge_lost",
        "unexpected_board",
        "forward_no_progress",
        "possible_contact_loss",
        "missed_arrival",
        "camera_timeout",
        "outside_approach",
    ],
)
def test_interrupted_dock(supervising: bool, reason: str) -> None:
    t = start_dock(supervising)
    if reason == "edge_lost":
        t.front = None
    if reason == "unexpected_board":
        t.data[topics.CHECKERBOARD]["data"] = False
    if reason == "possible_contact_loss":
        # The platform advanced slightly before losing load on run 06.
        t.front = 528
        t.currents(0.123, 0.049)
    if reason == "missed_arrival":
        for x in (500, 460, 420, 380, 340, 301, 290):
            t.front = x
            t.frame()
    if reason == "outside_approach":
        t.front = 560
    for _ in range(50):
        if t.role.reason:
            break
        t.frame(MOTION if reason == "camera_timeout" else "")
    assert t.role.reason == reason
    assert not t.plan.vote
    assert t.frame() == []


def test_station_reentry_is_not_a_crossing() -> None:
    t = Circuit()
    t.travel()
    # The leading rail on run 05 entered Station, but never hid the board.
    for x in (585, 570, 556, 542, 544):
        t.front = x
        t.frame()
    assert t.plan.entered and not t.plan.hold
    t.front = None
    assert all(not req.voltage for req in t.frame())
    assert t.role.reason == "edge_lost"
    assert not t.plan.vote


@pytest.mark.parametrize("supervising", [True, False])
def test_near_dock(supervising: bool) -> None:
    t = start_dock(supervising, 411)
    assert isinstance(t.plan, Dock)
    assert 45 < t.plan.budget_mm < 51
    t.front = 395
    t.frame()
    t.data[topics.CHECKERBOARD]["data"] = False
    assert all(not r.voltage for r in t.frame())
    assert t.plan.hold and not t.plan.vote
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        duty_cycle=0,
        measured_voltage=0,
    )
    for _ in range(30):
        t.frame()
    assert t.plan.vote and not t.role.reason
    t.plan.agreed = True
    t.frame()
    assert t.role.reason == "docked"


@pytest.mark.parametrize("x", [399, 566, 300, 240])
def test_dock_rejects_outside_registration(x: int) -> None:
    t = Circuit()
    t.plan = Dock("camera")
    t.role = Clearance(False, DRIVER, SUPERVISOR, t.now, t.plan)
    t.rear = None
    t.front = x
    t.data[topics.CHECKERBOARD]["data"] = True
    t.place()
    t.status.update(phase="confirmed")
    for _ in range(2):
        assert all(not r.voltage for r in t.frame())
    assert t.role.reason == "unknown_approach_pose"


def test_direction_is_pinned(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    g = Grant("12" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "clear")
    path = tmp_path / (g.epoch + ".active")
    issue_lap(tmp_path, g, 20, experiment="dock_left")
    assert accept(tmp_path, g.epoch, 30, True) == g
    assert purpose_matches(path, g.line, "dock_left")
    assert not purpose_matches(path, g.line, "lap")
    assert not purpose_matches(path, g.line, "reposition")
    with pytest.raises(ValueError):
        issue_lap(
            tmp_path,
            Grant("13" * 16, 90, "live", DRIVER, SUPERVISOR, "65" * 16, "covered"),
            20,
            experiment="dock_left",
        )


def left_start(supervising: bool, x: int = 148) -> Circuit:
    t = Circuit(supervising)
    t.plan = LeftDock("camera")
    t.role = Clearance(supervising, DRIVER, SUPERVISOR, t.now, t.plan)
    t.rear = x
    t.data[topics.CHECKERBOARD]["data"] = True
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    return t


@pytest.mark.parametrize("supervising", [False, True])
def test_reverse_dock(supervising: bool) -> None:
    t = left_start(supervising)
    assert t.plan.target == -2.95
    for i in range(1, 31):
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
        t.frame()
    assert not t.role.reason
    for x in (158, 174, 191, 207, 227):
        t.rear = x
        t.frame()
        if x >= 174:
            assert t.plan.target == -2.45
            t.status.update(requested_voltage=-2.45, limited_voltage=-2.45)
    t.data[topics.CHECKERBOARD]["data"] = False
    assert all(not r.voltage for r in t.frame())
    assert t.plan.hold and not t.plan.vote
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        duty_cycle=0,
        measured_voltage=0,
    )
    for _ in range(30):
        t.frame()
    assert t.plan.vote and not t.role.reason
    t.plan.agreed = True
    t.frame()
    assert t.role.reason == "docked"


@pytest.mark.parametrize("x", [99, 211, 411, 541])
def test_unknown_left_start(x: int) -> None:
    t = left_start(False, x)
    assert t.role.reason == "unknown_left_pose"
    assert t.frame() == []


def test_left_dock_never_commands_forward() -> None:
    t = left_start(False)
    t.status.update(
        phase="running", owner="autonomous", requested_voltage=2.2, limited_voltage=2.2
    )
    assert all(not r.voltage for r in t.frame())
    assert t.role.reason == "outside_leg_limits"


@pytest.mark.parametrize("supervising", [False, True])
@pytest.mark.parametrize(
    "fault", ["reverse_no_progress", "outside_leg_limits", "invalid_meter"]
)
def test_uphill_breakaway_guards(supervising: bool, fault: str) -> None:
    t = left_start(supervising)
    t.status.update(
        phase="running",
        owner="autonomous",
        requested_voltage=-2.95,
        limited_voltage=-2.95,
    )
    for i in range(1, 45):
        v = max(-2.95, -0.08 * i)
        t.status.update(
            ramped_voltage=v,
            measured_voltage=v * 0.92,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        if i == 32:
            if fault == "outside_leg_limits":
                t.rear = 168
                t.frame()
                assert t.plan.target == -2.45
                t.status.update(requested_voltage=-2.45, limited_voltage=-2.45)
                t.frame()
                t.status.update(requested_voltage=-2.95, limited_voltage=-2.95)
            if fault == "invalid_meter":
                t.data[topics.METERS[1]]["overcurrent"] = True
        commands = t.frame()
        if t.role.reason:
            break
    assert t.role.reason.startswith(fault)
    assert all(not r.voltage for r in commands)
    assert i <= 40


def test_transients_are_logged_in_both_modes() -> None:
    for plan in (Lap("camera"), LeftDock("camera")):
        plan.active = True
        a, b = topics.METERS
        for stamp in range(1, 7):
            assert not plan.load_stop(a, stamp, 0.61)
            assert not plan.load_stop(b, stamp, 0.32)
        assert plan.feeders[a].peak == 0.61 and plan.feeders[b].count == 6


@pytest.mark.parametrize("supervising", [False, True])
def test_delayed_uphill_slew_keeps_absolute_stop(supervising: bool) -> None:
    t = left_start(supervising)
    t.status.update(
        phase="running",
        owner="autonomous",
        requested_voltage=-2.95,
        limited_voltage=-2.95,
    )
    for i in range(1, 46):
        v = -min(2.856, i * 0.075)
        t.status.update(
            ramped_voltage=v,
            measured_voltage=0.9 * v,
            duty_cycle=v * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        t.frame()
        if t.role.reason:
            break
    assert t.role.reason == "reverse_no_progress"
    assert (
        t.plan.effective_since
        and 750_000_000 <= t.now - t.plan.effective_since < 750_000_000 + STEP
    )
    assert t.now - t.plan.since <= 3_400_000_000 + STEP


def test_departure_from_registered_pose() -> None:
    from oasis_control.train.departure import Departure

    shallow = Departure.plan(319, 6.69, -109.97, False)
    assert shallow and shallow.allowance_mm == 127
    assert shallow.remaining_ns(50) < shallow.remaining_ns(10)
    deep = Departure.plan(603, 112.4, -109.97, True)
    assert deep and deep.deep and deep.allowance_mm == 237
    assert shallow.deadline_ns < deep.deadline_ns <= 8_000_000_000
    assert not Departure.plan(603, 112.4, -109.97, False)
    assert not Departure.plan(606, 112.4, -109.97, True)
    assert not Departure.plan(603, 118, -109.97, True)
    assert not Departure.plan(441, float("nan"), -109.97, True)


@pytest.mark.parametrize("supervisor", [False, True])
def test_deep_departure_requires_continuous_support_and_zone(supervisor: bool) -> None:
    t = Circuit(supervisor)
    t.rear = 581
    t.supported = True
    t.start()
    assert t.plan.departure and t.plan.departure.deep
    assert t.plan.events[-1]["departure_limit_mm"] == 235
    for x in (550, 510, 480):
        t.rear = x
        t.frame()
    assert not t.role.reason and t.plan.phase == "launch_zone"
    t = Circuit(supervisor)
    t.rear = 581
    t.supported = True
    t.place()
    t.supported = False
    t.frame()
    t.supported = True
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    assert t.role.reason == "lap_pose_unknown"


@pytest.mark.parametrize("supervise", [False, True])
def test_clipped_dock_handoff(supervise: bool) -> None:
    t = Circuit(supervise)
    dock = LeftDock("camera")
    t.plan = dock
    t.role = Clearance(supervise, DRIVER, SUPERVISOR, t.now, t.plan)
    t.rear = None
    t.guard = 49
    t.data[topics.CHECKERBOARD]["data"] = True
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    assert dock.view.on_tip and dock.target == -2.95 and dock.budget_mm == 110.0
    t.status.update(
        phase="running",
        owner="autonomous",
        requested_voltage=-2.95,
        limited_voltage=-2.95,
        ramped_voltage=-0.01,
        measured_voltage=0,
        duty_cycle=-0.01 * MOTOR_DUTY_CYCLE_PER_VOLT,
    )
    for tip in (50, 78, 110, 145):
        t.guard = tip
        if tip == 145:
            t.rear = 108
        t.frame()
        assert not t.role.reason
    assert dock.view.acquired and not dock.view.on_tip
    t.rear = None
    t.frame()
    assert t.role.reason == "edge_lost"


@pytest.mark.parametrize("bad", [None, 150, 49])
def test_lost_or_inconsistent_guard(bad: int | None) -> None:
    view = LeftDock("camera").view
    m: dict[str, object] = {
        "x": None,
        "mm": None,
        "rail_version": 1,
        "rear_tip_x": 49,
        "rear_tip_mm": -120.0,
    }
    assert not view._point(m, False)
    assert view.on_tip
    m.update(rear_tip_x=bad, x=129, mm=-72.0)
    assert view._point(m, True) in ("unverified_end_guard", "guard_panel_disagreement")


def test_visible_partial_panel_and_guard_must_agree() -> None:
    view = LeftDock("camera").view
    m: dict[str, object] = {
        "x": 87,
        "mm": -87.7,
        "rail_version": 1,
        "rear_tip_x": 129,
        "rear_tip_mm": -85.6,
    }
    assert not view._point(m, False)
    assert view.on_tip and view.x == 129
    m.update(rear_tip_x=130, rear_tip_mm=-85.17)
    assert not view._point(m, False)
    assert view.on_tip and len(view.window) == 2
    m.update(x=45)
    assert not view._point(m, False)
    assert not view.on_tip
    m.update(x=None, mm=None)
    assert not view._point(m, False)
    assert view.on_tip
    m.update(x=105, mm=-80, rear_tip_x=143, rear_tip_mm=-79)
    assert not view._point(m, True)
    assert view.acquired and not view.on_tip


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize("overlap", [None, 3.0, 10.0, 99.0])
def test_shallow_departure_geometry(supervisor: bool, overlap: float | None) -> None:
    t = Circuit(supervisor)
    t.rear = 240
    t.overlap = overlap
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if overlap == 10.0:
        assert t.plan.began and t.plan.departure
        assert t.plan.departure.allowance_mm < 100
    else:
        assert t.role.reason == "lap_pose_unknown"


@pytest.mark.parametrize("supported", [False, True])
def test_close_dock_requires_body(supported: bool) -> None:
    t = Circuit()
    t.plan = Dock("camera")
    t.role = Clearance(False, DRIVER, SUPERVISOR, t.now, t.plan)
    t.rear = None
    t.front = 371
    t.body = supported
    t.data[topics.CHECKERBOARD]["data"] = True
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    if supported:
        assert t.plan.began and t.plan.budget_mm == pytest.approx(34.5)
    else:
        assert t.role.reason == "unknown_approach_pose"


@pytest.mark.parametrize("supervising", [True, False])
@pytest.mark.parametrize("moved", [True, False])
def test_close_breakaway(supervising: bool, moved: bool) -> None:
    t = Circuit(supervising)
    t.plan = Dock("camera")
    t.role = Clearance(supervising, DRIVER, SUPERVISOR, t.now, t.plan)
    t.rear = None
    t.front = 369
    t.body = True
    t.data[topics.CHECKERBOARD]["data"] = True
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    assert t.plan.target == 2.95
    for i in range(1, 36):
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
    assert not t.role.reason
    if moved:
        t.front = 359
        t.frame()
        assert not t.role.reason and t.plan.target == 2.2
        assert t.plan._allowed(2.2) and not t.plan._allowed(2.95)
    else:
        t.frame()
        t.frame()
        assert t.role.reason == "forward_no_progress"


@pytest.mark.parametrize(
    "case", ["moving", "stale", "idle", "stationary", "backwards", "drop", "recovered"]
)
def test_l82_moving_departure(case: str) -> None:
    lap = Lap("station")
    lap.view.allow_exit = lap.view.recording = True
    lap.active = lap.loaded = True
    lap.departed = 1797410191309780841
    last = 1797410191801450805
    for t, x, mm in [
        (1797410191509741360, 112, -77.156),
        (1797410191576390971, 81, -90.256),
        (1797410191643042138, 50, -103.503),
    ]:
        if case == "stationary":
            x, mm = 50, -103.503
        if case == "backwards":
            x, mm = 140 - x, -180 - mm
        lap.view.stamp = t - (150000000 if case == "stale" else 0)
        assert not lap.view._point({"x": x, "mm": mm, "rail_version": 1}, False)
    a, b = topics.METERS
    for i, (station, far) in enumerate(
        [(90.06, 59.56), (89.70, 59.19), (88.97, 59.92), (90.79, 59.92)]
    ):
        stamp = last - (3 - i) * 100000000
        if case == "idle":
            station, far = 111.13, 58.47
        assert not lap.load_stop(a, stamp, station / 1000)
        result = lap.load_stop(b, stamp, far / 1000)
        if i == 3 and case in ("stale", "idle", "stationary", "backwards"):
            assert result == "possible_contact_loss"
            return
        assert not result
    assert lap.route.idle == 4 and not lap.route.shares
    assert not lap.load_stop(a, last + 100000000, 0.111 if case == "drop" else 0.094)
    assert lap.load_stop(
        b, last + 100000000, 0.062 if case == "recovered" else 0.059
    ) == ("" if case == "recovered" else "possible_contact_loss")
