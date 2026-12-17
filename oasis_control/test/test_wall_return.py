################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Wall straight recovery through both real decision roles."""
from __future__ import annotations

import json
from pathlib import Path
from test.test_clear import DRIVER
from test.test_clear import STEP
from test.test_clear import SUPERVISOR
from test.test_flying import Flight

import pytest

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import topics
from oasis_control.train.campaign import START_NS
from oasis_control.train.clear import Clearance
from oasis_control.train.clear import Request
from oasis_control.train.grant import Grant
from oasis_control.train.grant import issue_lap
from oasis_control.train.grant import purpose_matches
from oasis_control.train.wall import ApexReturn
from oasis_control.train.wall import BarrierReturn
from oasis_control.train.wall import BendReturn
from oasis_control.train.wall import BendWatch
from oasis_control.train.wall import CrossoverReturn
from oasis_control.train.wall import CurveReturn
from oasis_control.train.wall import FinalTurnRelease
from oasis_control.train.wall import FinalTurnReturn
from oasis_control.train.wall import OutboundReturn
from oasis_control.train.wall import SpacecraftReturn
from oasis_control.train.wall import WallReturn


class Wall(Flight):
    plan: WallReturn
    offset: int = 0

    def __init__(self, supervisor: bool) -> None:
        super().__init__(supervisor)
        self.plan = WallReturn("camera", "hall")
        self.role = Clearance(supervisor, DRIVER, SUPERVISOR, self.now, self.plan)
        self.rear = None
        self.data[topics.CHECKERBOARD]["data"] = True
        self.x = 1012
        self.confidence = 0.94

    def frame(self, omit: str = "") -> list[Request]:
        stamp = self.now + STEP
        if omit != "hall":
            payload: dict[str, object] = {
                "stamp_ns": stamp,
                "fingerprint": stamp,
                "x": self.x,
                "y": (
                    round(
                        694 + 0.3 * (742 - self.x)
                        if self.x > 742
                        else 711 + 0.40 * (702 - self.x)
                    )
                    if 688 <= self.x <= 810
                    else (
                        round(640 + 0.17 * (546 - self.x))
                        if self.x < 600
                        else round(561 + 0.18 * (1012 - self.x))
                    )
                ),
                "match": self.confidence,
                "tag": 0.97,
            }
            if 646 <= self.plan.anchor <= 674 or (
                not self.plan.launched and 646 <= self.x <= 674
            ):
                payload["y"] = round(738 + 0.70 * (650 - self.x)) + getattr(
                    self, "offset", 0
                )
            if self.plan.bend:
                payload.update(
                    landmark="return-bend",
                    y=round(579 - 0.055 * (self.x - 1298)) + getattr(self, "offset", 0),
                )
            if self.plan.crossover:
                payload.update(
                    landmark="crossover",
                    y=round(690 - 0.34 * (self.x - 814)) + self.offset,
                )
            if self.plan.apex:
                payload.update(
                    landmark="turn-apex",
                    y=self.x,
                    x=1519 - max(0, 558 - self.x) + self.offset,
                )
            if self.plan.barrier:
                payload.update(
                    landmark="yellow-barrier",
                    y=round(619 - 0.19 * (self.x - 1092)) + self.offset,
                )
                if getattr(self, "straight", False):
                    payload["barrier"] = [self.x, payload["y"], 0.888, 0.43]
            if self.plan.last_turn:
                payload.update(landmark="final-turn", y=501 + self.offset)
            if self.plan.spacecraft:
                payload["outbound"] = [
                    self.x,
                    round(500 + 0.15 * (1473 - self.x)),
                    self.confidence,
                    0.68,
                    0.97,
                ]
            if self.plan.outbound:
                payload.update(
                    landmark="station-outbound",
                    y=round(491 + 0.23 * (1414 - self.x)) + getattr(self, "offset", 0),
                )
            issue = self.plan.wall_frame(
                "hall", json.dumps(payload), stamp, stamp, stamp
            )
            if issue:
                self.role.stop(issue)
        return super().frame(omit)

    def move_left(self) -> None:
        self.start()
        self.currents(0.088, 0.095)
        for i in range(1, 8):
            self.x = 1012 - 4 * i
            self.frame()
            if i < 7:
                assert self.plan.goal == 2.2
        assert self.plan.exit_time and self.plan.goal == 2.55
        self.status.update(requested_voltage=2.55, limited_voltage=2.55)


@pytest.mark.parametrize("supervisor", [False, True])
def test_one_recovery(supervisor: bool) -> None:
    t = Wall(supervisor)
    t.move_left()
    for a, b in [(0.09, 0.10), (0.08, 0.13), (0.10, 0.16), (0.13, 0.10)]:
        t.currents(a, b)
        for _ in range(62):
            t.cruise()
    assert t.plan.route.stage == 4
    for x in (550, 520, 490, 460, 430, 400, 380):
        t.front = x
        t.cruise()
    t.data[topics.CHECKERBOARD]["data"] = False
    t.cruise()
    t.front = None
    for _ in range(8):
        t.cruise()
    for x in (540, 520, 500):
        t.end = x
        t.cruise()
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
    assert t.plan.vote and not t.role.reason, (t.role.reason, t.plan.events[-1])
    t.plan.agreed = True
    t.plan.await_release = supervisor
    if supervisor:
        t.status.update(epoch="new", session="", stop_reason="release")
    t.frame()
    assert t.role.reason == "docked"


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize(
    "issue",
    [
        "wall_timeout",
        "forward_no_progress",
        "unexpected_motion",
        "manual_takeover",
        "wall_landmark_lost",
        "route_progress_uncertain",
    ],
)
def test_failed_return(supervisor: bool, issue: str) -> None:
    t = Wall(supervisor)
    if issue == "route_progress_uncertain":
        t.move_left()
    else:
        t.start()
    if issue == "unexpected_motion":
        t.x += 5
    if issue == "manual_takeover":
        t.data[topics.INPUT]["analog_buttons"][0]["magnitude"] = 0.5
    if issue == "wall_landmark_lost":
        t.confidence = 0.5
    for _ in range(148):
        t.frame("hall" if issue == "wall_timeout" else "")
        if t.role.reason:
            break
    assert t.role.reason == issue


def test_separate_purpose(tmp_path: Path) -> None:
    tmp_path.chmod(0o700)
    grant = Grant("1" * 32, 10**9, "live", "2" * 32, "3" * 32, "4" * 32, "clear")
    issue_lap(tmp_path, grant, 1, experiment="wall_return")
    path = tmp_path / (grant.epoch + ".active")
    assert purpose_matches(path, grant.line, "wall_return")
    for name in ("lap", "flying", "dock_left", "reposition", "flyby"):
        assert not purpose_matches(path, grant.line, name)


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("moving", [True, False])
def test_far_straight(supervisor: bool, moving: bool) -> None:
    t = Wall(supervisor)
    t.x = 546
    t.start()
    t.currents(0.085, 0.125)
    for i in range(1, 9):
        t.x = 546 - i * 7
        t.frame()
        if i < 8:
            assert t.plan.goal == 2.2
    assert t.plan.exit_time
    t.status.update(requested_voltage=2.55, limited_voltage=2.55)
    for _ in range(14):
        t.cruise()
    if moving:
        t.currents(0.074, 0.156)
    for _ in range(102):
        t.frame()
        if t.role.reason:
            break
    assert t.role.reason == ("" if moving else "route_progress_uncertain")


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("case", ["ok", "wrong_way", "flat", "takeover"])
def test_s_curve(supervisor: bool, case: str) -> None:
    t = Wall(supervisor)
    t.x = 703
    t.start()
    t.currents(0.07, 0.17)
    if case == "wrong_way":
        t.x -= 5
        t.frame()
        assert t.role.reason == "unexpected_motion"
        return
    for x in (707, 711, 716, 720, 724, 731, 735, 740, 745):
        assert t.plan.goal == 2.2
        t.x = x
        t.frame()
    assert t.plan.exit_time and t.plan.goal == 2.55
    t.status.update(requested_voltage=2.55, limited_voltage=2.55)
    for _ in range(15):
        t.cruise()
    assert t.plan.route.stage == 3
    if case == "ok":
        t.currents(0.08, 0.12)
    if case == "takeover":
        t.data[topics.INPUT]["analog_buttons"][0]["magnitude"] = 0.4
    for _ in range(80):
        t.frame()
        if t.role.reason:
            break
    assert (
        t.role.reason
        == {
            "ok": "",
            "flat": "route_progress_uncertain",
            "takeover": "manual_takeover",
        }[case]
    )


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("moving", [True, False])
def test_curve_handoff_after_breakaway(supervisor: bool, moving: bool) -> None:
    t = Wall(supervisor)
    t.x = 742
    t.start()
    t.currents(0.07, 0.17)
    while t.now + 5 * STEP < t.plan.began + START_NS:
        t.frame()
    for x in (746, 750, 753, 757, 760):
        t.x = x
        t.frame()
    assert t.plan.goal == 2.2 and not t.plan.exit_time
    for x in (764, 769, 773, 776, 780, 783, 788):
        if moving:
            t.x = x
        t.frame()
        if t.role.reason:
            break
    if moving:
        assert t.plan.exit_time and t.plan.goal == 2.55
    else:
        assert t.role.reason == "forward_no_progress"


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("fault", ["", "lateral", "reverse", "late"])
def test_inner_arc(supervisor: bool, fault: str) -> None:
    t = Wall(supervisor)
    t.x = 651
    t.start()
    t.currents(0.07, 0.15)
    if fault == "late":
        for _ in range(9):
            t.frame("hall")
        assert t.role.reason == "wall_timeout"
    elif fault == "reverse":
        t.x = 646
        t.frame()
        assert t.role.reason == "unexpected_motion"
    elif fault == "lateral":
        setattr(t, "offset", 6)
        t.frame()
        assert t.role.reason == "wall_landmark_lost"
    else:
        for x in (655, 659, 663, 666, 669, 673, 677, 680, 682, 685, 688, 693):
            assert t.plan.goal == 2.2
            t.x = x
            t.frame()
        assert t.plan.exit_time and t.plan.goal == 2.55 and t.plan.mission
        assert t.plan.required == 1 and t.plan.route.curve_start


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("anchor", [646, 651, 671, 674])
def test_measured_curve_exit(supervisor: bool, anchor: int) -> None:
    t = Wall(supervisor)
    t.x = anchor
    t.start()
    t.currents(0.10, 0.23)
    assert t.plan.required_px == 690 - anchor
    for x in range(anchor + 3, 690, 3):
        t.x = x
        t.frame()
        assert not t.plan.exit_time
    t.x = 691
    t.frame()
    assert t.plan.exit_time and t.plan.target == 2.55


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("load", ["moving", "stationary", "idle"])
def test_curve_load_requires_pair_and_progress(supervisor: bool, load: str) -> None:
    t = Wall(supervisor)
    t.x = 671
    t.start()
    assert t.plan.goal == 2.2
    began = t.plan.began
    if load == "idle":
        t.currents(0.11, 0.055)
        for _ in range(6):
            t.frame()
        assert t.role.reason in ("possible_contact_loss", "pickup_loss")
        assert not t.plan.curve_load
        return
    t.currents(0.11, 0.26)
    t.frame()
    assert t.plan.target == 2.95 and not t.plan.departed
    for i in range(1, 32):
        t.status.update(requested_voltage=t.plan.target, limited_voltage=t.plan.target)
        if load == "moving":
            t.x += 3
        t.frame()
        if t.role.reason or t.plan.exit_time:
            break
    if load == "moving":
        assert t.plan.exit_time and t.plan.route.curve_start
        assert t.plan.target == 2.55 and t.plan.taper
    else:
        assert t.role.reason == "forward_no_progress"
        assert t.now - began <= START_NS + STEP


@pytest.mark.parametrize("supervisor", [True, False])
def test_curve_rejects_lingering_breakaway(supervisor: bool) -> None:
    t = Wall(supervisor)
    t.x = 671
    t.start()
    t.currents(0.11, 0.26)
    t.frame()
    assert t.plan.target == 2.95
    t.x += 7
    t.status.update(requested_voltage=2.95, limited_voltage=2.95)
    t.frame()
    assert t.plan.target == 2.55
    for _ in range(7):
        t.frame()
        if t.role.reason:
            break
    assert t.role.reason == "outside_leg_limits"


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize(
    "case", ["loaded", "advance", "late", "wrong", "roll", "veto", "estop", "takeover"]
)
@pytest.mark.parametrize("route", ["bridge", "bend", "last"])
def test_signed_curve_relief(supervisor: bool, case: str, route: str) -> None:
    bend, last = route == "bend", route == "last"
    t = Wall(supervisor)
    t.plan = (FinalTurnRelease if last else (BendReturn if bend else CurveReturn))(
        "camera", "hall"
    )
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = 1610 if last else 1303 if bend else 671
    t.place()
    t.status.update(phase="confirmed")
    t.frame()
    t.frame()
    assert t.plan.target == -2.95, t.role.reason
    t.currents(
        0.175 if last else 0.12 if bend else 0.1,
        0.15 if last else 0.21 if bend else 0.23,
    )
    for i in range(1, 33):
        v = -min(2.95, i * 0.08)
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
        if case == "loaded" and t.role.reason:
            break
    if case == "loaded":
        for _ in range(12):
            t.frame()
        assert t.role.reason == "reverse_no_progress"
        return
    if case in ("wrong", "late", "takeover", "estop"):
        if case == "wrong":
            t.x += 5
        if case == "takeover":
            t.data[topics.INPUT]["analog_buttons"][0]["magnitude"] = 0.3
        if case == "estop":
            t.status["estop"] = True
        for _ in range(5):
            t.frame("hall" if case == "late" else "")
            if t.role.reason:
                break
        assert t.role.reason and not t.plan.forward
        return
    for x in (
        [1608, 1606, 1603] if last else [1301, 1299, 1296] if bend else [669, 667, 664]
    ):
        t.x = x
        t.frame()
    assert t.plan.hold and not t.role.reason, t.role.reason
    t.status.update(
        requested_voltage=0,
        limited_voltage=0,
        ramped_voltage=0,
        measured_voltage=0,
        duty_cycle=0,
    )
    t.x = 1600 if last else 1288 if bend else 661
    for j in range(48):
        t.frame()
        if t.plan.vote:
            break
        assert not t.role.reason, t.role.reason
    assert t.plan.vote and t.plan.target == 0 and not t.plan.final_vote
    if case == "veto":
        for _ in range(42):
            t.frame()
        assert t.role.reason == "curve_rest_timeout"
        return
    if case == "roll":
        t.x -= 7
    t.plan.agreed = True
    t.frame()
    if case == "roll":
        assert t.role.reason and not t.plan.forward
        return
    assert (
        t.plan.forward
        and t.plan.target == 2.2
        and t.plan.anchor == (1600 if last else 1288 if bend else 661)
    )
    assert not t.plan.route.last and not t.plan.high_water
    assert t.plan.final_vote and not t.plan.vote and not t.plan.agreed
    for i in range(1, 30):
        v = i * 0.08
        req = t.plan.target
        t.status.update(
            requested_voltage=req,
            limited_voltage=req,
            ramped_voltage=min(v, req),
            measured_voltage=0.92 * v,
            duty_cycle=min(v, req) * MOTOR_DUTY_CYCLE_PER_VOLT,
        )
        t.frame()
        assert not t.role.reason, t.role.reason
    for x in (
        range(1603, 1630, 3)
        if last
        else range(1291, 1318, 3) if bend else range(664, 693, 3)
    ):
        if bend:
            assert t.plan.target == 2.95
        t.x = x
        req = t.plan.target
        t.status.update(requested_voltage=req, limited_voltage=req)
        t.frame()
        assert not t.role.reason, t.role.reason
    assert t.plan.exit_time and t.plan.target == 2.55


def test_reverse_requires_distinct_grant(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    tmp_path.chmod(0o700)
    grant = Grant("1" * 32, 10**9, "live", "2" * 32, "3" * 32, "4" * 32, "clear")
    monkeypatch.delenv("OASIS_TRAIN_CURVE", raising=False)
    issue_lap(tmp_path, grant, 1, experiment="wall_return")
    monkeypatch.setenv("OASIS_TRAIN_CURVE", "release")
    assert not purpose_matches(
        tmp_path / (grant.epoch + ".active"), grant.line, "wall_return"
    )


@pytest.mark.parametrize(
    "case", ["stationary", "slow", "moving", "stale", "duplicate", "wrong", "gap"]
)
def test_bend_watch(case: str) -> None:
    watch = BendWatch()
    for i in range(11):
        stamp = (1 + i) * 70_000_000
        x = 1280 + (i // 2 if case == "slow" else 3 * i if case == "moving" else i % 2)
        payload = json.dumps(
            {
                "landmark": "return-bend",
                "stamp_ns": stamp,
                "x": x,
                "y": 579,
                "match": 0.91,
                "tag": 0.96 if case != "wrong" else 0.55,
                "fingerprint": 1 if case == "duplicate" else i,
            }
        )
        stopped = watch.stationary(
            "cam" if case != "gap" or i != 4 else "alt",
            payload,
            stamp,
            stamp + (250_000_000 if case == "stale" else 0),
        )
        assert stopped == (case == "stationary" and i >= 9)


def test_return_bend_requires_its_own_grant(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    tmp_path.chmod(0o700)
    grant = Grant("1" * 32, 10**9, "live", "2" * 32, "3" * 32, "4" * 32, "clear")
    monkeypatch.setenv("OASIS_TRAIN_CURVE", "bend")
    issue_lap(tmp_path, grant, 1, experiment="wall_return")
    active = tmp_path / (grant.epoch + ".active")
    assert purpose_matches(active, grant.line, "wall_return")
    monkeypatch.setenv("OASIS_TRAIN_CURVE", "release")
    assert not purpose_matches(active, grant.line, "wall_return")


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("fault", ["", "jump", "stuck", "wrong_track", "late"])
def test_guard_departure(supervisor: bool, fault: str) -> None:
    t = Wall(supervisor)
    t.plan = OutboundReturn("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = 1414
    t.start()
    assert t.plan.mission and t.plan.target == 2.2
    t.currents(0.153, 0.088)
    if fault == "wrong_track":
        t.offset = 5
    if fault == "jump":
        t.x = 1387
    for i in range(88):
        if not fault:
            t.x -= 3
        t.frame("hall" if fault == "late" else "")
        if t.role.reason or t.plan.exit_time:
            break
    if fault:
        assert t.role.reason and not t.plan.exit_time
        return
    assert t.plan.exit_time and t.plan.target == 2.55
    assert t.x <= 1394 and not t.plan.route.wall_departure
    assert t.plan.route.stage == 0


def test_guard_grant(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    tmp_path.chmod(0o700)
    grant = Grant("1" * 32, 10**9, "live", "2" * 32, "3" * 32, "4" * 32, "clear")
    monkeypatch.setenv("OASIS_TRAIN_CURVE", "outbound")
    issue_lap(tmp_path, grant, 1, experiment="wall_return")
    active = tmp_path / (grant.epoch + ".active")
    assert purpose_matches(active, grant.line, "wall_return")
    for mode in ("bend", "release", "final-release", ""):
        monkeypatch.setenv("OASIS_TRAIN_CURVE", mode)
        assert not purpose_matches(active, grant.line, "wall_return")


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("case", ["load", "lost", "stall", "exit", "no_shift"])
def test_final_turn(supervisor: bool, case: str) -> None:
    t = Wall(supervisor)
    t.plan = FinalTurnReturn("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = 1610
    t.start()
    t.currents(0.175, 0.15)
    t.frame()
    assert t.plan.target == 2.95
    if case == "load":
        return
    for i in range(42):
        t.status.update(requested_voltage=t.plan.target, limited_voltage=t.plan.target)
        if case == "lost":
            t.offset = 6
        if case in ("exit", "no_shift") and t.x < 1626:
            t.x += 2
        if t.plan.exit_time and case == "no_shift":
            t.currents(0.1, 0.2)
        t.frame()
        if t.role.reason or (case == "exit" and t.plan.route.stage == 4):
            break
    if case == "exit":
        assert t.plan.exit_time and t.plan.route.stage == 4 and t.plan.target == 2.55
        # R32 handed off 0.3 s before the 11 s approach deadline.
        deadline = t.plan.exit_time + 11_000_000_000
        t.plan.view.until = deadline + 250_000_000
        assert t.plan.expired(deadline) == "approach_timeout"
        t.plan.verified = True
        t.plan.last_progress = deadline - 300_000_000
        assert not t.plan.expired(deadline)
        assert t.plan.expired(deadline + 200_000_000) == "crossing_no_progress"
    else:
        assert (
            t.role.reason
            == {
                "lost": "wall_landmark_lost",
                "stall": "forward_no_progress",
                "no_shift": "route_progress_uncertain",
            }[case]
        )


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("interrupt", ["none", "manual", "estop"])
def test_reacquire_wall_before_start(supervisor: bool, interrupt: str) -> None:
    t = Wall(supervisor)
    t.plan = FinalTurnRelease("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = 1610
    t.place()
    t.plan.window.clear()
    t.status.update(phase="confirmed")
    for _ in range(12):
        assert all(r.voltage == 0 for r in t.frame())
    assert t.plan.view.waiting and not t.role.reason and not t.role.start
    if interrupt == "manual":
        t.data[topics.INPUT]["analog_buttons"][0]["magnitude"] = 0.2
    if interrupt == "estop":
        t.status["estop"] = True
    for _ in range(30):
        t.frame()
        if t.role.reason or t.role.start:
            break
    if interrupt == "none":
        assert not t.role.reason and t.role.start and t.plan.target == -2.95
    else:
        assert t.role.reason and not t.role.start


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("case", ["exit", "lost", "stall", "wrong_way", "no_shift"])
@pytest.mark.parametrize("start", [1092, 1121, 1126, 1130])
def test_yellow_barrier(supervisor: bool, case: str, start: int) -> None:
    t = Wall(supervisor)
    t.plan = BarrierReturn("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = start
    setattr(t, "straight", start > 1100)
    t.start()
    t.currents(0.1, 0.145)
    for i in range(90):
        t.status.update(requested_voltage=t.plan.target, limited_voltage=t.plan.target)
        if case == "lost":
            t.offset = 6
        if case == "wrong_way":
            t.x -= 2
        if case in ("exit", "no_shift") and t.x < (
            start + 16 if start > 1100 else 1124
        ):
            t.x += 2
        if t.plan.exit_time and case == "no_shift":
            t.currents(0.145, 0.105)
        t.frame()
        if t.role.reason or t.plan.route.stage == 3:
            break
    if case == "exit":
        assert t.plan.exit_time and t.plan.route.stage == 3 and t.plan.target == 2.55
        assert t.plan.advances >= 4
    else:
        assert (
            t.role.reason
            == {
                "lost": "wall_landmark_lost",
                "wrong_way": "unexpected_motion",
                "stall": "forward_no_progress",
                "no_shift": "route_progress_uncertain",
            }[case]
        )


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("case", ["exit", "lost", "stall", "wrong_way", "no_shift"])
def test_apex(supervisor: bool, case: str) -> None:
    t = Wall(supervisor)
    t.plan = ApexReturn("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = 560
    t.start()
    t.currents(0.1, 0.145)
    for i in range(90):
        t.status.update(requested_voltage=t.plan.target, limited_voltage=t.plan.target)
        if case == "lost":
            t.offset = 6
        if case == "wrong_way":
            t.x += 1
        if case in ("exit", "no_shift") and t.x > 555:
            t.x -= 1
        if t.plan.exit_time and case == "no_shift":
            t.currents(0.145, 0.105)
        t.frame()
        if t.role.reason or t.plan.route.stage == 3:
            break
    if case == "exit":
        assert t.plan.exit_time and t.plan.route.stage == 3 and t.plan.target == 2.55
        assert t.plan.advances >= 4
    else:
        assert (
            t.role.reason
            == {
                "lost": "wall_landmark_lost",
                "wrong_way": "unexpected_motion",
                "stall": "forward_no_progress",
                "no_shift": "route_progress_uncertain",
            }[case]
        )


@pytest.mark.parametrize("supervisor", [True, False])
def test_reordered_wall(supervisor: bool) -> None:
    t = Wall(supervisor)
    t.start()
    before = t.plan.stamp, t.plan.current, t.plan.fresh_until
    for delay in (1, 300, 0, 521):
        stamp = before[0] - delay * 1_000_000
        data = json.dumps({"stamp_ns": stamp, "fingerprint": 66, "x": 550, "y": 630})
        assert not t.plan.wall_frame("hall", data, stamp, t.now, t.now)
        assert before == (t.plan.stamp, t.plan.current, t.plan.fresh_until)


@pytest.mark.parametrize("supervisor", [True, False])
@pytest.mark.parametrize("case", ["exit", "lost", "stall", "wrong_way", "no_shift"])
def test_crossover(supervisor: bool, case: str) -> None:
    t = Wall(supervisor)
    t.plan = CrossoverReturn("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = 814
    t.start()
    t.currents(0.08, 0.17)
    for i in range(90):
        t.status.update(requested_voltage=t.plan.target, limited_voltage=t.plan.target)
        if case == "lost":
            t.offset = 6
        if case == "wrong_way":
            t.x -= 2
        if case in ("exit", "no_shift") and t.x < 831:
            t.x += 2
        if t.plan.exit_time and case == "no_shift":
            t.currents(0.145, 0.105)
        t.frame()
        if t.role.reason or t.plan.route.stage == 3:
            break
    if case == "exit":
        assert t.plan.exit_time and t.plan.route.stage == 3 and t.plan.target == 2.55
        assert t.plan.advances >= 4
    else:
        assert (
            t.role.reason
            == {
                "lost": "wall_landmark_lost",
                "wrong_way": "unexpected_motion",
                "stall": "forward_no_progress",
                "no_shift": "route_progress_uncertain",
            }[case]
        )


@pytest.mark.parametrize("supervisor", [False, True])
@pytest.mark.parametrize("x", [1460, 1473, 1488])
def test_spacecraft_departure(supervisor: bool, x: int) -> None:
    t = Wall(supervisor)
    t.plan = SpacecraftReturn("camera", "hall")
    t.role = Clearance(supervisor, DRIVER, SUPERVISOR, t.now, t.plan)
    t.x = x
    t.start()
    t.currents(0.153, 0.088)
    for _ in range(12):
        t.x -= 3
        t.frame()
        if t.role.reason or t.plan.exit_time:
            break
    assert not t.role.reason and t.plan.exit_time
    assert t.x <= x - 20 and t.plan.advances >= 4
    assert not t.plan.route.wall_departure


def test_spacecraft_requires_a_unique_registered_return() -> None:
    from oasis_control.train.wall import outbound_body
    from oasis_control.train.wall import spacecraft_stop

    role = {
        "zero": True,
        "segment": 1,
        "bridge_interruption": False,
        "returns_ns": [67000],
    }
    driver = {**role, "reason": "camera_timeout"}
    result = {
        "released": True,
        "roles": {"test": driver, "supervise": {**role, "reason": "cancel"}},
    }
    assert spacecraft_stop(result)
    for reason in (
        "pickup_loss",
        "manual_takeover",
        "estop",
        "high_load_no_progress",
        "supervision_timeout",
    ):
        driver["reason"] = reason
        assert not spacecraft_stop(result)
    for sample in (
        [1473, 501, 0.96, 0.91, 0.98],
        [1473, 508, 0.95, 0.6, 0.99],
        [1450, 503, 0.94, 0.6, 0.98],
        [1474, 501, 0.96, 0.62, 0.85],
    ):
        with pytest.raises(ValueError):
            outbound_body({"outbound": sample}, resting=True)


def test_return_straight_disputes() -> None:
    from oasis_control.train.wall import barrier_body

    for point in [
        [1126, 612, 0.89, 0.85],
        [1126, 603, 0.89, 0.25],
        [1147, 609, 0.89, 0.22],
        [1126, 612, 0.76, 0.13],
    ]:
        with pytest.raises(ValueError):
            barrier_body({"barrier": point, "tag": 0.93}, resting=True)


def test_loaded_bend_reentry_evidence() -> None:
    from oasis_control.train.wall import bend_body
    from oasis_control.train.wall import bend_stop

    observation = {
        "landmark": "return-bend",
        "x": 1298,
        "y": 579,
        "match": 0.97,
        "tag": 0.976,
    }
    assert bend_body(observation, resting=True)[0] == 1298
    for invalid in (
        {"x": 1294},
        {"y": 591},
        {"match": 0.5},
        {"tag": 0.3},
        {"landmark": "other"},
    ):
        with pytest.raises(ValueError):
            bend_body(dict(observation, **invalid), resting=True)
    stop = {"reason": "route_progress_uncertain", "zero": True}
    result = {
        "attempt": "r75",
        "released": True,
        "roles": {"test": stop, "supervise": stop},
    }
    assert bend_stop(result)
    for failure in (
        {"released": False},
        {"needs_nudge": True},
        {"attempt": "l75"},
        {"roles": {"test": stop, "supervise": {"reason": "estop", "zero": True}}},
    ):
        assert not bend_stop(dict(result, **failure))
