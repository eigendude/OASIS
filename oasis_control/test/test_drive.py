################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay the approach and supervision contract with deterministic exposures."""

from __future__ import annotations

from dataclasses import asdict
from typing import Any

import pytest

from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train.drive import GATES
from oasis_control.train.drive import LAYOUT
from oasis_control.train.drive import NS
from oasis_control.train.drive import Passage
from oasis_control.train.drive import Profile
from oasis_control.train.drive import RouteDrive
from oasis_control.train.drive import voltage
from oasis_control.train.mission import StationMission
from oasis_control.train.pace import CONSIST
from oasis_control.train.pace import Pace
from oasis_control.train.wall import BendReturn


def evidence(name: str = "bend") -> Profile:
    rows: list[Passage] = [
        Passage("a", name, 1, False, 53, 2.31, 0.12, 0.21, 1.0, 0.6, True),
        Passage("b", name, 1, False, 53, 2.32, 0.12, 0.21, 1.0, 0.7, True),
        Passage("c", name, 1, False, 57, 2.48, 0.12, 0.21, 1.0, 1.0, True),
        Passage("d", name, 1, False, 58, 2.53, 0.12, 0.21, 1.0, 1.05, True),
        Passage("e", name, -1, True, 48, 1.9, 0.11, 0.2, 0.0, 1.0, True),
    ]
    return Profile(
        {
            "layout": LAYOUT,
            "motor": "01",
            "version": 1,
            "consist": CONSIST,
            "delay_s": [0.1, 0.22],
            "passes": [asdict(r) for r in rows],
        }
    )


def test_separate_evidence() -> None:
    profile: Profile = evidence()
    assert profile.choose("bend", 1, False, 1.0, 0.9, 0.33, 53, 59) == (58, 2.53)
    assert profile.choose("bend", -1, True, 0.0, 0.0, 0.0, 0, 61) == (48, 1.9)
    assert profile.choose("bend", 1, True, 0.0, 0.0, 0.0, 0, 61) == (0, 0.0)
    assert profile.choose("bend", 1, False, 1.0, 0.9, 0.33, 53, 53) == (53, 0.0)
    profile.add(
        Passage("failure", "bend", 1, False, 58, 2.5, 0.12, 0.21, 0.8, 0.0, False)
    )
    assert profile.choose("bend", 1, False, 0.8, 0.9, 0.33, 53, 59) == (53, 0.0)


class Run:
    def __init__(self, name: str = "bend") -> None:
        self.drive: RouteDrive = RouteDrive(evidence(name))
        self.plan: StationMission = StationMission("station", park_after=1)
        p = self.plan
        p.drive = self.drive
        p.began = p.launched = p.departed = p.exit_time = p.trial = 1
        p.forward = p.active = p.view.away = p.view.recording = True
        p.view.until = 1000 * NS
        p.route.stage = 3
        self.stamp: int = NS
        self.x: int = GATES[name] - 1500
        self.ok: bool = True

    def frame(
        self,
        dx: int = 100,
        *,
        fresh: bool = True,
        load: bool = True,
        score: float = 0.96,
    ) -> str:
        self.stamp += 100_000_000
        self.x += dx
        t: int = self.stamp
        p = self.plan
        p.route.scan = (t, 0.12, 0.21 if load else 0.05)
        p.route.idle = 0 if load else 1
        if p.prior_v and t >= p.changing_until:
            p.prior_v = 0.0
        z: dict[str, Any] = {
            "stamp_ns": t,
            "route": [self.x, score, 0.25],
            "fingerprint": t,
            "tag": 0.95,
            "landmark": "return-bend",
        }
        self.drive.view.observe("hall", z, t, t if fresh else t + NS)
        v: float = p.target
        s: dict[str, Any] = {
            "header": {"stamp": {"sec": t // NS, "nanosec": t % NS}},
            "requested_voltage": v,
            "ramped_voltage": v,
            "limited_voltage": v,
            "feedback_fresh": True,
            "duty_cycle": v * MOTOR_DUTY_CYCLE_PER_VOLT,
            "measured_voltage": 2.56 if self.ok and v > 2.55 else 2.32,
        }
        assert p._within_limits(s)
        return self.drive.update(p, s, t, t)


@pytest.mark.parametrize(
    "name,stage",
    [
        ("outbound", 1),
        ("far_bend", 2),
        ("s_grade", 3),
        ("return", 3),
        ("bend", 3),
        ("straight", 3),
        ("apex", 3),
        ("last_turn", 3),
        ("bridge", 4),
    ],
)
def test_verified_approach(name: str, stage: int) -> None:
    r: Run = Run(name)
    r.plan.route.stage = stage
    for _ in range(15):
        assert not r.frame()
    assert r.plan.target == voltage(58)
    first, ack, entry = r.plan.events[-3:]
    assert first["landmark_ms"] < GATES[name]
    assert (
        first["exposure_ns"] < ack["applied_ns"] < ack["rail_ns"] < entry["exposure_ns"]
    )
    assert entry["before_entry"] and entry["entry_sample"][1:] == (58, 2.56)
    if name == "bend":
        for _ in range(15):
            assert not r.frame()
        assert r.plan.events[-1]["phase"] == "drive_exit"
        assert r.plan.target == 2.55
    r.plan.braking = 1
    assert r.plan.target == 2.2
    r.plan.hold = True
    assert r.plan.target == 0


@pytest.mark.parametrize(
    "case", ["stale", "ambiguous", "idle", "stop", "scheduled", "descending"]
)
def test_no_increase(case: str) -> None:
    r: Run = Run()
    if case == "stop":
        r.plan.hold = True
    if case == "scheduled":
        r.plan.pace = Pace("01", 0, 2550, 2550, 0, 0)
    if case == "descending":
        r.plan.braking = 1
    for _ in range(19):
        assert not r.frame(
            fresh=case != "stale",
            load=case != "idle",
            score=0.4 if case == "ambiguous" else 0.97,
        )
    assert r.plan.rolling_v == 2.55


def test_moving_drop_only() -> None:
    r: Run = Run()
    r.x = GATES["far_bend"]
    r.drive.profile = evidence("far_bend")
    for _ in range(6):
        assert not r.frame()
    for _ in range(4):
        assert not r.frame(50)
    assert any(e.get("reason") == "moving_slowdown" for e in r.plan.events)
    stopped: Run = Run()
    reasons: list[str] = [stopped.frame(0) for _ in range(10)]
    assert "route_no_progress" in reasons
    assert stopped.plan.target == 2.55


def test_no_response() -> None:
    r: Run = Run()
    r.ok = False
    for _ in range(15):
        issue: str = r.frame()
        if issue:
            assert issue in ("drive_late_at_entry", "drive_response_unverified")
            return
    pytest.fail("No rail acknowledgment")


def test_bend_recovery_holds_through_exit() -> None:
    p: BendReturn = BendReturn("station", "hall")
    p.drive = RouteDrive(evidence())
    p.advances = 6
    p.fresh_until = 100 * NS
    for p.current in (1288, 1303, 1313):
        assert not p._ready_to_taper(5 * NS)
    p.current = 1317
    assert p._ready_to_taper(5 * NS)


def test_base_pace_survives_temporary_drive() -> None:
    r = Run()
    r.plan.pace = Pace("01", 1200, 2500, 2850, 1100, 1400)
    for _ in range(15):
        assert not r.frame()
    assert r.plan.rolling_v > r.drive.base
    r.plan.events.append({})
    r.plan._pace_sample(50 * NS)
    assert r.plan.events[-1]["cruise_v"] == 2.55


def test_missing_approach_cannot_prove_entry() -> None:
    r = Run()
    for _ in range(13):
        assert not r.frame()
    assert r.drive.responded
    r.stamp += NS
    assert r.frame(250) == "drive_late_at_entry"
