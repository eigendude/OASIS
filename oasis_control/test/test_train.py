################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from oasis_control.train.control import PERIOD
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Channel
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment
from oasis_control.train.simulate import run


@pytest.mark.parametrize("faults", [False, True])
def test_study(faults: bool) -> None:
    r: dict[str, Any] = run(faults)
    assert r["phase"] == "parked"
    assert abs(r["park_mm"] - 50) < 15
    assert [l["pwm"] for l in r["laps"]] == [
        n for n in (59, 64, 68, 72, 75, 72, 75, 55) for _ in range(2)
    ]
    assert r["recoveries"] == (3 if faults else 0)
    assert r["active_s"] + r["zero_s"] == pytest.approx(r["elapsed_s"])
    if faults:
        assert [e["reason"] for e in r["incidents"]] == [
            "loaded start",
            "feedback",
            "scheduler",
        ]
        assert all(e["motion_s"] > 0 for e in r["incidents"])
        assert r["excluded"] >= 1


def test_frozen_endpoint() -> None:
    p: Plant = Plant()
    p.write(0, 59)
    assert not p.count
    p.write(0.05, 0)
    p.write(0.1, 59)
    assert p.count
    p.advance(0.36)
    p.write(0.36, 59)
    assert not p.count


def test_reject_stale_keep_fresh() -> None:
    q: Channel[int] = Channel()
    good: Sample[int] = Sample(1, 1.01, 1.02, 1)
    assert q.accept(good, 1.04, 0.2)
    for s, quality in [
        (good, "reordered"),
        (Sample(1.2, 1.2, None, 0), "queued"),
        (Sample(1.1, 1.2, 1.2, 0), "delayed"),
        (Sample(2, 1, 1, 0), "clock"),
    ]:
        assert not q.accept(s, 1.4, 0.2)
        assert q.quality == quality and q.last == good
    assert q.accept(Sample(1.39, 1.4, 1.4, 2), 1.4, 0.2)


def test_passage_requires_clear_and_leftward_rear() -> None:
    p: Pose = Pose()
    results: list[float] = []
    for n, x in enumerate([10, 6, -3, None, None, -1, 3, 7, 9, 5, -5, 5, 1, -3]):
        t: float = n / 10
        edge: float | None = p.observe(Sample(t, t, t, View(x, x is None)))
        if edge is not None:
            results.append(edge)
    assert results == [pytest.approx(0.95)]


def test_interrupted_or_missed_laps() -> None:
    s: Study = experiment().study
    for t in [1, 40, 118, 157]:
        s.window.add(2.6, Feed(0.1, 0.1))
        s.cross(t)
    assert s.target.pwm == 59 and s.streak == 1 and s.excluded == 1
    s.break_chain()
    s.cross(196)
    assert s.streak == 0
    with pytest.raises(ValueError):
        Study(s.settings[1:])


@pytest.mark.parametrize(
    "fault",
    [
        "manual",
        "estop",
        "thermal",
        "derailment",
        "3 foot failure",
        "Codex",
        "pickup",
        "stall",
    ],
)
def test_latched(fault: str) -> None:
    p: Plant = Plant()
    c: Controller = experiment()
    for n in range(240):
        t: float = n * PERIOD
        d: Decision = c.tick(p.advance(t, fault))
        p.write(t, d.pwm)
    assert d.phase == "hold" and not d.pwm
    assert c.tick(p.advance(13)).phase == "hold"


@pytest.mark.parametrize(
    "phase", ["acquire", "launch", "rolling", "recover", "approach", "dock", "brake"]
)
@pytest.mark.parametrize(
    "fault",
    [
        "authority",
        "feedback",
        "endpoint",
        "feed",
        "estop",
        "manual",
        "alarm",
        "saturation",
    ],
)
def test_required_evidence(phase: str, fault: str) -> None:
    c: Controller = experiment()
    c.motion.phase = phase
    c.motion.pwm = 59 if phase in ("launch", "rolling", "approach", "dock") else 0
    i: Inputs = Plant().advance(1, fault)
    if fault == "alarm":
        i = replace(i, feed=Sample(1, 1, 1, Feed(0.1, 0.1, True)))
    if fault == "saturation":
        i = replace(i, rail=Sample(1, 1, 1, Rail(59, float("nan"))))
    assert not c.tick(i).pwm


def test_outside_view_and_conflicting_low_load() -> None:
    c: Controller = experiment()
    p: Plant = Plant()
    for n in range(1200):
        t: float = n * PERIOD
        i: Inputs = p.advance(t)
        if 2 < t < 30:
            i = replace(i, view=None)
        if 1 < t < 1.5:
            i = replace(i, feed=Sample(t, t, t, Feed(0.115, 0.053)))
        d: Decision = c.tick(i)
        p.write(t, d.pwm)
        if t > 1:
            assert d.pwm
    assert d.phase == "rolling"


def test_missed_pose_keeps_a_clear_route_open() -> None:
    c: Controller = experiment()
    c.motion.phase = "dock"
    c.motion.pwm = 46
    c.study.stage = "park"
    i: Inputs = Plant().advance(0.1, "camera")
    assert c.tick(i).pwm == c.motion.limits.crawl
    assert c.tick(replace(i, now=0.15, clear=False)).reason == "clearance"


def test_resume_and_replay(tmp_path: Path) -> None:
    log: Path = tmp_path / "journal"
    first: dict[str, Any] = run(log=log, until=100)
    resumed: dict[str, Any] = run(log=log, resume=2, until=145)
    assert resumed["elapsed_s"] > first["elapsed_s"] + 2
    assert resumed["recoveries"] == 1
    assert resumed["laps"][:1] == first["laps"][:1]
    log.write_text(log.read_text().replace('"seq": 2,', '"seq": 1,', 1))
    with pytest.raises(ValueError, match="Incomplete journal"):
        run(log=log, resume=1)


@pytest.mark.parametrize(
    "phase", ["acquire", "launch", "rolling", "recover", "approach", "dock", "brake"]
)
@pytest.mark.parametrize(
    "kind", ["missing", "queued", "delayed", "reordered", "conflict"]
)
def test_vision_faults(phase: str, kind: str) -> None:
    c: Controller = experiment()
    m = c.motion
    m.phase = phase
    m.started = m.changed = 0.9
    m.pwm = 0 if phase in ("acquire", "recover", "brake") else 59
    if phase in ("dock", "approach", "brake"):
        c.study.stage = "park"
    m.timeline.insert(Sample(0.6, 0.6, 0.6, View(50, False)), 0.6)
    view: Sample[View] | None = {
        "missing": None,
        "queued": Sample(0.99, 1, None, View(50, False)),
        "delayed": Sample(0.61, 0.62, 1, View(50, False)),
        "reordered": Sample(0.59, 0.6, 1, View(50, False)),
        "conflict": Sample(1, 1, 1, View(50, True)),
    }[kind]
    i: Inputs = replace(
        Plant().advance(1),
        view=view,
        rail=Sample(1, 1, 1, Rail(m.pwm, 2.6 if m.pwm else 0)),
    )
    d: Decision = c.tick(i)
    assert bool(d.pwm) == (phase in ("launch", "rolling", "approach", "dock"))
    assert not c.study.laps
    if phase == "dock":
        assert d.phase == "approach"


def test_confirmed_stall_after_motion_and_energy() -> None:
    c: Controller = experiment()
    p: Plant = Plant()
    stops: list[Decision] = []
    for n in range(200):
        t: float = n * PERIOD
        i: Inputs = p.advance(t, "stall" if t >= 1 else "")
        d: Decision = c.tick(i)
        if p.count and not d.pwm:
            stops.append(d)
        p.write(t, d.pwm)
    assert stops[0].reason == "loaded stall"
    assert d.phase == "hold" and c.motion.insufficient == 61
    assert c.motion.energy > 0 and c.motion.suspect <= c.motion.limits.exposure + PERIOD


@pytest.mark.parametrize("fault", ["pickup", "stall"])
def test_hidden_mechanical_state_is_unknown(fault: str) -> None:
    c: Controller = experiment()
    p: Plant = Plant()
    for n in range(200):
        t: float = n * PERIOD
        d: Decision = c.tick(p.advance(t, fault if t > 4 else ""))
        p.write(t, d.pwm)
    assert d.phase == "hold" and d.reason == "unresolved load"


def test_staircase_refuses_low_margin() -> None:
    s: Study = experiment().study
    for t in (10, 49, 88):
        s.window.add(2.6, Feed(0.31, 0.15))
        s.cross(t)
    assert s.stage == "hold"
    assert s.target.pwm == 59


def test_torque_is_sustained_after_breakaway() -> None:
    c: Controller = experiment()
    p: Plant = Plant()
    for n in range(600):
        t: float = n * PERIOD
        d: Decision = c.tick(p.advance(t, "hill"))
        p.write(t, d.pwm)
        if t > 5:
            assert d.pwm == 61
    assert c.motion.departed and not c.study.laps


def test_docking_with_one_sample_cannot_commit_to_braking() -> None:
    c: Controller = experiment()
    c.study.stage = "park"
    c.motion.phase = "dock"
    c.motion.pwm = 46
    c.motion.changed = 0.9
    i: Inputs = replace(Plant().advance(1), view=Sample(0.86, 0.98, 1, View(69, False)))
    assert c.tick(i).pwm == c.motion.limits.crawl
