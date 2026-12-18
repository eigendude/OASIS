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


def test_dock_requires_fresh_pose() -> None:
    c: Controller = experiment()
    c.motion.phase = "dock"
    c.motion.pwm = 46
    c.study.stage = "park"
    i: Inputs = Plant().advance(0.1, "camera")
    assert c.tick(i).reason == "dock vision"
