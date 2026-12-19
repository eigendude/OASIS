################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################
"""Delivery can change a decision, never the time of a witnessed crossing."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from oasis_control.train.approaches import errors
from oasis_control.train.approaches import sparse_errors
from oasis_control.train.control import PERIOD
from oasis_control.train.control import Motion
from oasis_control.train.delays import CASES
from oasis_control.train.delays import trial
from oasis_control.train.estimate import BATCH
from oasis_control.train.estimate import CAPACITY
from oasis_control.train.estimate import LAG
from oasis_control.train.estimate import Dynamics
from oasis_control.train.estimate import Response
from oasis_control.train.estimate import Timeline
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import CROSSING_GAP
from oasis_control.train.observations import TRACK_GAP
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import experiment


DATA: Path = Path(__file__).with_name("train")


@pytest.mark.parametrize("case", (*CASES, "measured"))
def test_delay_matrix(case: str) -> None:
    measured: tuple[tuple[float, float], ...] = ()
    if case == "measured":
        measured = tuple(json.loads((DATA / "delivery.json").read_text()))
    r: dict[str, Any] = trial(case, measured)
    if case == "measured":
        # A sparse-only replay must expose its shortfall at zero. Add the
        # separate recorded delivery schedule to the same live workload
        assert r["phase"] == "hold" and r["reason"].startswith("progress")
        assert r["laps"] > 0 and r["focus"] and r["rejected"]
        assert not r["bad_scores"]
        history: tuple[tuple[float, float], ...] = tuple(
            json.loads((DATA / "passage.json").read_text())
        )
        r = trial(case, measured, history=history)
        assert r["elapsed"] <= 867 * 1.25
    assert r["phase"] == "parked" and abs(r["park_error_mm"]) <= 15
    assert r["laps"] >= 16 and not r["bad_scores"]
    assert r["predictions"] and not r["outside"]
    assert r["stops"] == (2 if case == "recovery" else 0)
    assert r["recoveries"] == (3 if case == "recovery" else 0)
    if case == "missed dock":
        assert r["missed_dock"] == 1
    if case == "reorder":
        assert r["reordered"] > 0


def test_sparse_bracket_requires_direction_and_displacement() -> None:
    for a, b, valid in [(50, -20, True), (1, -0.5, False), (-50, 20, False)]:
        pose: Pose = experiment().motion.pose
        for t in (0, 0.2):
            pose.observe(Sample(t, t, t, View(None, True)))
        pose.observe(frame(0.65, a))
        assert (pose.observe(frame(1.05, b)) is not None) == valid
    for dt in (0.7, 0.85):
        pose = Pose(armed=True)
        pose.observe(frame(1, 50))
        assert (pose.observe(frame(1 + dt, -20)) is not None) == (dt <= CROSSING_GAP)
        assert pose.velocity is None


def test_isolated_scores_do_not_grow_controller_memory() -> None:
    study: Study = experiment().study
    study.cross(0)
    for n in range(1000):
        study.window.add(2.6, Feed(0.1, 0.1))
        study.cross(n * 117 + 39)
        study.cross((n + 1) * 117)
    assert study.scored == study.excluded == 1000
    assert study.target.pwm == 59 and len(study.laps) == 2


def test_withheld_approaches() -> None:
    data: dict[str, list[list[float]]] = json.loads(
        (DATA / "approaches.json").read_text()
    )
    sparse: list[float] = [
        e
        for clip in data.values()
        for dt, e in sparse_errors(clip)
        if TRACK_GAP < dt <= CROSSING_GAP
    ]
    assert len(sparse) == 225 and max(sparse) < 1000 * PERIOD
    rows: list[dict[str, float]] = [r for clip in data.values() for r in errors(clip)]
    assert len(rows) == 913
    assert all(r["error"] <= r["radius"] for r in rows)
    moving: list[float] = [
        r["seconds"] for r in rows if r["count"] == 46 and not r["braked"]
    ]
    assert len(moving) == 11 and max(moving) < 0.27


def frame(t: float, x: float) -> Sample[View]:
    return Sample(t, t, t, View(x, False))


def test_replay_through_drive_change_and_coast() -> None:
    a: Timeline = Timeline()
    b: Timeline = Timeline()
    model: Dynamics = experiment().motion.limits.model
    for n in range(1, 16):
        t: float = n / 10
        count: int = 59 if n < 4 else 46 if n < 8 else 0
        response: Response = Response(
            t, count, count, {0: 0.0, 46: 2.04, 59: 2.6}[count]
        )
        a.update(response, (frame(t, 100 - 150 * t),) if n <= 2 else (), model)
        b.update(
            response,
            (frame(0.2, 70), frame(0.1, 85), frame(0.2, 70)) if n == 11 else (),
            model,
        )
        if n >= 11:
            assert a.estimate == b.estimate and a.estimate is not None
            assert a.estimate.x < 0 and -10 < a.estimate.v < 0 and a.estimate.radius > 2
    assert b.duplicates == b.reordered == 1
    b.update(Response(1.6, 0, None, None), (), model)
    assert b.estimate is None
    with pytest.raises(ValueError, match="regression"):
        b.update(Response(1, 0, 0, 0), (), model)


def test_conflict_history_and_ingress_limits() -> None:
    m: Motion = experiment().motion
    q: Timeline = m.timeline
    q.update(
        Response(0.2, 0, 0, 0),
        (frame(0.1, 10), frame(0.2, 5), frame(0.2, 4)),
        m.limits.model,
    )
    assert q.estimate is None and q.quality == "conflict"
    for n in range(1, 201):
        t: float = n / 20 + 1
        q.update(
            Response(t, 0, 0, 0),
            tuple(frame(t - k / 1000, 50) for k in range(50)),
            m.limits.model,
        )
        assert len(q.frames) <= CAPACITY and len(q.history) <= CAPACITY
    assert q.dropped >= 200 * (50 - BATCH)
    q.update(Response(12, 0, 0, 0), (frame(11 - LAG, -4),), m.limits.model)
    assert q.quality == "outside history" and q.pose.x == 50


def test_recorded_timing_preserves_sources_and_gaps() -> None:
    from oasis_control.train.control import Inputs
    from oasis_control.train.delays import recorded
    from oasis_control.train.observations import Feed
    from oasis_control.train.observations import Rail
    from oasis_control.train.observations import Sample
    from oasis_control.train.observations import View
    from oasis_control.train.simulate import Plant

    p = Plant()
    p.write(0, 0)
    older = Sample(0.05, 0.1, 0.16, Feed(0, 0))
    newer = Sample(0.14, 0.15, 0.16, Feed(0, 0))
    r = Sample(0.12, 0.125, 0.13, Rail(0, 0))
    view = Sample(0.08, 0.09, 0.14, View(None, True))
    replay = recorded(
        p,
        [Inputs(0.1), Inputs(0.16, r, newer, view, feeds=(newer, older)), Inputs(0.40)],
    )
    next(replay)
    p.write(0.1, 59)
    i = next(replay)
    assert i.feed and i.feed.source == 0.14 and i.feed.value.loaded()
    assert i.feeds[1].source == 0.05 and not i.feeds[1].value.loaded()
    assert i.rail and i.rail.value.count is None and 0 < i.rail.value.volts < p.volts
    assert i.view and i.view.value.rear == 50
    assert next(replay).feed is None
