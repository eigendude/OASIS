################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Progress, independent ordering and non-aliasing checks."""

from __future__ import annotations

from dataclasses import replace
from typing import Any

import pytest

from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.delays import trial
from oasis_control.train.estimate import LAG
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import DEPTH
from oasis_control.train.passages import EXTENDED
from oasis_control.train.passages import HISTORY
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane
from oasis_control.train.passages import Progress
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment


def point(t: float, x: float | None, delay: float = 0) -> Sample[View]:
    return Sample(t, t + delay, t + delay, View(x, x is None))


def test_late_and_reordered() -> None:
    p: Passages = Passages()
    assert p.update(0.2, 0, (point(0.1, None), point(0.2, None))) is None
    late: Sample[View] = point(1, 35, LAG + 1)
    assert p.update(1.4, 0, (point(1.4, -35),)) is None
    assert p.update(6, 0, (late, late)) is None
    assert p.update(7.5, 0, ()) == pytest.approx(1.2)
    assert p.reliable == 1
    assert p.update(8, 0, (late,)) is None
    assert p.lost["late"] == 1
    p.lag = EXTENDED
    assert p.update(8.5, 0, (late,)) is None
    assert p.lost["late"] == 2


def test_sign_uncertainty_and_conflicts() -> None:
    for x, valid in [(110, True), (55, False)]:
        p: Passages = Passages()
        frames: tuple[Sample[View], ...] = (
            point(0.1, None),
            point(0.2, None),
            point(0.4, x),
            point(0.6, -1),
            point(1.25, -x),
        )
        assert p.update(1.25, 0, frames) is None
        hit: float | None = p.update(HISTORY + 1.3, 0, ())
        assert (hit is not None) == valid
        assert p.rejected["timestamp uncertainty"] == int(not valid)
    for bad in [
        (point(0.5, 51), point(0.5, 55)),
        (point(0.5, 60),),
        (Sample(0.5, 0.5, 0.5, View(None, None)),),
    ]:
        p = Passages()
        p.update(
            1,
            0,
            (point(0.1, None), point(0.2, None), point(0.4, 50), *bad, point(0.8, -40)),
        )
        assert p.update(8, 0, ()) is None and not p.reliable
        assert sum(p.rejected.values()) == 1


def test_capacity_and_fresh_launch() -> None:
    p: Passages = Passages()
    for n in range(DEPTH + 1):
        p.update(2, 0, (point(n / 1000, None),))
    assert not p.pending and p.lost["capacity"] == 1
    p.update(3, 0, (point(2.1, None), point(2.2, None), point(2.4, 55)))
    assert p.update(3, 2.5, (point(2.8, -40),)) is None
    assert p.update(10, 2.5, ()) is None


def test_isolated_laps_cannot_renew_effort() -> None:
    p: Progress = Progress()
    for n in range(7):
        expired: bool = p.step(n * 40, 0.05, 160, 40, 1 + n % 2, False)
        assert not expired
    assert p.focus and p.advanced == 40 and p.nominal_mm > 0
    assert p.step(248, 0.05, 160, 40, 2, False)
    s = experiment().study
    for t in (0, 39, 117, 156):
        s.window.add(2.6, Feed(0.1, 0.11))
        s.cross(t, 0.02)
    assert s.scored == 2 and s.streak == 1
    assert s.exclusions["outside single lap"] == 1
    assert s.laps[-1].uncertainty == pytest.approx(0.04)


@pytest.mark.parametrize("park", [False, True])
def test_no_passages_end_at_latched_zero(park: bool) -> None:
    c = experiment()
    p: Plant = Plant()
    if park:
        c.study.stage = "park"
        c.motion.limits = replace(c.motion.limits, approach_budget=55)
    for n in range(6000):
        i: Inputs = p.advance(n * 0.05, "camera" if n > 20 else "")
        d: Decision = c.tick(i)
        p.write(i.now, d.pwm)
        if d.phase == "hold":
            break
    assert not d.pwm and d.reason.startswith("progress")
    assert c.progress.timed_out and c.progress.nominal_mm > 0
    assert c.tick(p.advance(i.now + 0.05)).phase == "hold"


def test_history_only_after_motion_deadline() -> None:
    c = experiment()
    p: Plant = Plant()
    frames: list[Sample[View]] = []
    for n in range(2700):
        i: Inputs = p.advance(n * 0.05)
        if n > 40 and i.view:
            frames.append(i.view)
            history: tuple[Sample[View], ...] = ()
            if len(frames) > 100:
                f: Sample[View] = frames.pop(0)
                history = (Sample(f.source, i.now, i.now, f.value),)
            i = replace(i, view=None, history=history)
        d: Decision = c.tick(i)
        p.write(i.now, d.pwm)
        if n > 40:
            assert d.pwm
    assert c.study.scored == 2 and c.study.target.pwm == 64
    assert c.passages.reliable == 3
    assert c.motion.timeline.estimate is None


def test_reacquire_after_unresolved_entry() -> None:
    p: Passages = Passages()
    blind: Sample[View] = Sample(1.3, 1.3, 1.3, View(None, False))
    p.update(
        2,
        0,
        (
            point(0.1, None),
            point(0.9, None),
            point(1.2, 112),
            blind,
            point(1.5, 50),
            point(1.9, -30),
        ),
    )
    assert p.update(8, 0, ()) == pytest.approx(1.75)
    assert p.reliable == 1 and not p.rejected


def test_fixed_plane_requires_supported_approach() -> None:
    with pytest.raises(ValueError):
        Plane(40, 40, 120)
    p: Passages = Passages(Plane(40, 105, 120))
    p.update(
        1, 0, (point(0.1, None), point(0.2, None), point(0.4, 113), point(0.8, 25))
    )
    assert p.update(8, 0, ()) is None and p.rejected["outside calibrated entry"] == 1
    p.update(
        9,
        0,
        (
            point(8.1, None),
            point(8.2, None),
            point(8.3, 113),
            point(8.4, 70),
            point(8.6, 10),
        ),
    )
    assert p.update(15, 0, ()) == pytest.approx(8.5)


def test_shared_reader_on_short_departure() -> None:
    # At 12 Hz alternate prompt and delayed delivery. Preserve the full
    # fixed-plane bracket across batches without changing live geometry
    schedule: tuple[tuple[float, float], ...] = ((1 / 12, 0.35), (1 / 12, 0.15))
    result: dict[str, Any] = trial(
        "shared", schedule, plane=Plane(40, 105, 120), departure_mm=25
    )
    assert result["phase"] == "parked"
    assert result["laps"] == 16 and not result["bad_scores"]
    assert not result["stops"] and result["elapsed"] < 867 * 1.25
