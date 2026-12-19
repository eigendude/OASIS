################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################
"""Source-time scoring and voltage-only step qualification at the Station plane."""

from __future__ import annotations

import time
from dataclasses import replace
from itertools import permutations
from math import exp

import pytest

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.commission import STATION_PLANE
from oasis_control.train.commission import configure
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Motion
from oasis_control.train.motor import MotorAdapter
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import Plant
from oasis_control.train.simulate import experiment

from .test_motor01 import setup_study
from .test_station_manager import _make_pwm_station_manager


def volts(i: Inputs, v: float) -> Inputs:
    return replace(i, rail=Sample(i.now, i.now, i.now, Rail(None, v)))


@pytest.mark.parametrize(
    "event", ["clean", "dip", "load", "unsteady", "recover", "stop"]
)
def test_completed_pair_survives_later_events(
    monkeypatch: pytest.MonkeyPatch, event: str
) -> None:
    c = experiment(plane=STATION_PLANE)
    p = Plant()
    manager, _, _ = _make_pwm_station_manager()
    writer = MotorAdapter(manager, c, frozenset(c.motion.limits.model.speeds))
    now: float = 0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    edges: list[float] = []
    for n in range(2600):
        now = n * 0.05
        i = p.advance(now)
        i = volts(i, p.volts)
        if event == "dip" and n == 2440 or event == "unsteady" and n == 2520:
            i = volts(i, 2.486)
        if event == "load" and 2518 <= n <= 2523:
            i = replace(i, feed=Sample(now, now, now, Feed(0.17, 0.12)))
        if n == 2440 and event == "recover":
            i = replace(i, endpoint=False)
        if n == 2440 and event == "stop":
            i = replace(i, stop="manual")
        if n > 2440 and event == "stop":
            edge = c.measure(i)
            if edge is not None:
                edges.append(edge)
            assert not manager.motor_duty_cycle
            continue
        d = writer.tick(i)
        if d.crossing is not None:
            edges.append(d.crossing)
        p.write(now, int(manager.motor_duty_cycle * 1023))
        if event not in ("recover", "stop") and n >= 7:
            assert p.count
        if p.count == 64:
            break
    assert edges == pytest.approx([40.57635, 80.25135, 119.92635], abs=0.00001)
    assert c.study.scored == 2 and c.study.excluded == 0
    assert all(
        lap.pwm == 59 and lap.seconds == pytest.approx(39.675) for lap in c.study.laps
    )
    if event in ("clean", "dip"):
        assert now == 126 and p.count == 64
    elif event in ("load", "unsteady"):
        assert 126 < now < 127 and p.count == 64


@pytest.mark.parametrize("crossing", [0, 1, 2])
@pytest.mark.parametrize("after", [False, True])
@pytest.mark.parametrize("delivery", ["direct", "late", "missing"])
def test_each_side_of_crossing(crossing: int, after: bool, delivery: str) -> None:
    c = experiment(plane=STATION_PLANE)
    p = Plant()
    # Last source tick before each interpolated crossing
    at: int = [811, 1605, 2398][crossing] + int(after)
    rail: Sample[Rail] | None = None
    view: Sample[View] | None = None
    for n in range(2570):
        i = p.advance(n * 0.05)
        i = volts(i, p.volts)
        if n == at:
            i = volts(i, 2.486)
            if delivery != "direct":
                rail, view = i.rail, i.view
                i = replace(i, rail=None, view=None)
        if delivery == "late" and n == at + 3:
            assert rail and view
            # Newer samples already reached the live controller
            i = replace(
                i,
                rail=replace(rail, received=i.now, done=i.now),
                history=(replace(view, received=i.now, done=i.now),),
            )
        d = c.tick(i)
        p.write(i.now, d.pwm)
        assert n < 7 or p.count
    assert c.passages.reliable == 3
    expected: int = (
        2 if delivery == "missing" else ([1, 1, 2] if after else [1, 0, 1])[crossing]
    )
    assert c.study.scored == expected


@pytest.mark.parametrize(
    "old,new,base,spike", [(59, 64, 2.713883, 2.727318), (64, 68, 2.901974, 2.915409)]
)
def test_no_credit_for_stuck_actuator(
    monkeypatch: pytest.MonkeyPatch, old: int, new: int, base: float, spike: float
) -> None:
    run = configure(setup_study(), False)
    c = run.control
    assert isinstance(c, Controller)
    manager, _, _ = _make_pwm_station_manager()
    writer = MotorAdapter(manager, c, run.counts)
    p = Plant()
    now: float = 0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    changed: int = -1
    for n in range(6800):
        now = n * 0.05
        i = p.advance(now)
        v: float = p.volts
        if p.count == old:
            v = spike if n == changed + 7 else base
        d = writer.tick(volts(i, v))
        demand: int = int(manager.motor_duty_cycle * 1023)
        if demand == new and changed < 0:
            changed = n
        p.write(now, old if demand == new else demand)
        if d.phase == "hold":
            break
    assert changed > 0 and n - changed == 11
    assert not p.count and d.reason == "response"
    assert c.study.scored == (2 if old == 59 else 4)
    assert all(lap.pwm == old for lap in c.study.laps)


@pytest.mark.parametrize(
    "mode", ["stuck", "noise", "real", "slow", "supply", "missing", "revert"]
)
def test_voltage_steps(mode: str) -> None:
    # Both directions, including separation, repeat and descent
    for old, new in permutations([55, 59, 64, 68, 72, 75], 2):
        m: Motion = experiment().motion
        m.commit(0, m.output(old))
        m.phase = "rolling"
        base: float = 0.92 * center_mv(old) / 1000
        target: float = 0.92 * center_mv(new) / 1000
        for n in range(1, 42):
            t: float = n * 0.05
            i: Inputs = Inputs(
                t,
                feed=Sample(t, t, t, Feed(0.11, 0.1)),
                authority=True,
                endpoint=True,
                clear=True,
            )
            v: float = base
            if n > 12:
                if mode == "noise" and n == 19:
                    v += 0.013435 if new > old else -0.013435
                if mode == "supply":
                    v = target + (0.035 if old > new else -0.035)
                if mode == "real" or mode == "revert" and n < 24:
                    v = target
                if mode == "slow":
                    v = target + (base - target) * exp(-(t - 0.6) / 0.14)
            if n <= 12 or mode != "missing":
                i = volts(i, v)
            d: Decision = m.step(i, old if n < 12 else new)
            if n == 12:
                assert d.pwm == new and not m.steady
            if not d.pwm:
                break
        assert all(x.applied is None for x in m.timeline.history)
        if mode in ("slow", "real", "supply"):
            assert d.pwm == new and m.steady, (mode, old, new, d)
        else:
            assert not d.pwm and d.reason == (
                "feedback" if mode == "missing" else "response"
            ), (mode, old, new, d)


@pytest.mark.parametrize("source", ["rail", "feed", "camera"])
@pytest.mark.parametrize("crossing", [0, 1, 2])
def test_missing_interval_across_crossing(source: str, crossing: int) -> None:
    c = experiment(plane=STATION_PLANE)
    p = Plant()
    at: int = [811, 1605, 2398][crossing]
    for n in range(2700):
        i = p.advance(n * 0.05)
        i = volts(i, p.volts)
        if abs(n - at) <= 12:
            if source == "camera":
                i = replace(i, view=None)
            elif source == "rail":
                i = replace(i, rail=None)
            else:
                i = replace(i, feed=None)
        d = c.tick(i)
        p.write(i.now, d.pwm)
    # Any earlier completed interval survives. No gap can earn a pair
    assert c.study.scored < 2 and c.study.target.pwm == 59
    if crossing == 2:
        assert c.study.scored == 1


@pytest.mark.parametrize("case", ["recover", "stale", "persistent", "noise"])
def test_source_gap_at_downshift(case: str) -> None:
    m: Motion = experiment().motion
    m.commit(0, m.output(59))
    m.phase = "rolling"
    for n in range(1, 47):
        now: float = n * 0.05
        i: Inputs = Inputs(
            now,
            feed=Sample(now, now, now, Feed(0.11, 0.1)),
            authority=True,
            endpoint=True,
            clear=True,
        )
        step: int = n - 12
        # The last fresh decision at +550 ms used a 220 ms old sample.
        # The next sees a new source after a 265 ms gap
        stamp: float = now
        if 6 <= step < 12:
            stamp = 0.93 if step > 6 else now
        if step == 12:
            stamp = 1.195
        if case == "stale" and step == 12:
            stamp = 0.93
        if case == "persistent" and step > 12:
            stamp = 1.195 + ((step - 12) // 5) * 0.25
        v: float = 0.92 * center_mv(59 if step < 5 else 38) / 1000
        if case == "noise" and step == 14:
            v = 2.61
        d: Decision = m.step(
            replace(i, rail=Sample(stamp, now, now, Rail(None, v))),
            59 if step < 0 else 38,
        )
        if step == 17:
            assert not m.steady
        if not d.pwm:
            break
    if case == "recover":
        assert d.pwm == 38 and m.steady
    else:
        assert not d.pwm and d.reason == (
            "feedback" if case == "stale" else "unsettled response"
        )
