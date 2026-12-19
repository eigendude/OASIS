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

from oasis_control.train import track
from oasis_control.train.commission import configure
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.simulate import LENGTH
from oasis_control.train.simulate import Plant


def profile() -> dict[str, Any]:
    return {
        "motor": "01",
        "conditions": "test",
        "evidence": "synthetic",
        "valid_until": 4e9,
        "mode": "motion",
        "counts": [59, 38, 46],
        "start": 59,
        "max_volts": 3.7,
        "max_amps": 0.35,
        "suspect_a": 0.16,
        "seconds": 450,
        "max_a2_s": 12,
        "exposure": 6.2,
        "breakaway": 3.1,
        "circuit": {"59": [30, 50, 1.6]},
        "position": {
            "59": {
                "delay": 0.22,
                "visible_to": -100,
                "loss": 0.55,
                "clear_to": -255,
                "max_speed": 202,
                "tolerance": 9,
                "acceleration": 0.5,
                "brake": 0.098,
                "drift": 0.25,
                "coast_spread": 0.04,
                "verify": 3,
            }
        },
        "speeds": {"38": 16, "46": 105, "59": 164},
        "acceleration": 0.5,
        "drift": 0.25,
        "parking": {
            "approach": 46,
            "crawl": 38,
            "brake": 0.12,
            "coast_spread": 0.04,
            "return_drive": True,
            "goal": 50,
            "tolerance": 15,
            "verify": 5,
            "approach_budget": 440,
        },
    }


@pytest.mark.parametrize(
    "mode,amount",
    [
        ("lap", 1),
        ("lap", 2),
        ("return", 0),
        ("park", 0),
        ("drive", 4),
        ("move", 10),
        ("accelerate", 20),
        ("move", 50),
        ("move", 100),
    ],
)
@pytest.mark.parametrize("lag", [0, 0.05, 0.1, 0.5, 1.5])
def test_physical_objective(mode: str, amount: int, lag: float) -> None:
    p = Plant()
    params = profile()
    if amount == 10:
        params["position"]["59"]["tolerance"] = 6
    a = configure(params, False, mode=mode, amount=amount).control
    pending: list[Sample[View]] = []
    for k in range(9200):
        now = k * 0.05
        i = p.advance(now)
        delay = 0 if now < 0.5 else lag
        assert i.view and i.rail
        if k % 4 != 2:
            pending.append(replace(i.view, received=now + delay, done=now + delay))
        frames = tuple(f for f in pending if (f.done or 0) <= now)
        pending = [f for f in pending if (f.done or 0) > now]
        i = replace(
            i, rail=replace(i.rail, value=Rail(None, p.volts)), view=None, views=frames
        )
        d = a.tick(i)
        p.write(now, d.pwm)
        if d.phase in ("hold", "parked"):
            break
    assert not p.count
    travel = p.distance + 50
    if mode == "lap":
        assert d.reason == "circuit complete" and abs(travel - amount * LENGTH) < 2
    elif mode == "return":
        assert d.reason == "observed return" and (travel < LENGTH) == (lag < 0.5)
    elif mode == "drive":
        assert (
            d.reason == "duration reached"
            and now - a.motion.started == pytest.approx(amount)
        )
    elif mode == "park":
        assert d.phase == "parked" and abs(travel - LENGTH) < 15
    elif lag > 0.22 and amount >= 50:
        assert d.reason == "lost positioning feedback"
    elif d.reason == "distance outside tolerance":
        assert abs(travel - amount) > params["position"]["59"]["tolerance"] - 4
    else:
        assert (
            d.reason == "distance verified"
            and abs(travel - amount) <= params["position"]["59"]["tolerance"] - 4
        )


@pytest.mark.parametrize(
    "mode", ["check", "lap", "return", "drive", "move", "accelerate", "park", "study"]
)
def test_at_every_phase(mode: str) -> None:
    from .test_motor01 import setup_check
    from .test_motor01 import setup_study

    data = (
        setup_check()
        if mode == "check"
        else setup_study() if mode == "study" else profile()
    )
    run = configure(
        data,
        mode == "check",
        mode=mode,
        amount={"drive": 5, "move": 50, "accelerate": 50, "lap": 1}.get(mode, 0),
    )
    p = Plant()
    from copy import deepcopy

    phases: set[str] = set()
    for k in range(3000):
        i = p.advance(k * 0.05)
        d = run.control.tick(i)
        p.write(i.now, d.pwm)
        if d.phase not in phases:
            phases.add(d.phase)
            test = deepcopy(run.control)
            stop = test.tick(replace(i, now=i.now + 0.01, stop="E-stop"))
            assert not stop.pwm and stop.phase in ("hold", "parked")
        if d.phase in ("parked", "hold"):
            break
    assert "launch" in phases


def test_profile_scope() -> None:
    data = profile()
    for n in range(1, 10):
        data["motor"] = motor = f"{n:02d}"
        configure(data, False, mode="lap", amount=1, motor=motor)
    with pytest.raises(ValueError):
        configure(data, False, mode="lap", amount=1)
    for amount in (0, 1.5, 999):
        with pytest.raises(ValueError):
            configure(profile(), False, mode="lap", amount=amount)
    with pytest.raises(ValueError):
        configure(profile(), False, mode="return", pwm=38)


@pytest.mark.parametrize("seed", range(9))
@pytest.mark.parametrize("x", [50, 66.01])
def test_persistent_route(monkeypatch: pytest.MonkeyPatch, seed: int, x: float) -> None:
    import time

    from oasis_control.train.objective import Objective
    from oasis_control.train.replay import detect_crossings
    from oasis_control.train.simulate import SECONDS

    from .test_kid_mode import _make_station_input
    from .test_station_manager import _make_pwm_station_manager

    station, _, _ = _make_station_input(commissioning=True)
    manager, _, _ = _make_pwm_station_manager()
    station._station_manager = manager
    p = Plant(
        distance=-x,
        length=track.LENGTH,
        gain=0.94 + seed * 0.015,
        inertia=0.32 + 0.04 * seed,
        brake=0.1 + 0.005 * seed,
    )
    params = profile()
    params["motor"] = motor = f"{seed + 1:02d}"
    params["speeds"] = {
        str(n): track.LENGTH / SECONDS[n] * p.gain for n in (59, 46, 38)
    }
    params["acceleration"] = p.inertia
    params["parking"]["brake"] = p.brake
    pending: list[Sample[View]] = []
    k: int = 0
    now: float = 0
    exposure: float = 0
    archive: list[tuple[float, int, float]] = []
    monkeypatch.setattr(time, "monotonic", lambda: now)
    for laps in (0, 1, 1, 3, 0, 1):
        base: float = p.distance
        seen: list[Sample[View]] = []
        r = configure(params, False, mode="lap", amount=max(1, laps), motor=motor)
        a = r.control
        assert isinstance(a, Objective)
        if laps:
            station.begin_study(a, r.counts)
        lag: float = (0, 0.2, 0.5, 1.5)[seed % 4]
        for j in range(9200 if laps else 52):
            k += 1
            # Include alternating callback delays on the second origin
            tick = k * 0.05 + ((0, 0.02, 0.01, 0)[k % 4] if x > 50 else 0)
            dt, now = tick - now, tick
            i = p.advance(now)
            assert i.view and i.rail and i.feed
            delay: float = lag + 0.1 * (k % 7 == 0)
            if k % 4 != 2:
                pending.append(replace(i.view, received=now + delay, done=now + delay))
            frames = tuple(f for f in pending if (f.done or 0) <= now)
            pending = [f for f in pending if (f.done or 0) > now]
            seen.extend(frames)
            exposure += dt * max(i.feed.value.station, i.feed.value.far) ** 2
            archive.append((now, p.count, exposure))
            if not laps:
                assert not station.studying and not p.count
                continue
            noise: float = 0.013435 * ((k % 3) - 1) if p.count else 0
            d = station.step_study(
                replace(
                    i,
                    # Restore the connection after rest is already known.
                    # The writer must send a fresh zero before launch
                    endpoint=j >= 20 or seed % 2 == 1,
                    rail=replace(i.rail, value=Rail(None, p.volts + noise)),
                    view=None,
                    views=frames,
                )
            )
            if j <= 20 and seed % 2 == 0:
                assert not manager.motor_duty_cycle
            p.write(now, int(manager.motor_duty_cycle * 1023))
            if not station.studying:
                break
        if laps:
            assert d.phase == "parked", (d, seed, x, laps, p.distance - base)
            assert a.detector
            closed = detect_crossings(
                seen, a.detector.plane, (a.motion.started,), spatial=True
            )
            assert a.circuits == laps == len(closed)
            assert a.last_edge == closed[-1][0]
            rear = track.LENGTH / 2 - (p.distance + track.LENGTH / 2) % track.LENGTH
            assert abs(rear - 50) < 3
            assert a.origin is not None
            assert p.distance - base == pytest.approx(
                track.travel(laps, a.origin, rear), abs=0.1
            )
            assert abs(p.distance - base - laps * track.LENGTH) < (
                18 if x > 50 and base < 0 else 4
            )
            assert p.speed < 0.1 and p.volts < 0.05 and not p.count
            assert a.motion.zero and a.motion.pose.still()
            station.require_neutral()
            assert a.motion.pose.x is not None
            a.plan(a.motion.pose.x)
    assert archive[-1][2] > archive[52][2] > 0


def test_incompatible_finish_and_explicit_through() -> None:
    from oasis_control.train.objective import Objective

    for through in (False, True):
        c = configure(profile(), False, mode="lap", amount=1, through=through).control
        assert isinstance(c, Objective)
        p = Plant(distance=-36)
        for n in range(1300):
            d = c.tick(p.advance(n * 0.05))
            p.write(n * 0.05, d.pwm)
            if d.phase == "hold":
                break
        assert not p.count
        if through:
            assert d.reason == "circuit complete" and p.distance + 36 >= LENGTH
        else:
            assert d.reason == "no forward finish in parking band" and p.distance == -36
    params = profile()
    params["parking"]["return_drive"] = False
    with pytest.raises(ValueError):
        configure(params, False, mode="lap", amount=1, through=True)


def test_pair_parks_without_higher_settings() -> None:
    from oasis_control.train.commission import STATION_PLANE
    from oasis_control.train.control import Controller
    from oasis_control.train.motor01 import Study
    from oasis_control.train.replay import reconstruct

    params = profile()
    params.update(mode="study", loaded=59, retry_budget=2, ladder=[[59, 30, 50, 0.25]])
    c = configure(params, False, mode="pair").control
    assert isinstance(c, Controller)
    p = Plant()
    rows = []
    for n in range(9000):
        i = p.advance(n * 0.05)
        assert i.rail
        i = replace(i, rail=replace(i.rail, value=Rail(None, p.volts)))
        d = c.tick(i)
        rows.append((i, d.pwm))
        p.write(i.now, d.pwm)
        if d.phase in ("hold", "parked"):
            break
    assert d.phase == "parked" and not p.count
    assert c.study.scored == 2 and c.passages.reliable == 3
    assert list(c.study.laps) == reconstruct(
        rows, Study(c.study.settings), 0.35, STATION_PLANE
    )


def test_missing_terminal_view_never_adds_a_circuit() -> None:
    from oasis_control.train.objective import Objective

    c = configure(profile(), False, mode="lap", amount=1).control
    assert isinstance(c, Objective)
    p = Plant()
    for k in range(7500):
        i = p.advance(k * 0.05, "camera" if p.distance > LENGTH - 95 else "")
        d = c.tick(i)
        p.write(i.now, d.pwm)
        if d.phase == "hold":
            break
    assert d.phase == "hold" and not c.circuits and not p.count
    assert p.distance < 2 * LENGTH - 50


def test_forward_chainage() -> None:
    assert len(track.PIECES) == 78 and track.PIECES.count("S") == 46
    assert [track.JOINTS[n] for n in (0, 1, 30, 40, 52, 56, 68, 78)] == pytest.approx(
        [0, 128, 3840, 5096.637061, 6623.291886, 7125.946711, 8652.601535, 9909.238597],
        abs=0.000001,
        rel=0,
    )
    assert track.chainage(0, 40) == track.LENGTH - 40
    assert track.chainage(track.LENGTH, 0) == 0
    assert track.travel(1, 50, 51) == track.LENGTH - 1


@pytest.mark.parametrize("mode", ["lap", "pair"])
@pytest.mark.parametrize(
    "loss", [*range(8), "offline", "zero", "reordered", "late", "restart", "timeout"]
)
def test_launch_after_writer_recovery(
    monkeypatch: pytest.MonkeyPatch, mode: str, loss: int | str
) -> None:
    import time

    from oasis_control.train.control import Controller
    from oasis_control.train.motor import MotorAdapter

    from .test_station_manager import _make_pwm_station_manager

    params = profile()
    if mode == "pair":
        params.update(
            mode="study", loaded=59, retry_budget=2, ladder=[[59, 30, 50, 0.25]]
        )

    manager, _, _ = _make_pwm_station_manager()

    def fresh() -> MotorAdapter:
        r = configure(params, False, mode=mode, amount=1 if mode == "lap" else 0)
        return MotorAdapter(manager, r.control, r.counts)

    writer = fresh()
    plant = Plant()
    issued = 0.0
    now = 0.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    rejected = False
    for k in range(6000):
        now = k * 0.05 + (0.101 if loss == "late" and k > 7 else 0)
        i = plant.advance(now)
        if loss == "restart" and k == 7:
            writer.stop()
            writer = fresh()
        if loss == k or (loss == "offline" and k < 20):
            i = replace(i, endpoint=False)
        if loss == "timeout" and k < 60:
            i = replace(i, authority=False)
        if loss == "zero" and k < 20:
            i = replace(i, rail=None)
        elif loss == "reordered" and 2 <= k < 20:
            i = replace(i, rail=Sample(0.05 if k % 2 else 0.0, now, now, Rail(None, 0)))
        elif i.rail:
            i = replace(i, rail=replace(i.rail, value=Rail(None, plant.volts)))
        if loss == "late" and k == 7:
            now += 0.101
        d = writer.tick(i)
        m = writer.motion
        plant.write(now, int(manager.motor_duty_cycle * 1023))
        assert d.pwm == plant.count
        rejected |= bool(d.proposed and not d.pwm)
        if not issued:
            if d.pwm:
                issued = now
                assert writer.armed_at is not None and writer.armed_at < now
                assert d.sent_at == m.started == now
                if loss in ("offline", "zero", "reordered"):
                    assert now >= 1
            else:
                assert m.started == 0 and not m.retry and not m.pwm
                if isinstance(writer.controller, Controller):
                    assert not writer.controller.measurements.history.demand
        assert not m.retry and not m.energy
        if d.phase in ("hold", "parked"):
            break
    assert rejected == (loss == "late")
    assert d.phase == "parked" and not plant.count and m.zero and m.pose.still()
    c = writer.controller
    if isinstance(c, Controller):
        assert c.study.scored == 2 and c.passages.reliable == 3
    else:
        assert c.circuits == 1 and abs(plant.distance + 50 - LENGTH) < 2


@pytest.mark.parametrize("mode", ["lap", "pair"])
def test_loss_after_dispatch(monkeypatch: pytest.MonkeyPatch, mode: str) -> None:
    import time

    from oasis_control.train.control import Controller
    from oasis_control.train.motor import MotorAdapter

    from .test_station_manager import _make_pwm_station_manager

    params = profile()
    if mode == "pair":
        params.update(
            mode="study", loaded=59, retry_budget=2, ladder=[[59, 30, 50, 0.25]]
        )
    run = configure(params, False, mode=mode, amount=1 if mode == "lap" else 0)
    manager, _, _ = _make_pwm_station_manager()
    writer = MotorAdapter(manager, run.control, run.counts)
    p = Plant()
    now = 0.0
    monkeypatch.setattr(time, "monotonic", lambda: now)
    for k in range(6000):
        now = k * 0.05
        d = writer.tick(p.advance(now, "endpoint" if k == 300 else ""))
        p.write(now, int(manager.motor_duty_cycle * 1023))
        if k == 299:
            assert p.count and writer.motion.departed
        if k == 300:
            assert not p.count and writer.motion.retry
        if d.phase in ("hold", "parked"):
            break
    assert not p.count
    if isinstance(run.control, Controller):
        assert d.phase == "parked" and run.control.study.scored == 2
        assert 0 < writer.motion.energy < 2
    else:
        assert d.phase == "hold" and d.reason == "endpoint" and not run.control.circuits


@pytest.mark.parametrize("mode", ["lap", "pair"])
def test_measured_terminal_transition(mode: str) -> None:
    from oasis_control.train.control import Controller
    from oasis_control.train.simulate import SECONDS

    params: dict[str, Any] = profile()
    if mode == "pair":
        params.update(
            mode="study", loaded=59, retry_budget=2, ladder=[[59, 39, 45, 0.25]]
        )
    params["speeds"] = {str(n): track.LENGTH / SECONDS[n] for n in (38, 46, 59)}
    params["parking"]["transition"] = {"59": [240, 170]}
    params["circuit"]["59"] = [39, 45, 1.6]
    c = configure(params, False, mode=mode, amount=int(mode == "lap")).control
    p = Plant(length=track.LENGTH)
    first: float | None = None
    for k in range(5000):
        now: float = k * 0.05
        d = c.tick(p.advance(now))
        if d.pwm == 38 and first is None:
            first = now
        p.write(now, d.pwm)
        if d.phase in ("hold", "parked"):
            break
    assert d.phase == "parked" and c.motion.pose.still() and first
    assert now - first < 29
    if isinstance(c, Controller):
        assert c.study.scored == 2 and c.passages.reliable == 3
    else:
        assert c.circuits == 1 and first > 37 and now < 67


def test_pair_requires_a_complete_return_and_park() -> None:
    data: dict[str, Any] = profile()
    data.update(
        mode="study",
        ladder=[[59, 35, 45, 0.8]],
        max_amps=1,
        max_a2_s=240,
        suspect_a=0.6,
        breakaway=2.5,
        exposure=20,
        reserve=0.5,
        speeds={"38": 80, "46": 110, "59": 250},
        acceleration=0.3,
        drift=0.02,
        loaded=59,
        retry_budget=0.05,
        seconds=240,
    )
    data["parking"].update(
        brake=0.08, coast_spread=0.01, tolerance=12, verify=4, approach_budget=70
    )
    for seconds in (10, 60, 70, 70.5, 135, 180):
        with pytest.raises(ValueError):
            configure(dict(data, seconds=seconds), False, mode="pair")
    run = configure(data, False, mode="pair")
    assert 180 < run.completion < 240
    assert run.fits(1, 0)
    assert not run.fits(240 - run.completion, 0)
    assert not run.fits(0, 240 - run.load)
    run.motion.retry = True
    assert not run.fits(0, 0)
    for changes in (
        {"max_a2_s": 1},
        {"reserve": 40},
        {"breakaway": 21},
        {"parking": dict(data["parking"], approach_budget=5)},
        {"parking": dict(data["parking"], verify=45)},
        {"parking": dict(data["parking"], brake=1)},
    ):
        with pytest.raises(ValueError):
            configure(dict(data, **changes), False, mode="pair")
    data.pop("retry_budget")
    data.pop("loaded")
    fresh = configure(data, False, mode="pair")
    assert fresh.fits(0, 0)
    fresh.motion.retry = True
    assert not fresh.fits(0, 0)


@pytest.mark.parametrize("mode", ["move", "accelerate"])
def test_contained_move_before_learning_warning(mode: str) -> None:
    params: dict[str, Any] = dict(profile(), seconds=5, exposure=5)
    for key in ("suspect_a", "parking", "circuit", "speeds"):
        del params[key]
    configure(params, False, mode=mode, amount=20)
    with pytest.raises(ValueError):
        configure(dict(params, exposure=4), False, mode=mode, amount=20)
    with pytest.raises(ValueError, match="suspect_a"):
        configure(params, False, mode="return")


@pytest.mark.parametrize("missing", [True, False])
def test_timed_probe_never_rolls_blind(missing: bool) -> None:
    from .test_motor01 import setup_check

    p: Plant = Plant()
    probe = configure(setup_check(), True, amount=2).control
    for k in range(40):
        i = p.advance(k * 0.05)
        if probe.motion.started:
            assert i.view
            i = replace(
                i, view=None if missing else replace(i.view, value=View(None, True))
            )
        d = probe.tick(i)
        p.write(i.now, d.pwm)
        if d.phase == "hold":
            break
    assert 0 < probe.motion.started < i.now and not p.count
    assert d.reason == "lost check visibility"
