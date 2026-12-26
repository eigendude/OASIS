################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Numerical, retraction and support tests for the forward control library."""

from __future__ import annotations

import math
from dataclasses import replace
from test.test_consist import fixture
from test.test_consist import rig
from typing import Any

import pytest

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section
from oasis_control.train.velocity.adapter import Adapter
from oasis_control.train.velocity.adapter import Decision
from oasis_control.train.velocity.control import MODES
from oasis_control.train.velocity.control import Controller
from oasis_control.train.velocity.control import Policy
from oasis_control.train.velocity.envelope import Preview
from oasis_control.train.velocity.epochs import Edge
from oasis_control.train.velocity.epochs import rail_mean
from oasis_control.train.velocity.epochs import timeline
from oasis_control.train.velocity.model import KEYS
from oasis_control.train.velocity.model import Profile
from oasis_control.train.velocity.observer import Fix
from oasis_control.train.velocity.observer import Forecast
from oasis_control.train.velocity.observer import Interval
from oasis_control.train.velocity.observer import Observer
from oasis_control.train.velocity.observer import Unsupported
from oasis_control.train.velocity.observer import propagate
from oasis_control.train.velocity.positioning import Support
from oasis_control.train.velocity.positioning import Window
from oasis_control.train.velocity.positioning import allocate_damping
from oasis_control.train.velocity.positioning import onset
from oasis_control.train.velocity.response import linearize


ROAD: Road = Road(1, (Section(0, 0, 0), Section(0.02, 2, 0)))
ROW: dict[str, Any] = {
    "schema": "oasis.offline.longitudinal/1",
    "motor": "test",
    "consist": "lab",
    "revision": "1",
    "powered_only": True,
    "effective_mass_normalization_kg": 1,
    "full_v": 12,
    "parameters": dict(zip(KEYS, (0.25, 1.3, 0.3, 0, 0.03, 0, 0.85))),
    "covariance_order": [KEYS[0], KEYS[1]],
    "conditional_covariance": [[0.01, 0.01], [0.01, 0.04]],
}
MODEL: Profile = Profile.parse(ROW)
PLANT: Plant = MODEL.plant(ROAD, 0.01)
P: Policy = Policy(
    tuple(range(63, 103)), 0.4, (0.3, 0.5, 0.6), (63, 86, 100), 86, 90, 85, 1e-6, 1
)
F: Fix = Fix("2", 0, 1, 0, 0, State(0.1, 0.5), (0.0001, 0.00002, 0.001), 0.02)
U: Input = Input(86)


def test_profile() -> None:
    assert MODEL.acceleration_sd(4, 0.5, 0, 0) ** 2 == pytest.approx(0.16 + 0.01 - 0.04)
    changed: dict[str, float] = dict(
        ROW["parameters"], linear_s_inv=0.3, powered_s_inv=1
    )
    split: Profile = Profile.parse(dict(ROW, parameters=changed, powered_only=False))
    assert split.plant(ROAD, 0.01).acceleration(State(0, 0.4), U) == pytest.approx(
        PLANT.acceleration(State(0, 0.4), U)
    )
    variants: list[dict[str, Any]] = [
        {"parameters": changed},
        {"conditional_covariance": [[1, 2], [2, 1]]},
        {"schema": "other"},
        {"covariance_order": ["x", "x"]},
    ]
    for invalid in variants:
        with pytest.raises(ValueError):
            Profile.parse(dict(ROW, **invalid))


def test_rewind() -> None:
    o: Observer = Observer(4, 0.25, 0.2)
    early: Fix = replace(F, provisional=True)
    assert o.update(early)
    assert not o.update(early)
    assert o.update(replace(F, sequence=1))
    later: Fix = replace(F, exposure=20, received=21)
    assert o.update(later)
    assert o.update(replace(later, state=None, sequence=1))
    assert not o.update(later)
    now: int = 100_000_000
    history: tuple[Interval, ...] = (Interval(0, now, U),)
    f: Forecast = o.predict(PLANT, now, now + 1, history, U)
    assert f.fix.exposure == 0 and not f.fix.provisional and f.fix.shared_m == 0.02
    assert f.covariance[1] > F.covariance[1]
    for bad in [
        (),
        (Interval(0, now, None),),
        (Interval(1, now, U),),
        history + history,
    ]:
        with pytest.raises(Unsupported):
            o.predict(PLANT, now, now, bad, U)
    with pytest.raises(Unsupported):
        o.predict(PLANT, now * 3, now * 3, (), U)
    assert o.update(replace(later, generation=1))
    assert not o.update(F)
    o.reset()
    with pytest.raises(Unsupported):
        o.predict(PLANT, now, now, history, U)


def test_conditional_integration() -> None:
    c: Controller = Controller("pi", PLANT, P)
    for i in range(50):
        f: Forecast = Forecast(F, State(0.1, 0.1), 0, F.covariance, (i + 1) * 400000000)
        assert c.update(f, 86, lambda t, s: 0.5).pwm == 102
    assert c.integral == 0
    with pytest.raises(Unsupported):
        c.update(f, 86, lambda t, s: 0.5)
    assert P.nearest(70.5) == 70
    assert P.lookup(0.4) == pytest.approx(74.5)


@pytest.mark.parametrize("mode", MODES)
def test_winding_and_reset(mode: str) -> None:
    c: Controller = Controller(mode, PLANT, P, MODEL.acceleration_sd)
    sequences: list[list[int]] = []
    for _ in range(2):
        c.reset()
        x: State = State(-0.05, 0.4)
        pwm: int = 86
        counts: list[int] = []
        for i in range(24):
            f: Forecast = Forecast(F, x, 0, F.covariance, (i + 1) * 400000000)
            pwm = c.update(f, pwm, lambda t, s: 0.5).pwm
            assert pwm in P.actions
            counts.append(pwm)
            x = PLANT.advance(x, Input(pwm), P.dwell)
        assert x.s > 2 * ROAD.length_m
        sequences.append(counts)
    assert sequences[0] == sequences[1]


def test_decision_replay() -> None:
    a: Adapter = Adapter(Controller("pi", PLANT, P), 0.25, 0.1, 3)
    f: Forecast = Forecast(F, State(0.1, 0.2), 0.1, F.covariance, 120000000)
    d: Decision = a.update(f, 86, 0.5)
    assert d.valid and d.saturated and d.pwm == 89 and d.replay[0] == 0
    assert not a.update(None, 89, 0.5).valid
    assert not a.update(replace(f, age_s=0.3), 89, 0.5).valid
    assert not a.update(replace(f, covariance=(0.0, 0.0, 1.0)), 89, 0.5).valid
    assert a.snapshot() == d.replay
    second: Forecast = replace(f, application=520000000, state=State(0.3, 0.49))
    expected: Decision = a.update(second, 89, 0.5)
    a.reset()
    a.restore(d.replay)
    assert expected == a.update(second, 89, 0.5)


def test_epochs() -> None:
    """100 ms additional transport and 200 ms exposure age are distinct."""
    query: int = 100_000_000
    now: int = 170_000_000
    app: int = 200_000_000
    state: State = State(0.1, 0.5)
    raw: Fix = replace(F, received=160000000, state=state)
    advanced: Fix = replace(raw, state_ns=query, state=PLANT.advance(state, U, 0.1))

    def forward(f: Fix, at: int, end: int) -> Forecast:
        return propagate(
            PLANT,
            f,
            at,
            end,
            (Interval(f.epoch, at, U),) if at > f.epoch else (),
            U,
            max_age_s=0.25,
            acceleration_sd=0.22,
        )

    x: Forecast = forward(advanced, now, app)
    assert x.history_s == pytest.approx(0.07)
    assert x.delay_s == pytest.approx(0.03)
    assert x.propagation_s == pytest.approx(0.1)
    assert x.application_age_s == pytest.approx(0.2)
    y: Forecast = forward(raw, now, app)
    assert x.state.s == pytest.approx(y.state.s, abs=1e-6)
    assert x.state.v == pytest.approx(y.state.v, abs=1e-6)
    assert forward(replace(raw, received=0), 0, 0).state == state
    # A common clock shift leaves the prediction unchanged
    shift: int = 1_798_301_000_000_000_000
    shifted: Fix = replace(
        advanced,
        exposure=shift,
        state_ns=query + shift,
        received=shift + advanced.received,
    )
    assert forward(shifted, now + shift, app + shift).state == x.state
    for future in (replace(raw, received=now + 1), replace(raw, received=now + 2)):
        with pytest.raises(Unsupported):
            forward(future, now, app)
    with pytest.raises(Unsupported):
        forward(raw, now, now - 1)
    with pytest.raises(Unsupported):
        forward(advanced, 300000000, 300000000)


def test_edge_and_rail() -> None:
    measured: Input = Input(90, 4.2)
    edge: Edge = Edge(10, 20, 24, measured)
    for fraction in (0.0, 0.5, 1.0):
        parts: tuple[Interval, ...] = timeline(0, 30, U, (edge,), fraction=fraction)
        assert parts[0].end == parts[1].start == 10 + 10 * fraction
        assert parts[-1].value == measured
    with pytest.raises(Unsupported):
        timeline(0, 23, U, (edge,))
    with pytest.raises(Unsupported):
        timeline(0, 30, U, (edge, edge))

    def step(u: Input, explicit: bool, tau: float | None) -> Input:
        return rail_mean(
            u, 12.0, initial_v=0, duration_s=0.05, tau_s=tau, explicit=explicit
        )

    assert step(measured, True, 0.05) == measured
    assert step(U, False, None) == U
    with pytest.raises(Unsupported):
        step(U, False, 0.05)
    assert step(U, True, 0.05).volts == pytest.approx(12 * 86 / 255 / math.e)


def test_resolved_consist() -> None:
    """Shared supply and per-body offsets affect control authority."""
    f: Forecast = Forecast(F, State(0.1, 0.4), 0.1, F.covariance, 100000000)
    for mode in MODES:
        with pytest.raises(Unsupported):
            Controller(mode, rig(fixture(0)), P, MODEL.acceleration_sd).update(
                f, 86, lambda t, s: 0.5
            )
    for doc in (
        fixture(),
        fixture(2),
        fixture(2, payload=0.2),
        fixture(2, open_last=True),
    ):
        plant: Plant = rig(doc)
        response = linearize(plant, f.state, 63, 102)
        kp, ki = response.gains(1.0, 0.5)
        assert kp > ki > 0
        assert response.gain * 39 == pytest.approx(
            plant.acceleration(f.state, Input(102))
            - plant.acceleration(f.state, Input(63))
        )
        c: Controller = Controller("mpc", plant, replace(P, kp=kp, ki=ki))
        assert c.update(f, 86, lambda t, s: 0.5).pwm in P.actions


def test_preview() -> None:
    falling: Plant = replace(
        PLANT, road=Road(2, (Section(0, 0, 0), Section(-0.045, 0, 0)))
    )
    f: Forecast = Forecast(F, State(0.79, 0.5), 0.05, F.covariance, 100_000_000)
    baseline: Adapter = Adapter(Controller("force", falling, P), 0.25, 0.12, 7)
    a: Preview = Preview(
        Controller("force", falling, P),
        0.25,
        0.12,
        7,
        visit_s=0.45,
        visits=3,
        margin_m_s=0.02,
    )
    assert not a.update(None, 86, 0.5).valid
    first: Decision = baseline.update(f, 86, 0.5)
    capped: Decision = a.update(f, 86, 0.5)
    assert first.pwm and capped.pwm and 79 <= capped.pwm < first.pwm
    assert capped.saturated and capped.replay[0] == 0
    assert capped.reason == "preview exceeded"
    a.reset()
    assert a.update(f, 86, 0.5) == capped
    with pytest.raises(ValueError):
        Preview(a.controller, 0.25, 0.12, 7, visit_s=0.45, visits=5, margin_m_s=0.02)


def test_lift_onset_window() -> None:
    w = Window(
        "flying",
        0,
        (-0.1, 0.15),
        0.12,
        0.5,
        0.12,
        settle_s=0.4,
        history_pwm=86,
        history_s=0.3,
    )
    assert w.ahead(1.09, 1).bounds() == pytest.approx((0.9, 1.12))
    assert w.ahead(1.13, 1).rear_m == 2
    assert w.ahead(-0.5, 1) == w
    with pytest.raises(ValueError):
        w.ahead(0, 0.2)
    with pytest.raises(ValueError):
        replace(w, mode="standing")
    with pytest.raises(ValueError):
        replace(w, history_s=math.nan)
    now = Forecast(F, State(0.99, 0.5), 0.05, F.covariance, 50_000_000)
    h = Support(U, 0.31, 0.42, False, False, True)
    result = onset(PLANT, w.ahead(0.99, 1), h, now, (0.01, 0.05))
    assert not result.reasons
    assert result.states[1] == PLANT.advance(now.state, U, 0.03)
    assert "position" in w.errors(State(0.1, 0.5), 0, pad_m=0.03)
    assert "acceleration" in replace(w, acceleration_m_s2=0.2).errors(State(0, 0.5), 0)
    with pytest.raises(ValueError):
        onset(PLANT, w, h, replace(now, application=60_000_000), (0.01, 0.05))
    with pytest.raises(ValueError):
        onset(PLANT, w, h, now, (0.05, 0.01))
    bad = Support(Input(70), 0.1, 0.2, False, False, False, True)
    refusal = onset(PLANT, w, bad, now, (0.0, 0.0))
    assert not refusal.states
    assert refusal.reasons == (
        "interrupted",
        "optical support",
        "preceding count",
        "preceding duration",
        "settling",
    )


def test_supported_departure() -> None:
    w = Window("standing", 0.1, (0, 0.2), 0.08, 0, 0.01)
    h = Support(Input(0), 1, 1, True, True, True)
    assert not h.reasons(w)
    for missing in (
        replace(h, confirmed=U),
        replace(h, zero_verified=False),
        replace(h, rest_verified=False),
    ):
        assert missing.reasons(w) == ("unverified rest",)
    assert h.reasons(replace(w, mode="opportunistic", speed_m_s=0.5)) == (
        "missing powered history",
    )
    x = State(0.6, 0.4)
    loss = allocate_damping(PLANT, 0.5)
    assert PLANT.acceleration(x, U) == pytest.approx(loss.acceleration(x, U))
    assert PLANT.acceleration(x, Input(0)) > loss.acceleration(x, Input(0))
    with pytest.raises(ValueError):
        allocate_damping(loss, 0.8)
    with pytest.raises(ValueError):
        allocate_damping(PLANT, -0.1)
