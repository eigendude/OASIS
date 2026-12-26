################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Analytic controls for forward travel, axle loads and terminal coasting."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from oasis_control.train.longitudinal import OFF
from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Motor
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.prediction import Plan
from oasis_control.train.prediction import Scenario
from oasis_control.train.prediction import stops
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section
from oasis_control.train.rail_load import axle_load


def test_invalid_gravity_stop() -> None:
    downhill: Road = Road(4, (Section(-0.2, 0, 0),))
    assert replace(MODEL, road=downhill).coast(ZERO, 1) is None


FLAT: Road = Road(4, (Section(0, 0, 0),))
ZERO: State = State(0, 0)
MODEL: Plant = Plant(
    (Motor(0.5, 0),), Vehicle(1, 0, 0.5, 0.1, 0, 0, 0), FLAT, 10, 0.007
)


def test_start_and_stop() -> None:
    assert MODEL.advance(ZERO, Input(100, 1.1), 0.8) == ZERO
    x: State = MODEL.advance(ZERO, Input(100, 3), 1)
    assert x.v == pytest.approx(1)
    assert x.s == pytest.approx(0.5)
    assert MODEL.coast(x, 1) is None
    assert MODEL.coast(x, 3) == pytest.approx(1.5)
    assert MODEL.advance(x, OFF, 3).v == 0
    assert MODEL.advance(x, Input(90, 4, 0), 0.09) == MODEL.advance(x, OFF, 0.09)
    assert MODEL.advance(x, Input(90, 4), 0.09).v > x.v
    assert MODEL.advance(x, Input(0, 5), 0.09) == MODEL.advance(x, OFF, 0.09)


def test_force_balance() -> None:
    # m_eff=2 kg, translating mass=1 kg, two identical drives
    model: Plant = replace(
        MODEL,
        motors=(Motor(0.5, 0.3),) * 2,
        car=Vehicle(1, 1, 0.5, 0, 0.1, 0.2, 0.3),
        road=Road(4, (Section(0.1, 2, 0.2),)),
        gravity=10,
    )
    assert model.acceleration(State(0, 1), Input(255)) == pytest.approx(
        (10 - 0.6 - 0.5 - 0.1 - 0.2 - 0.6 - 0.2 - 1) / 2
    )
    isolated: Plant = replace(model, motors=(Motor(0.5, 0.3), Motor(0.5, 0.3, 0)))
    assert model.acceleration(State(0, 1), Input(255, 4, 0.5)) == pytest.approx(
        isolated.acceleration(State(0, 1), Input(255, 4))
    )


def test_t0_loads() -> None:
    from oasis_perception.train.track import Track

    t: Track = Track(
        Path(__file__).resolve().parents[2] / "oasis_perception_py/config/track.npz"
    )
    r: Road = axle_load(t.along, t.turn, t.contacts, spacing_mm=0.5)
    assert r.length_m == pytest.approx(9.909238596594932)
    assert r.at(0.001).slope == pytest.approx(0.5 * 6.4 / math.hypot(128, 6.4))
    assert r.at(0.131).slope == pytest.approx(-r.at(0.001).slope)
    assert r.at(0.01).curvature == 0
    assert r.at(3.75).curvature == pytest.approx(0.5 / 0.32)
    assert r.at(3.95).curvature == pytest.approx(1 / 0.32)
    assert r.at(-0.002) == r.at(r.length_m - 0.002)
    seam: np.ndarray = np.zeros(78)
    seam[0] = 0.8
    with_seam: Road = axle_load(
        t.along, t.turn, t.contacts, spacing_mm=1, seam_n=seam, half_width_mm=10
    )
    assert with_seam.at(0).seam_n == pytest.approx(0.4)
    assert with_seam.at(0.03).seam_n == 0


def test_delay_and_uncertainty() -> None:
    x: State = State(0, 1)
    u: Input = Input(63, 3)
    case: Scenario = Scenario(MODEL, x, ((u, 0.03), (u, 0.07)))
    assert case.predicted().v == pytest.approx(1.1)
    values: tuple[float | None, ...] = stops([case, replace(case, history=())], 3)
    assert values == pytest.approx((0.105 + 1.21, 1.0))
    assert stops([case], 1) == (None,)


def test_planning() -> None:
    p: Plan = Plan(
        lambda s: 0.3 if s > 1 else 0.6, tuple(range(20, 90)), 0.4, 1, 1, 1, 3
    )
    assert p.target(ZERO) == pytest.approx(0.4)
    assert p.target(State(1, 0.3)) == pytest.approx(0.3)
    assert p.feedforward(MODEL, ZERO) > p.feedforward(MODEL, State(0, 0.6))
    case: Scenario = Scenario(MODEL, State(0.95, 0.3), ())
    for mpc in (True, False):
        assert replace(p, goal=1).choose(case, predictive=mpc) == 0
        assert p.choose(case, predictive=mpc) in p.actions


def test_invalid() -> None:
    with pytest.raises(ValueError):
        Input(-1)
    with pytest.raises(ValueError):
        Input(1, pickup=math.nan)
    with pytest.raises(ValueError):
        State(1, -0.01)
    with pytest.raises(ValueError):
        MODEL.advance(ZERO, OFF, math.inf)
    with pytest.raises(ValueError):
        replace(MODEL, step_s=0)
    with pytest.raises(ValueError):
        Plan(lambda s: 1, (0,), 0.4, 1, 1, 0, 1)


def test_terminal_choice_and_program_roundtrip() -> None:
    from oasis_control.train.trajectory import decode
    from oasis_control.train.trajectory import encode

    model: Plant = replace(MODEL, full_v=5)
    case: Scenario = Scenario(model, State(0, 0.3), ())
    end: float | None = model.coast(model.advance(case.observed, Input(83), 0.4), 3)
    assert end is not None
    plan: Plan = Plan(lambda _: 0.4, tuple(range(63, 100)), 0.4, 1, 1, 1, 3, end)
    chosen: int = plan.choose(case, predictive=True)
    assert chosen == 83
    assert decode(
        encode(
            {
                "seed": 0,
                "end": "coast",
                "steps": [{"op": "hold", "pwm": chosen, "ms": 400}],
            }
        )
    ) == (0, "coast", [(83, 400, 0)])


def test_below_minimum_powered_stop() -> None:
    model: Plant = replace(MODEL, full_v=5)
    case: Scenario = Scenario(model, State(0, 0.3), ())
    low: float | None = model.coast(model.advance(case.observed, Input(63), 0.4), 3)
    off: float | None = model.coast(case.observed, 3)
    assert low is not None and off is not None and low > off
    plan: Plan = Plan(lambda _: 1, (63, 75, 90), 0.4, 3, 2, 3, 3, low - 0.001)
    for mpc in (False, True):
        assert plan.choose(case, predictive=mpc) == 63
        assert replace(plan, goal=off + 0.001).choose(case, predictive=mpc) == 0


def test_gap_between_one_and_two_visits() -> None:
    model: Plant = replace(MODEL, full_v=5)
    case: Scenario = Scenario(model, State(0, 0.3), ())
    one: float | None = model.coast(model.advance(case.observed, Input(72), 0.4), 3)
    two: float | None = model.coast(model.advance(case.observed, Input(63), 0.8), 3)
    assert one is not None and two is not None and one < two
    plan: Plan = Plan(lambda _: 1, (63, 67, 72), 0.4, 3, 2, 3, 3, one + 0.001)
    assert plan.choose(case, predictive=True) == 72
    assert replace(plan, goal=two - 0.001).choose(case, predictive=True) == 63
