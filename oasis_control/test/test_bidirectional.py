################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Pure SI regression cases with no fleet or image dependencies."""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import replace

import numpy as np
import pytest

from oasis_control.train.bidirectional import SCHEMA
from oasis_control.train.bidirectional import Dynamics
from oasis_control.train.bidirectional import Edge
from oasis_control.train.bidirectional import Segment
from oasis_control.train.bidirectional import State
from oasis_control.train.bidirectional import candidates
from oasis_control.train.bidirectional import duration
from oasis_control.train.bidirectional import load_model
from oasis_control.train.bidirectional import propagate
from oasis_control.train.bidirectional import pulse
from oasis_control.train.longitudinal import Motor
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section
from oasis_control.train.velocity.model import KEYS


def fixture(grade: float = 0.0, step: float = 0.005) -> Dynamics:
    """Synthetic one kg normalization, with static excess."""
    return Dynamics(
        Plant(
            (Motor(0.3, 1.2),),
            Vehicle(0.8, 0.2, 0.2, 0.1, 0.1, 0.02, 0.02),
            Road(2.0, (Section(grade, 0.0, 0.0),)),
            12.0,
            step,
        ),
        2.0,
    )


@pytest.mark.parametrize("direction", [-1, 1])
def test_phases(direction: int) -> None:
    """No impulse, no passive energy, no extra delay and no teleport."""
    m: Dynamics = fixture()
    x: State = State(-4.0, 0.0)
    assert pulse(m, x, 0.9 * direction, 0.5).rest == x
    u: Segment = Segment(0.15, 3.0 * direction, "drive")
    y: State = propagate(m, x, [u])
    assert y.v * direction > 0 and (y.s - x.s) * direction > 0
    assert propagate(m, y, [Segment(0.001, -u.volts, "drive")]).v * direction > 0
    assert propagate(m, y, [Segment(0.8, -u.volts, "drive")]).v * direction < 0
    for mode in ("brake", "open", "gap"):
        z: State = propagate(m, y, [Segment(0.75, 0.0, mode)])
        assert z.v == 0 and (z.s - y.s) * direction > 0
    assert propagate(m, y, [Segment(0.1, 3.0, "gap")]) == propagate(
        m, y, [Segment(0.1, 0.0, "open")]
    )
    assert abs(propagate(m, y, [Segment(0.1, 0.0, "brake")]).v) < abs(
        propagate(m, y, [Segment(0.1, 0.0, "open")]).v
    )
    assert pulse(m, x, u.volts, 0.15, timeout_s=0.001).rest is None
    assert pulse(m, x, u.volts, 0.15).withdrawal == y


def test_mirror() -> None:
    """Reflect the route and polarity together. Keep gravity fixed in T0."""
    a: State = State(2.0, 0.11)
    b: State = State(-2.0, -0.11)
    u: Segment = Segment(0.2, 3.0, "drive")
    y: State = propagate(fixture(0.04), a, [u])
    z: State = propagate(fixture(-0.04), b, [replace(u, volts=-3.0)])
    assert (y.s, y.v) == pytest.approx((-z.s, -z.v))
    assert fixture(0.1).acceleration(State(0.2, 0.0), Segment(0.2, 0.0, "open")) < 0
    assert propagate(fixture(), a, [replace(u, volts=0.0, count=85)]) == propagate(
        fixture(), a, [replace(u, volts=4.0)]
    )


def test_order() -> None:
    """Common clock origin cancels before any conversion to floating point."""
    epoch: int = 1_800_000_000_000_000_000
    a: Edge = Edge(epoch + 2, epoch, epoch + 7)
    b: Edge = Edge(epoch + 9, epoch + 11, epoch + 15)
    assert duration(a, b) == pytest.approx((4e-9, 13e-9), abs=1e-16)
    with pytest.raises(ValueError):
        duration(b, a)
    with pytest.raises(ValueError):
        Segment(0.1, -2.0, "drive", 60)
    with pytest.raises(ValueError):
        Segment(-0.1, 0.0, "open")
    with pytest.raises(ValueError):
        State(math.inf, 0.0)


def test_fit_and_convergence() -> None:
    """Recover synthetic powered combinations, leaving two identical columns."""
    m: Dynamics = fixture()
    rows: np.ndarray = np.array(
        [
            (v, w)
            for v in (-3.0, -2.0, 2.0, 3.0)
            for w in (-0.3, -0.2, -0.1, 0.1, 0.2, 0.3)
        ]
    )
    a: np.ndarray = np.array(
        [m.acceleration(State(0.5, w), Segment(0.1, v, "drive")) for v, w in rows]
    )
    volts: np.ndarray = rows[:, 0]
    speed: np.ndarray = rows[:, 1]
    design: np.ndarray = np.column_stack(
        [volts, -speed, -np.sign(speed), -speed * abs(speed)]
    )
    assert np.linalg.matrix_rank(np.column_stack([design, -speed])) == 4
    assert np.linalg.lstsq(design, a, rcond=None)[0] == pytest.approx(
        [0.3, 1.3, 0.2, 0.02]
    )
    x: State = State(0.0, 0.0)
    v: list[float] = [
        pulse(fixture(step=h), x, 3.0, 0.3).withdrawal.v
        for h in (0.02, 0.01, 0.005, 0.0001)
    ]
    assert abs(v[2] - v[-1]) < abs(v[1] - v[-1]) < abs(v[0] - v[-1])
    assert candidates(m, x, -0.01, [(3.0, 0.1), (-3.0, 0.1)])[0][0] == -3.0


def test_hashed_inputs() -> None:
    """Check legacy and research envelopes with an explicit brake scenario."""
    profile: dict[str, object] = {
        "schema": "oasis.offline.longitudinal/1",
        "motor": "sample",
        "consist": "fixture",
        "revision": "1",
        "powered_only": True,
        "full_v": 12.0,
        "effective_mass_normalization_kg": 1,
        "covariance_order": [KEYS[0]],
        "conditional_covariance": [[0.001]],
        "parameters": dict(zip(KEYS, [0.3, 1.0, 0.1, 0.0, 0.0, 0.0, 0.8])),
    }
    road: Road = fixture().plant.road
    for doc in (
        profile,
        {
            "schema": SCHEMA,
            "profile": profile,
            "commissioned": False,
            "units": "SI",
            "reverse_gain_scenario": 1.0,
        },
    ):
        raw: bytes = json.dumps(doc).encode()
        sha: str = hashlib.sha256(raw).hexdigest()
        with pytest.raises(ValueError):
            load_model(raw + b" ", sha, road, brake_s_inv=1.0)
        assert load_model(raw, sha, road, brake_s_inv=1.0).plant.full_v == 12.0
