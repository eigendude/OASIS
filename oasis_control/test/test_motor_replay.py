# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Verify semigroup, conditional sensitivities and event boundaries."""

from dataclasses import replace

import numpy as np
import pytest

from oasis_control.measurement.startup import reference
from oasis_control.train.motor_replay import Edge
from oasis_control.train.motor_replay import Model
from oasis_control.train.motor_replay import State
from oasis_control.train.motor_replay import duty
from oasis_control.train.motor_replay import linearize
from oasis_control.train.motor_replay import regime
from oasis_control.train.motor_replay import replay


M = Model(3.8, 30, 1.3, 3.5, 2.77, 0.24, 0.002, 0.003)
S = State(0, 0.2, 0.0)
D = Edge(0, 59, 12.0, 2.77, 1.0, 5000000, 8000000)
Z = Edge(150000000, 0, 12.0)
R = Edge(90000000, -59, 12.0, -2.77)
U = (D, Z)


def pair(s: State) -> np.ndarray:
    return np.array([s.position_m, s.velocity_m_s])


@pytest.mark.parametrize(
    "t",
    [
        0,
        1,
        10000000,
        13000000,
        13000001,
        13030000,
        35000000,
        149999999,
        150000000,
        170000000,
        303000000,
    ],
)
def test_curve(t: int) -> None:
    y = reference(t * 1e-9, 0.15, 0.013, M.drive, M.power_rate, M.dry, M.brake_rate)
    pred = replay(M, S, U, t)
    np.testing.assert_allclose(pair(pred) - pair(S), y[:2], atol=1e-12)
    assert pred == linearize(M, S, U, t).state
    assert regime(M, pred, Z if t >= Z.ns else D)[1] == pytest.approx(y[2], abs=1e-10)
    reverse = replay(M, S, (replace(D, pwm=-59, rail_v=-2.77), Z), t)
    np.testing.assert_allclose(pair(S) - pair(reverse), y[:2], atol=1e-12)


@pytest.mark.parametrize(
    "edges",
    [
        (D, Z),
        (D, R),
        (D, replace(R, traction=0.25), Z),
        (D, replace(R, traction=0)),
        (D, replace(R, traction=0.04)),
        (D, R, Z),
    ],
)
@pytest.mark.parametrize("end", [130000001, 190000000, 310000000])
def test_sensitivity(edges: tuple[Edge, ...], end: int) -> None:
    s = replace(S, velocity_m_s=0.06)
    v = linearize(M, s, edges, end)
    delta = 1e-6
    cols = []
    for name in (
        "position_m",
        "velocity_m_s",
        "drive",
        "power_rate",
        "dry",
        "brake_rate",
    ):
        samples = []
        for step in (-delta, delta):
            m = M
            initial = s
            if hasattr(m, name):
                m = replace(m, **{name: getattr(m, name) + step})
            else:
                initial = replace(s, **{name: getattr(s, name) + step})
            samples.append(pair(replay(m, initial, edges, end)))
        cols.append((samples[1] - samples[0]) / (2 * delta))
    np.testing.assert_allclose(np.array(cols).T, np.c_[v.F, v.sensitivity], atol=5e-9)
    assert np.min(np.linalg.eigvalsh(v.Q)) >= -1e-15
    for t in (4000000, 19000000, 90000000, 100000000, 119000000):
        a = linearize(M, s, edges, t)
        b = linearize(M, a.state, edges, end)
        np.testing.assert_allclose(pair(b.state), pair(v.state), atol=1e-12)
        np.testing.assert_allclose(np.array(b.F) @ a.F, v.F, atol=1e-12)
        np.testing.assert_allclose(
            np.array(b.F) @ a.sensitivity + b.sensitivity, v.sensitivity, atol=1e-12
        )
        np.testing.assert_allclose(
            np.array(b.F) @ a.Q @ np.transpose(b.F) + b.Q, v.Q, atol=1e-12
        )


def test_input() -> None:
    assert [duty(i) for i in [-255, -59, 0, 59, 255]] == [-1, -60 / 256, 0, 60 / 256, 1]
    assert regime(M, S, D)[0] == "pickup_pending"
    assert regime(M, replace(S, ns=6000000), D)[0] == "breakaway_pending"
    assert regime(M, S, replace(D, traction=0))[0] == "no_pickup"
    assert regime(M, replace(S, ns=20000000), replace(D, traction=0.01))[0] == "stuck"
    assert (
        replay(M, S, (D, replace(Z, ns=9000000)), 300000000).position_m == S.position_m
    )
    for c in ((), (Z,), (D, D), (D, Z, R)):
        with pytest.raises(ValueError):
            replay(M, S, c, 400000000)
    with pytest.raises(ValueError):
        replace(D, pwm=-59)
    with pytest.raises(ValueError):
        replace(D, pwm=256)
    with pytest.raises(ValueError):
        replace(D, traction=float("nan"))
    with pytest.raises(ValueError):
        replace(S, ns=-1)
    with pytest.raises(ValueError):
        replace(M, drive=0)
