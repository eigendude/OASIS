# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Station paired prediction and receipt-boundary tests."""
from dataclasses import replace
from types import SimpleNamespace
from typing import cast

import numpy as np
import pytest

from oasis_control.train.predictive_return import Anchor
from oasis_control.train.predictive_return import Fix
from oasis_control.train.predictive_return import Pulse
from oasis_control.train.predictive_return import forecast
from oasis_control.train.predictive_return import shadow
from oasis_control.train.predictive_return import stopping_loss
from oasis_control.train.returning import Return


T = 1_798_000_000_000_000_000
U = np.ones(3)
A = Anchor("joint", T, T, T - 10, T, 0.14 * U, 0 * U, U)
P = Pulse(
    "joint",
    T,
    T,
    59,
    0.01 * U,
    0.16 * U,
    0.012 * U,
    np.arange(3, dtype=float),
    2 * U,
    0.4 * U,
    1.3 * U,
)


@pytest.mark.parametrize("ms", [5, 60, 160, 180, 220])
@pytest.mark.parametrize("direction", [-1, 1])
def test_suffix(ms: int, direction: int) -> None:
    epoch = T + ms * 1_000_000
    p = replace(P, pwm=59 * direction)
    first = forecast(A, p, epoch)
    a = replace(
        A,
        epoch_ns=epoch,
        input_through_ns=epoch,
        received_ns=epoch,
        rear_m=first.current[:, 0],
        speed_m_s=first.current[:, 1],
    )
    at = T + 250_000_000
    suffix = forecast(a, p, at)
    full = forecast(A, p, at)
    np.testing.assert_allclose(suffix.current, full.current, atol=1e-13)
    np.testing.assert_allclose(suffix.rest_m, full.rest_m, atol=1e-13)
    if ms > 160:
        assert np.isnan(suffix.cut).all()
    assert full.rest_m[0] == 0.14


def test_rollback() -> None:
    at = T + 195_000_000
    x = forecast(A, P, T + 90_000_000).current[2, 0]
    fix = Fix(T + 90_000_000, at, x, 0.0002)
    before = forecast(A, P, at - 1, (fix,))
    assert before.exposures == ()
    np.testing.assert_allclose(before.weights, U / 3)
    after = forecast(A, P, at, (fix,))
    assert after.weights[2] > 0.99
    np.testing.assert_array_equal(before.rest_m, after.rest_m)
    with pytest.raises(ValueError):
        forecast(A, P, at, (fix, fix))
    for invalid in (
        replace(A, received_ns=at + 1),
        replace(A, input_through_ns=T + 1),
        replace(A, lineage="other"),
        replace(A, weight=U * 0),
    ):
        with pytest.raises(ValueError):
            forecast(invalid, P, at)
    for bad in (
        replace(P, known_ns=at + 1),
        replace(P, zero_s=0 * U),
        replace(P, delay_s=U[:1]),
        replace(P, pwm=0),
    ):
        with pytest.raises(ValueError):
            forecast(A, bad, at)


def test_return_shadow() -> None:
    worker = cast(
        Return,
        SimpleNamespace(
            index=1,
            issued=T,
            zero=0,
            confirmed=0,
            route=[0, 59, 0],
            profile=SimpleNamespace(sign=1),
            goal=0.146,
            dock=SimpleNamespace(half=0.002),
        ),
    )
    before = repr(worker)
    p, loss, inside = shadow(worker, A, P, T, (), 0 * U, 2.0)
    assert repr(worker) == before and 0 <= inside <= 1
    assert loss > stopping_loss(p, 0.146 * U, 1, 1, 0.002)[0]
    worker.index = 2
    with pytest.raises(ValueError):
        shadow(worker, A, P, T, (), U, 1)
