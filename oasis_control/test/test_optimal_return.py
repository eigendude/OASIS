# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Finite horizon value and release clock checks."""
from dataclasses import replace

import numpy as np
import pytest

from oasis_control.train.optimal_return import Schedule
from oasis_control.train.optimal_return import evaluate
from oasis_control.train.optimal_return import solve


Y = np.array([[1.0, 0.0, -1.0], [1.0, 2.0, 0.0]])
L = abs(Y)
W = np.ones(2)
KNOWN = np.column_stack((np.zeros(2), np.eye(2)))


def test_information_prices() -> None:
    a = evaluate(Y, L, W, KNOWN)
    assert a.wait == 0 and a.immediate == 1 and a.index > 0
    assert a.evsi == a.after_wait_evpi == a.evpi == 0.5 and a.change == 0.5
    assert a.sd_gain_m == 0.5
    no = evaluate(Y, L, W, np.ones((2, 1)))
    assert no.wait == 0.5 and no.evsi == no.arrival == no.change == 0
    partial = evaluate(Y, L, W, KNOWN * 0.5 + np.array([0.5, 0, 0]))
    assert partial.evsi == partial.wait == 0.25 and partial.arrival == 0.5
    z = evaluate(Y[:, :2], L[:, :2], W, KNOWN)
    assert z.evsi == 0 and z.sd_gain_m == 1
    assert evaluate(Y[:, :1], L[:, :1], W, KNOWN).wait is None


def test_correlated_outcomes_and_invalid_channels() -> None:
    rng = np.random.default_rng(31)
    for _ in range(20):
        p = rng.dirichlet(np.ones(3), size=2)
        a = evaluate(Y, L, W, p)
        assert -1e-12 <= a.evsi <= a.after_wait_evpi + 1e-12
        b = evaluate(
            np.repeat(Y, 2, 0), np.repeat(L, 2, 0), np.ones(4), np.repeat(p, 2, 0)
        )
        assert a.evsi == pytest.approx(b.evsi)
    for p in (KNOWN * 2, -KNOWN, np.zeros((2, 0)), KNOWN * np.nan):
        with pytest.raises(ValueError):
            evaluate(Y, L, W, p)


def test_finite_horizon() -> None:
    h = np.array([[0, 0, 0], [0, 1, 1]])
    policy = solve(L, h, W)
    assert policy.risk[0, 0] == 0 and not policy.stop[:, 0].any()
    assert policy.stop[:, 1].tolist() == [True, False]
    assert policy.stop[:, -1].all()
    assert np.allclose(solve(L, np.zeros_like(h), W).risk[:, 0], 0.5)
    with pytest.raises(ValueError):
        solve(L, h[:, ::-1], W)
    with pytest.raises(ValueError):
        solve(L, h, W * 0)


def test_deadline_preempts_forecast() -> None:
    s = Schedule(100, 250, 250, 100)
    assert s.check(120, proposed_ns=121, available_ns=123).due_ns == 250
    a = s.check(130, proposed_ns=195, available_ns=129)
    assert a.check(140, proposed_ns=210, available_ns=135).due_ns == 195
    assert a.check(195).fired
    aborted = a.check(141, protect=True, proposed_ns=250, available_ns=141)
    assert aborted.due_ns == 141 and aborted.check(221) == aborted
    with pytest.raises(ValueError):
        a.check(110)
    with pytest.raises(ValueError):
        replace(a, due_ns=300)
