################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Joint reference for offline conditional state statistics."""
from __future__ import annotations

import numpy as np
import pytest

from oasis_control.measurement.gaussian import Filtered
from oasis_control.measurement.gaussian import Smoothed
from oasis_control.measurement.gaussian import Transitions
from oasis_control.measurement.gaussian import filter_scalar


def test_joint_gaussian() -> None:
    """Condition the stacked joint Gaussian in one solve, without a filter."""
    h: np.ndarray = np.array([0.067, 0.0, 0.042, 0.161, 0.09])
    n: int = len(h) + 1
    f: np.ndarray = np.tile(np.eye(2), (n - 1, 1, 1))
    f[:, 0, 1] = h
    q: np.ndarray = np.array([[[t**3 / 3, t**2 / 2], [t**2 / 2, t]] for t in h])
    u: np.ndarray = np.c_[h**2 / 2, h] * np.array([1, 0, -1, -1, 1])[:, None]
    transition: Transitions = Transitions(f, u, q)
    prior: np.ndarray = np.array([1.0, -0.8])
    p: np.ndarray = np.array([[0.02, 0.01], [0.01, 0.25]])
    obs: np.ndarray = np.tile([1.0, -0.005], (n, 1))
    obs[2] = [0, 1]
    z: np.ndarray = np.array([1.03, 0.89, -0.6, np.nan, 0.81, 0.68])
    noise: np.ndarray = np.full(n, 0.001)
    filtered: Filtered = filter_scalar(transition, prior, p, obs, z, noise)
    after: Smoothed = transition.smooth(filtered)
    means: np.ndarray = np.zeros(2 * n)
    means[:2] = prior
    cov: np.ndarray = np.zeros((2 * n, 2 * n))
    cov[:2, :2] = p
    for i, m in enumerate(f):
        j: int = 2 * (i + 1)
        means[j : j + 2] = m @ means[j - 2 : j] + u[i]
        cov[j : j + 2, :j] = m @ cov[j - 2 : j, :j]
        cov[:j, j : j + 2] = cov[j : j + 2, :j].T
        cov[j : j + 2, j : j + 2] = m @ cov[j - 2 : j, j - 2 : j] @ m.T + q[i]
    select: np.ndarray = np.isfinite(z)
    a: np.ndarray = np.zeros((n, 2 * n))
    for i, row in enumerate(obs):
        a[i, 2 * i : 2 * i + 2] = row
    a = a[select]
    v: np.ndarray = a @ cov @ a.T + np.diag(noise[select])
    e: np.ndarray = z[select] - a @ means
    g: np.ndarray = np.linalg.solve(v, a @ cov).T
    means += g @ e
    cov -= g @ a @ cov
    joint: np.ndarray = cov + np.outer(means, means)
    np.testing.assert_allclose(after.mean.ravel(), means, atol=1e-13)
    assert filtered.log_likelihood == pytest.approx(
        -0.5 * (np.linalg.slogdet(2 * np.pi * v)[1] + e @ np.linalg.solve(v, e))
    )
    for i in range(n):
        j = 2 * i
        np.testing.assert_allclose(
            after.second()[i], joint[j : j + 2, j : j + 2], atol=1e-13
        )
        if i:
            np.testing.assert_allclose(
                after.next_cross[i - 1], cov[j : j + 2, j - 2 : j], atol=1e-13
            )
            np.testing.assert_allclose(
                after.adjacent()[i - 1], joint[j : j + 2, j - 2 : j], atol=1e-13
            )
            b: np.ndarray = np.hstack((-f[i - 1], np.eye(2)))
            err: np.ndarray = b @ means[j - 2 : j + 2] - u[i - 1]
            expected: np.ndarray = b @ cov[
                j - 2 : j + 2, j - 2 : j + 2
            ] @ b.T + np.outer(err, err)
            np.testing.assert_allclose(
                transition.expected_error(after)[i - 1], expected, atol=1e-13
            )
    np.testing.assert_allclose(after.mean[1], after.mean[2])
    assert np.isnan(filtered.innovation[3])


def test_single_knot_and_invalid_noise() -> None:
    """A new independent segment has no adjacent cross block yet."""
    blank: np.ndarray = np.empty((0, 1, 1))
    chain: Transitions = Transitions(blank, np.empty((0, 1)), blank)
    p: np.ndarray = np.eye(1)
    x: np.ndarray = np.ones(1)
    result: Filtered = filter_scalar(chain, x, p, p, x, x)
    assert chain.smooth(result).next_cross.shape == (0, 1, 1)
    with pytest.raises(ValueError):
        filter_scalar(chain, x, p, p, x, -x)
    with pytest.raises(ValueError):
        Transitions(p[None], p, -p[None])
    with pytest.raises(ValueError):
        filter_scalar(chain, x, -p, p, x, x)
