################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Check block conditioning and correlated trajectory mixtures."""
from __future__ import annotations

import numpy as np
import pytest

from oasis_control.measurement.conditioning import condition
from oasis_control.measurement.conditioning import joint_moments


def test_repeated_datum() -> None:
    """Shared alignment variance survives repeated local readings."""
    prior: np.ndarray = np.diag([4.0, 1.0])
    x: np.ndarray = np.ones((50, 2))
    y: np.ndarray = np.full(50, 3.0)
    z = condition(np.zeros(2), prior, x, y, np.eye(50))
    np.testing.assert_allclose(
        z.covariance, np.linalg.inv(np.linalg.inv(prior) + x.T @ x)
    )
    assert z.covariance[0, 0] > 0.8
    assert z.nats == pytest.approx(0.5 * np.log1p(250.0))
    first = condition(np.zeros(2), prior, x[:20], y[:20], np.eye(20))
    last = condition(first.mean, first.covariance, x[20:], y[20:], np.eye(30))
    np.testing.assert_allclose(last.mean, z.mean)
    np.testing.assert_allclose(last.covariance, z.covariance)
    assert last.nats + first.nats == pytest.approx(z.nats)


def test_correlated_errors() -> None:
    """One unknown and a fixed parameter with correlated observations."""
    c = condition(
        np.zeros(2), np.diag([2.0, 0.0]), np.ones((2, 2)), np.ones(2), np.eye(2) + 1.0
    )
    assert c.mean[0] == pytest.approx(2.0 / 3.5)
    assert c.covariance[1, 1] == 0.0
    for a in (np.ones((2, 2)), np.eye(1), np.diag([-2.0, 1.0]), np.eye(2) * np.nan):
        with pytest.raises(ValueError):
            condition(np.zeros(2), np.eye(2), np.eye(2), np.ones(2), a)


def test_total_cross() -> None:
    """A common perturbation induces a nonsymmetric adjacent block."""
    y: np.ndarray = np.array([[[1.0, 0.0], [0.0, 3.0]], [[-1.0, 0.0], [0.0, -3.0]]])
    q: np.ndarray = np.tile(np.eye(2), (2, 2, 1, 1))
    a: np.ndarray = q[:, :1] * 0.5
    mean, cov, cross = joint_moments(y, q, a)
    np.testing.assert_allclose(mean, 0.0)
    np.testing.assert_allclose(cov, [np.diag([2.0, 1.0]), np.diag([1.0, 10.0])])
    np.testing.assert_allclose(cross, [[[0.5, 0.0], [3.0, 0.5]]])
    with pytest.raises(ValueError):
        joint_moments(y, q, a[:, :0])
