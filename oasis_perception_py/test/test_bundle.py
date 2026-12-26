################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################
"""Synthetic camera calibration and rank checks."""

from __future__ import annotations

import cv2 as cv
import numpy as np
import pytest
from oasis_perception.calibration.bundle import Bundle
from oasis_perception.calibration.bundle import Linearization
from oasis_perception.calibration.bundle import information
from oasis_perception.calibration.bundle import whitener


def test_synthetic_recovery() -> None:
    # Nonplanar target coordinates in metres, pinhole observations in pixels
    xyz: np.ndarray = np.random.default_rng(73).uniform(-0.5, 0.5, (32, 3))
    truth: np.ndarray = np.array([0.15, -0.26, 0.03, 0.2, -0.14, 2.7, 560.0])

    def project(cam: np.ndarray, f: np.ndarray) -> np.ndarray:
        y: np.ndarray = xyz @ cv.Rodrigues(cam[:3])[0].T + cam[3:]
        return (f * y[:, :2] / y[:, 2:]).ravel()

    observed: np.ndarray = project(truth[:6], truth[6:])
    graph: Bundle = Bundle()
    graph.block("pose", truth[:6] + 0.04, np.full(6, 1e-6))
    graph.block("lens", np.array([600.0]), np.array([1e-3]))
    graph.factor(("pose", "lens"), lambda p, f: project(p, f) - observed)
    x: np.ndarray = graph.initial
    direction: np.ndarray = np.array([0.1, -0.25, 0.1, 0.1, 0.14, 0.2, 1.0])
    step: np.ndarray = direction * 1e-5
    np.testing.assert_allclose(
        graph.jacobian(x) @ direction,
        (graph.residual(x + step) - graph.residual(x - step)) / 2e-5,
        atol=1e-6,
    )
    for _ in range(6):
        x -= np.linalg.lstsq(graph.jacobian(x), graph.residual(x), rcond=None)[0]
    np.testing.assert_allclose(x, truth, atol=1e-9)
    result: Linearization = information(graph.jacobian(x), np.ones(7), 1e-10)
    assert result.covariance is not None
    assert not result.null.size


def test_shared_noise() -> None:
    # Repeated readings leave the common displacement variance intact
    n: int = 48
    ones: np.ndarray = np.ones((n, 1))
    jac: np.ndarray = whitener(np.ones(n), ones * 2.0) @ ones
    info: Linearization = information(jac, np.array([3.0]), 1e-8)
    assert info.covariance is not None
    np.testing.assert_allclose(info.covariance, [[4 + 1 / n]])
    with pytest.raises(ValueError):
        whitener(np.zeros(n), ones)


def test_unobservable_scale_and_prior_alias() -> None:
    graph: Bundle = Bundle()
    graph.block("scale", np.ones(2), np.full(2, 1e-6))
    graph.factor(("scale",), lambda s: s[:1] / s[1:])
    x: np.ndarray = graph.initial
    result: Linearization = information(graph.jacobian(x), np.ones(2), 1e-8)
    assert result.covariance is None
    np.testing.assert_allclose(graph.jacobian(x) @ result.null.T, 0, atol=1e-12)
    graph.factor(("scale",), lambda s: s)
    np.testing.assert_allclose(graph.jacobian(x)[1:], np.eye(2))
    with pytest.raises(ValueError):
        graph.block("scale", x, x)
    with pytest.raises(ValueError):
        graph.factor(("scale",), lambda s: s * np.nan)
    np.testing.assert_equal(graph.initial, x)


def test_underdetermined_and_mismatched_dependencies() -> None:
    graph: Bundle = Bundle()
    graph.block("first", np.ones(1), np.ones(1) * 0.001)
    graph.block("second", np.ones(2), np.ones(2) * 0.001)
    graph.factor(("second",), lambda x: x[1:])
    x: np.ndarray = graph.initial
    j: np.ndarray = graph.jacobian(x)
    np.testing.assert_allclose(j, [[0, 0, 1]])
    assert information(j, x, 1e-8).null.shape == (2, 3)
    with pytest.raises(ValueError):
        graph.factor(("second", "second"), lambda a, b: a + b)
    graph.factor(("first",), lambda a: np.ones(1 if a[0] == 1 else 2))
    with pytest.raises(ValueError):
        graph.jacobian(x)
