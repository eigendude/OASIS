# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Covariance attribution and discrete withdrawal value."""

from math import pi
from math import sqrt

import numpy as np
import pytest

from oasis_control.measurement.landing import project
from oasis_control.measurement.landing import value_of_sample


def test_correlated_components() -> None:
    j = np.array([[2, -1, 3], [1, 1, 0]])
    p = np.array([[1, 0.9, 0], [0.9, 1, 0], [0, 0, 0]])
    result = project(j, p)
    assert np.allclose(result.covariance, j @ p @ j.T)
    assert np.allclose(result.allocation.sum(axis=1), result.covariance.diagonal())
    assert result.allocation[0, 1] < 0
    assert np.allclose(result.perfect[0], [1.21, 0.64, 0])
    assert np.allclose(project(j, np.ones((3, 3))).perfect[0], 16)


def test_signed_scaling() -> None:
    g = np.array([[0.04, 0.01], [0.1, -0.04]])
    p = np.array([[0.7, 0.003], [0.003, 0.0004]])
    d = np.array([-0.001, 1e6])
    a = project(g, p)
    b = project(g / d, p * np.outer(d, d))
    assert np.allclose(a.perfect, b.perfect)
    assert np.allclose(a.allocation, b.allocation)


@pytest.mark.parametrize(
    "invalid",
    [
        [[1, 0.1], [0, 1]],
        [[1e-10, 2e-8], [2e-8, 1e-6]],
        [[0, 1e-15], [1e-15, 1]],
        [[float("nan")]],
        [[1]],
    ],
)
def test_invalid_joint_covariance(invalid: list[list[float]]) -> None:
    with pytest.raises(ValueError):
        project(np.ones((1, 2)), np.array(invalid))


def test_two_sided_decision() -> None:
    r = value_of_sample(np.array([0.01, -0.01, 0.01]), 0.0002, 0.0001)
    assert r.before_m2 == pytest.approx(0.0003)
    assert r.after_m2 == pytest.approx(0.0003 - 0.0002 * sqrt(2 / pi))
    assert r.probabilities == (0.5, 0.5, 0)
    assert r.change_probability == 0.5


def test_discrete_risk_against_integration() -> None:
    actions = np.array([0, 0.002, -0.005, 0.007])
    r = value_of_sample(actions, 0.000025, 0.000009)
    grid = np.linspace(-9, 9, 60001)
    loss = np.min((0.004 * grid[:, None] + actions) ** 2, axis=1)
    assert r.after_m2 == pytest.approx(
        0.000009 + np.average(loss, weights=np.exp(-0.5 * grid**2)), abs=1e-12
    )
    assert sum(r.probabilities) == pytest.approx(1)
    assert r.change_probability == pytest.approx(1 - r.probabilities[0])


def test_no_decision_value() -> None:
    r = value_of_sample(np.array([0.002]), 0.00003, 0.000001)
    assert r.before_m2 == r.after_m2
    r = value_of_sample(np.array([0.002, 0]), 0.00003, 0.00003)
    assert r.probabilities == (0, 1)
    with pytest.raises(ValueError):
        value_of_sample(np.array([0.001]), 0, 0.00001)
