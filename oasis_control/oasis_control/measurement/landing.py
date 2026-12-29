# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Local goal-oriented identification for offline stopping experiments."""

from __future__ import annotations

from dataclasses import dataclass
from math import erf
from math import exp
from math import isfinite
from math import pi
from math import sqrt

import numpy as np


@dataclass(frozen=True)
class Projection:
    """Joint output covariance and signed allocation of each marginal variance.

    Each pair of inputs shares its cross term equally. Thus a component
    can be negative. perfect is the marginal variance reduction if that
    input alone became known in the same joint Gaussian distribution.
    These reductions overlap and must never be summed.
    """

    covariance: np.ndarray
    allocation: np.ndarray
    perfect: np.ndarray


def project(jacobian: np.ndarray, covariance: np.ndarray) -> Projection:
    """Propagate all correlations, retaining zero-variance input directions."""
    j = np.asarray(jacobian, dtype=float)
    p = np.asarray(covariance, dtype=float)
    if (
        j.ndim != 2
        or not j.size
        or p.shape != (j.shape[1], j.shape[1])
        or not np.isfinite(p).all()
        or not np.isfinite(j).all()
        or (p.diagonal() < 0).any()
        or not np.allclose(p, p.T, atol=0, rtol=1e-10)
    ):
        raise ValueError("Expected finite derivatives and a symmetric joint covariance")
    scale = np.sqrt(p.diagonal())
    scale[scale == 0] = 1.0
    normalized = p / np.outer(scale, scale)
    if np.any(p[p.diagonal() == 0] != 0) or np.linalg.eigvalsh(normalized)[0] < -1e-10:
        raise ValueError("Negative variance in a parameter combination")
    cross = j @ p
    return Projection(cross @ j.T, j * cross, (cross / scale) ** 2)


@dataclass(frozen=True)
class Risk:
    """Expected squared landing error with finite withdrawal choices in SI."""

    before_m2: float
    after_m2: float
    change_probability: float
    probabilities: tuple[float, ...]


def value_of_sample(errors_m: np.ndarray, prior_m2: float, posterior_m2: float) -> Risk:
    """Integrate the best discrete decision over a Gaussian experiment.

    errors_m gives the prior mean signed miss for each allowed action.
    The experiment moves every mean by the same Gaussian shift with
    variance prior minus posterior. Irreducible variance stays in both.
    Changes in dynamics across a large action set require a joint policy
    calculation instead. Use identical action order for the output.
    """
    errors = np.asarray(errors_m, dtype=float)
    if (
        errors.ndim != 1
        or not errors.size
        or not np.isfinite(errors).all()
        or not 0 <= posterior_m2 <= prior_m2
        or not isfinite(prior_m2)
    ):
        raise ValueError("Invalid action errors or variance reduction")
    # Equal actions are indistinguishable. Assign ties to the first index.
    best = int(np.argmin(abs(errors)))
    before = float(prior_m2 + errors[best] ** 2)
    probability = np.zeros_like(errors)
    if prior_m2 == posterior_m2:
        probability[best] = 1.0
        return Risk(before, before, 0.0, tuple(probability.tolist()))
    centers, order = np.unique(-errors, return_index=True)
    sd = sqrt(prior_m2 - posterior_m2)
    boundaries = (centers[:-1] + centers[1:]) * (0.5 / sd)
    # In each cell integrate (sd*z + error)^2. The standard normal
    # second moment sums to one across the complete partition.
    loss = prior_m2
    left = 0.0
    density = 0.0
    for i, index in enumerate(order):
        if i == len(boundaries):
            right, phi = 1.0, 0.0
        else:
            z = float(boundaries[i])
            right = (1 + erf(z / sqrt(2))) / 2
            phi = exp(-0.5 * z * z) / sqrt(2 * pi)
        probability[index] = right - left
        error = float(errors[index])
        loss += error**2 * (right - left) + 2 * sd * error * (density - phi)
        left, density = right, phi
    return Risk(
        before,
        min(before, max(posterior_m2, loss)),
        float(1 - probability[best]),
        tuple(probability.tolist()),
    )
