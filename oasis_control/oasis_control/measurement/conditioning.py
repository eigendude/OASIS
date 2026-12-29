################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline conditioning of common and local linear Gaussian effects."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Conditioning:
    """Estimate with gain and expected information gain in natural units."""

    mean: np.ndarray
    covariance: np.ndarray
    gain: np.ndarray
    nats: float


def condition(
    mean: np.ndarray,
    covariance: np.ndarray,
    design: np.ndarray,
    observation: np.ndarray,
    noise: np.ndarray,
) -> Conditioning:
    """Condition a common parameter vector on one joint observation block.

    Rows in design map parameter units to observation units. Noise is the
    full residual covariance independent of the prior. Encode persistent
    effects as additional parameter columns if further blocks will arrive.
    The prior may be singular. The residual block must be positive definite.
    """
    d: int = mean.size
    n: int = observation.size
    if (
        not n
        or not d
        or mean.shape != (d,)
        or observation.shape != (n,)
        or design.shape != (n, d)
        or covariance.shape != (d, d)
        or noise.shape != (n, n)
    ):
        raise ValueError("inconsistent measurement shapes")
    for a in (mean, covariance, design, observation, noise):
        if not np.isfinite(a).all():
            raise ValueError("non-finite measurement")
    for a in (covariance, noise):
        if not np.allclose(a, a.T, rtol=1e-10, atol=1e-15):
            raise ValueError("asymmetric covariance")
    if np.linalg.eigvalsh(covariance).min() < -1e-14:
        raise ValueError("indefinite prior")
    try:
        lower: np.ndarray = np.linalg.cholesky(noise)
        cross: np.ndarray = covariance @ design.T
        factor: np.ndarray = np.linalg.cholesky(design @ cross + noise)
    except np.linalg.LinAlgError as exc:
        raise ValueError("singular or indefinite measurement covariance") from exc
    gain: np.ndarray = np.linalg.solve(factor.T, np.linalg.solve(factor, cross.T)).T
    residual: np.ndarray = np.eye(d) - gain @ design
    posterior: np.ndarray = residual @ covariance @ residual.T + gain @ noise @ gain.T
    return Conditioning(
        mean + gain @ (observation - design @ mean),
        (posterior + posterior.T) / 2,
        gain,
        float(np.log(factor.diagonal() / lower.diagonal()).sum()),
    )


def joint_moments(
    means: np.ndarray, covariances: np.ndarray, next_cross: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Marginalize equally weighted conditional trajectories on identical knots.

    Inputs use shapes (draw, time, state), (draw, time, state, state)
    and (draw, time - 1, state, state) with later-by-earlier cross blocks.
    Each draw must be coherent across the entire trajectory and sampled
    from the intended mixing distribution. Do not mix different trials.
    """
    if means.ndim != 3 or not all(means.shape):
        raise ValueError("empty or invalid trajectory")
    m, n, d = means.shape
    if covariances.shape != (m, n, d, d) or next_cross.shape != (m, n - 1, d, d):
        raise ValueError("inconsistent moments")
    if not all(np.isfinite(a).all() for a in (means, covariances, next_cross)):
        raise ValueError("non-finite moments")
    center: np.ndarray = means.mean(axis=0)
    delta: np.ndarray = means - center
    marginal: np.ndarray = (
        covariances.mean(axis=0) + np.einsum("mti,mtj->tij", delta, delta) / m
    )
    adjacent: np.ndarray = (
        next_cross.mean(axis=0)
        + np.einsum("mti,mtj->tij", delta[:, 1:], delta[:, :-1]) / m
    )
    return center, marginal, adjacent
