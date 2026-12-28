################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Gaussian measurement replay on a single continuous identity interval."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def _transpose(a: np.ndarray) -> np.ndarray:
    return a.swapaxes(-2, -1)


def _covariance(a: np.ndarray) -> None:
    if not np.allclose(a, _transpose(a), rtol=1e-10, atol=1e-15):
        raise ValueError("asymmetric covariance")
    if np.any(np.linalg.eigvalsh(a) < -1e-14):
        raise ValueError("indefinite covariance")


@dataclass(frozen=True)
class Posterior:
    """Means (n,d) and conditional covariances (n,d,d) in state units."""

    mean: np.ndarray
    covariance: np.ndarray

    def second(self) -> np.ndarray:
        """E[x_k x_kᵀ] in squared state units."""
        return self.covariance + self.mean[:, :, None] * self.mean[:, None, :]


@dataclass(frozen=True)
class Smoothed(Posterior):
    """RTS posterior including adjacent intervals, in chronological order.

    gain[k] maps the next prediction residual back to state k.
    next_cross[k] has rows at k+1 and columns at k, as in OpticalKnot.
    Both have shape (n-1,d,d). Shared external effects remain separate.
    """

    gain: np.ndarray
    next_cross: np.ndarray

    def adjacent(self) -> np.ndarray:
        """E[x_(k+1) x_kᵀ] with the later state on the left."""
        return self.next_cross + self.mean[1:, :, None] * self.mean[:-1, None, :]


@dataclass(frozen=True)
class Transitions:
    """Conditional affine steps between ordered knots of a single epoch.

    Each step advances x to matrix @ x + offset with independent additive
    noise of covariance noise. Shapes are (n-1,d,d), (n-1,d), (n-1,d,d).
    Callers supply all input edges, time intervals and compatible SI units.
    """

    matrix: np.ndarray
    offset: np.ndarray
    noise: np.ndarray

    def __post_init__(self) -> None:
        """Verify dimensions, finite coefficients and process covariance."""
        if self.offset.ndim != 2:
            raise ValueError("expected one vector per step")
        n: int
        d: int
        n, d = self.offset.shape
        if not d or self.matrix.shape != (n, d, d) or self.noise.shape != (n, d, d):
            raise ValueError("inconsistent transition dimensions")
        if not all(
            np.isfinite(a).all() for a in (self.matrix, self.offset, self.noise)
        ):
            raise ValueError("nonfinite transition")
        _covariance(self.noise)

    def smooth(self, filtered: Posterior) -> Smoothed:
        """Smooth a forward history computed with these same transitions.

        The prior covariance must be positive definite at every solve.
        The sum form follows the native OpticalSmoother conditional update.
        """
        n: int
        d: int
        n, d = self.offset.shape
        x: np.ndarray = np.array(filtered.mean, dtype=float, copy=True)
        p: np.ndarray = np.array(filtered.covariance, dtype=float, copy=True)
        if x.shape != (n + 1, d) or p.shape != (n + 1, d, d):
            raise ValueError("posterior dimensions")
        if not np.isfinite(x).all() or not np.isfinite(p).all():
            raise ValueError("nonfinite posterior")
        _covariance(p)
        f: np.ndarray = self.matrix
        cross: np.ndarray = p[:-1] @ _transpose(f)
        prior: np.ndarray = f @ cross + self.noise
        # Solve prior @ Jᵀ = F @ P for every transition
        j: np.ndarray = _transpose(np.linalg.solve(prior, _transpose(cross)))
        residual: np.ndarray = np.eye(d) - j @ f
        base: np.ndarray = residual @ p[:-1] @ _transpose(residual)
        base += j @ self.noise @ _transpose(j)
        for k in range(n - 1, -1, -1):
            x[k] += j[k] @ (x[k + 1] - f[k] @ x[k] - self.offset[k])
            p[k] = base[k] + j[k] @ p[k + 1] @ j[k].T
            p[k] = (p[k] + p[k].T) / 2
        return Smoothed(x, p, j, p[1:] @ _transpose(j))

    def expected_error(self, posterior: Smoothed) -> np.ndarray:
        """Second moment of transition error under a fixed joint posterior."""
        x: np.ndarray = posterior.mean
        p: np.ndarray = posterior.covariance
        f: np.ndarray = self.matrix
        if x[1:].shape != self.offset.shape:
            raise ValueError("incompatible posterior")
        e: np.ndarray = x[1:] - (f @ x[:-1, :, None])[..., 0] - self.offset
        c: np.ndarray = posterior.next_cross @ _transpose(f)
        return (
            e[:, :, None] * e[:, None, :]
            + p[1:]
            + f @ p[:-1] @ _transpose(f)
            - c
            - _transpose(c)
        )


@dataclass(frozen=True)
class Filtered(Posterior):
    """Gaussian updates for scalar measurements in their supplied units.

    innovation and variance contain the pre-update residual and its
    predictive variance. Missing measurements have NaN diagnostics.
    log_likelihood is the normalized joint observation log density.
    """

    innovation: np.ndarray
    variance: np.ndarray
    log_likelihood: float


def filter_scalar(
    steps: Transitions,
    initial: np.ndarray,
    covariance: np.ndarray,
    observation: np.ndarray,
    value: np.ndarray,
    variance: np.ndarray,
) -> Filtered:
    """Filter one sequence with independent scalar measurement noise.

    Supply prior mean and covariance at the first knot, an (n,d) observation
    matrix and n values and noise variances. A NaN value skips an update.
    For simultaneous independent measurements use a zero-time identity
    transition. Represent correlated effects in the state or externally.
    """
    n: int = len(steps.matrix) + 1
    d: int = steps.offset.shape[1]
    if initial.shape != (d,) or covariance.shape != (d, d):
        raise ValueError("initial dimensions")
    if observation.shape != (n, d) or value.shape != (n,) or variance.shape != (n,):
        raise ValueError("observation dimensions")
    if not all(np.isfinite(a).all() for a in (initial, covariance, observation)):
        raise ValueError("nonfinite input")
    _covariance(covariance)
    mask: np.ndarray = ~np.isnan(value)
    if np.isinf(value).any() or not np.all(
        np.isfinite(variance[mask]) & (variance[mask] > 0)
    ):
        raise ValueError("invalid observation")
    means: np.ndarray = np.empty((n, d))
    cov: np.ndarray = np.empty((n, d, d))
    err: np.ndarray = np.full(n, np.nan)
    var: np.ndarray = np.full(n, np.nan)
    x: np.ndarray = initial.copy()
    p: np.ndarray = covariance.copy()
    identity: np.ndarray = np.eye(d)
    for k, h in enumerate(observation):
        if k:
            f: np.ndarray = steps.matrix[k - 1]
            x = f @ x + steps.offset[k - 1]
            p = f @ p @ f.T + steps.noise[k - 1]
        if mask[k]:
            ph: np.ndarray = p @ h
            err[k] = value[k] - h @ x
            var[k] = h @ ph + variance[k]
            gain: np.ndarray = ph / var[k]
            x = x + gain * err[k]
            # Joseph form retains symmetry at high measurement precision
            residual: np.ndarray = identity - np.outer(gain, h)
            p = residual @ p @ residual.T + variance[k] * np.outer(gain, gain)
        means[k] = x
        cov[k] = p = (p + p.T) / 2
    ll: float = -0.5 * float(
        np.sum(np.log(2 * np.pi * var[mask]) + err[mask] ** 2 / var[mask])
    )
    return Filtered(means, cov, err, var, ll)
