# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Partial pooling for offline comparisons, with trial and calibration blocks.

Each call compares one outcome in one compatible equipment and load stratum.
Rows are distinct physical starts, never camera frames or sibling laps.
Do not use this continuous likelihood for binary outcomes, censored endpoints
or imputing missing starts. Candidate scales use the same SI unit as y.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

import numpy as np


@dataclass(frozen=True)
class Start:
    """A motor label, signed direction and physical blocking variables."""

    movement: str
    motor: str
    sign: int
    session: str
    site: str
    previous: int
    stratum: str
    partition: str

    def __post_init__(self) -> None:
        """Unknown history and unresolved assignment require separate strata."""
        if (
            self.sign not in (-1, 1)
            or self.previous not in (-1, 0, 1)
            or not all(
                (
                    self.movement,
                    self.motor,
                    self.session,
                    self.site,
                    self.stratum,
                    self.partition,
                )
            )
        ):
            raise ValueError("invalid movement metadata")


@dataclass(frozen=True)
class Scales:
    """Conditional Gaussian random-effect standard deviations."""

    motor: float
    motor_direction: float
    session: float
    site: float
    repeat: float

    def __post_init__(self) -> None:
        """Reject unphysical variance components."""
        if any(not isfinite(x) or x < 0 for x in vars(self).values()):
            raise ValueError("invalid variance component")


@dataclass(frozen=True)
class Population:
    """Posterior for shared coefficients and all motor intercepts and slopes.

    Columns start with grand mean, common direction half-contrast and
    reversal effect. Then follow all intercept deviations in motor order,
    then all direction half-contrast deviations in the same order.
    """

    motors: tuple[str, ...]
    mean: np.ndarray
    covariance: np.ndarray
    probabilities: np.ndarray
    component_fisher: np.ndarray

    def contrast(self, motor: str, sign: int) -> np.ndarray:
        """Select a prediction in the matched no-reversal condition."""
        if sign not in (-1, 1):
            raise ValueError("invalid direction")
        a: np.ndarray = np.zeros_like(self.mean)
        j: int = self.motors.index(motor)
        a[0] = 1.0
        a[1] = sign
        a[3 + j] = 1.0
        a[3 + len(self.motors) + j] = sign
        return a


def compare_starts(
    rows: tuple[Start, ...],
    y: np.ndarray,
    measurement: np.ndarray,
    prior: tuple[float, float, float],
    prior_sd: tuple[float, float, float],
    grid: tuple[Scales, ...],
) -> Population:
    """Marginalize session and site, then integrate an equal-weight SD grid.

    Measurement includes all propagated common calibration terms. Integrate
    once across trials. The variance Fisher matrix measures local separation
    conditional on the mean prior, averaged over posterior grid mass.
    """
    n: int = len(rows)
    if n < 2 or len({r.movement for r in rows}) != n or not grid:
        raise ValueError("distinct starts and prior scales required")
    if len({r.stratum for r in rows}) != 1 or any(
        r.partition != "discovery" for r in rows
    ):
        raise ValueError("mixed configuration or protected split")
    if len(prior) != 3 or len(prior_sd) != 3:
        raise ValueError("three fixed coefficients required")
    if not all(isfinite(x) for x in prior) or not all(
        isfinite(x) and x > 0 for x in prior_sd
    ):
        raise ValueError("invalid mean prior")
    if (
        y.shape != (n,)
        or measurement.shape != (n, n)
        or not np.isfinite(y).all()
        or not np.isfinite(measurement).all()
        or not np.allclose(measurement, measurement.T, atol=1e-15, rtol=1e-10)
        or np.linalg.eigvalsh(measurement)[0] < -1e-14
    ):
        raise ValueError("invalid observations or measurement covariance")
    motors: tuple[str, ...] = tuple(sorted({r.motor for r in rows}))
    L: int = len(motors)
    motor: np.ndarray = np.array([r.motor for r in rows])
    d: np.ndarray = np.array([r.sign for r in rows])
    prev: np.ndarray = np.array([r.previous for r in rows])
    session: np.ndarray = np.array([r.session for r in rows])
    site: np.ndarray = np.array([r.site for r in rows])
    M: np.ndarray = (motor[:, None] == np.array(motors)).astype(float)
    X: np.ndarray = np.column_stack((np.ones(n), d, d * prev < 0, M, M * d[:, None]))
    K: np.ndarray = np.stack(
        [
            M @ M.T,
            (M @ M.T) * np.outer(d, d),
            np.equal.outer(session, session),
            np.equal.outer(site, site),
            np.eye(n),
        ]
    )
    loc: np.ndarray = np.r_[np.array(prior), np.zeros(2 * L)]
    innovation: np.ndarray = y - X @ loc
    means: list[np.ndarray] = []
    covs: list[np.ndarray] = []
    info: list[np.ndarray] = []
    logs: list[float] = []
    for g in grid:
        tau: np.ndarray = np.array(
            [g.motor, g.motor_direction, g.session, g.site, g.repeat]
        )
        V: np.ndarray = np.diag(np.r_[np.array(prior_sd), np.repeat(tau[:2], L)] ** 2)
        R: np.ndarray = measurement + np.einsum("i,ijk->jk", tau[2:] ** 2, K[2:])
        C: np.ndarray = X @ V @ X.T + R
        try:
            factor: np.ndarray = np.linalg.cholesky(C)
        except np.linalg.LinAlgError as exc:
            raise ValueError("singular observation model") from exc
        W: np.ndarray = np.linalg.solve(factor, np.eye(n))
        gain: np.ndarray = (W @ X @ V).T
        delta: np.ndarray = W @ innovation
        means.append(loc + gain @ delta)
        covs.append(V - gain @ gain.T)
        logs.append(float(-0.5 * (delta @ delta) - np.log(np.diag(factor)).sum()))
        T: np.ndarray = (W @ K @ W.T).reshape(5, -1)
        info.append(0.5 * T @ T.T)
    w: np.ndarray = np.exp(np.array(logs) - max(logs))
    w /= w.sum()
    mu: np.ndarray = w @ np.array(means)
    diff: np.ndarray = np.array(means) - mu
    cov: np.ndarray = np.einsum("i,ijk->jk", w, np.array(covs)) + diff.T @ (
        w[:, None] * diff
    )
    return Population(
        motors, mu, (cov + cov.T) / 2, w, np.einsum("i,ijk->jk", w, np.array(info))
    )
