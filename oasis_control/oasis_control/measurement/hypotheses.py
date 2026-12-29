################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Receipt-bounded replay of conditional longitudinal motion hypotheses."""

from __future__ import annotations

from collections.abc import Callable
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Fix:
    """One source revision with integer exposure and availability epochs in ns.

    A missing position retracts that source and exposure. Only a final
    position supplies direct support. Variance in m² excludes any shared
    datum carried outside this conditional filter.
    """

    source: str
    exposure: int
    available: int
    position: float | None
    variance: float
    provisional: bool = False


def visible(events: Iterable[Fix], deadline: int, *, exact: bool = False) -> list[Fix]:
    """Resolve delivered replacements before sorting by exposure.

    Use a separate stream per identity and calibration interval. The caller
    supplies original delivery order, including the tie order at one ns.
    """
    selected: dict[tuple[int, str], Fix] = {}
    last: int = 0
    for event in events:
        if event.available > deadline:
            continue
        if event.available < last or not 0 < event.exposure <= event.available:
            raise ValueError("Inconsistent delivery timeline")
        last = event.available
        key: tuple[int, str] = event.exposure, event.source
        if event.position is None or (exact and event.provisional):
            selected.pop(key, None)
        else:
            selected[key] = event
    return [selected[key] for key in sorted(selected)]


@dataclass(frozen=True)
class Components:
    """Conditional Gaussian states, one per persistent scenario.

    Mass sums to one. Mean rows contain metres and signed m/s. Covariance
    has one 2 by 2 matrix per row in matching squared and product units.
    """

    mass: np.ndarray
    mean: np.ndarray
    covariance: np.ndarray

    def moments(self) -> tuple[np.ndarray, np.ndarray]:
        """Include both within-scenario and between-scenario covariance."""
        center: np.ndarray = self.mass @ self.mean
        delta: np.ndarray = self.mean - center
        within: np.ndarray = np.einsum("i,ijk->jk", self.mass, self.covariance)
        return center, within + delta.T @ (self.mass[:, None] * delta)


@dataclass(frozen=True)
class Forecast:
    """Affine transform per scenario over an exact interval.

    Matrix maps [m, m/s] to the next state. Offset has the same units as
    the state. Noise is conditional process covariance for that interval.
    """

    matrix: np.ndarray
    offset: np.ndarray
    noise: np.ndarray


@dataclass(frozen=True)
class Correction:
    """One position update at exposure with all scenarios retained.

    Residual in m and innovation variance in m² precede the correction.
    Cross is Cov(previous, current | previous observations) per scenario.
    """

    fix: Fix
    residual: np.ndarray
    variance: np.ndarray
    prior: Components
    posterior: Components
    cross: np.ndarray


def _check(state: Components) -> None:
    n: int = state.mass.size
    cov: np.ndarray = state.covariance
    if (
        state.mass.shape != (n,)
        or state.mean.shape != (n, 2)
        or cov.shape != (n, 2, 2)
        or not np.all(np.isfinite(state.mean))
        or not np.isclose(state.mass.sum(), 1, rtol=1e-12, atol=1e-12)
        or not np.all(state.mass >= 0)
        or not np.all(np.isfinite(cov))
        or not np.allclose(cov, cov.swapaxes(1, 2), rtol=1e-10, atol=1e-15)
        or np.min(np.linalg.eigvalsh(cov)) < -1e-14
    ):
        raise ValueError("Invalid conditional states")


def replay(
    initial: Components,
    start: int,
    deadline: int,
    events: Iterable[Fix],
    transition: Callable[[int, int], Forecast],
    *,
    exact: bool = False,
) -> tuple[Components, list[Correction]]:
    """Condition on each distinct visible fix once and predict to deadline.

    Rebuild from a prior independent of the supplied observations at each
    deadline. Transition must use only the input tape visible at that
    deadline and compose across actuator edges. This produces a prediction,
    never new direct evidence. Keep shared biases separate.
    """
    if deadline < start:
        raise ValueError("Prediction before origin")
    _check(initial)
    state: Components = initial
    trace: list[Correction] = []
    epoch: int = start

    def predict(end: int) -> tuple[Components, np.ndarray]:
        if end < epoch:
            raise ValueError("Observation precedes prior")
        if end == epoch:
            return state, state.covariance
        step: Forecast = transition(epoch, end)
        _check(Components(state.mass, step.offset, step.noise))
        if step.matrix.shape != state.covariance.shape:
            raise ValueError("Invalid transition shape")
        cross: np.ndarray = state.covariance @ step.matrix.swapaxes(1, 2)
        prior: Components = Components(
            state.mass,
            np.einsum("ijk,ik->ij", step.matrix, state.mean) + step.offset,
            step.matrix @ cross + step.noise,
        )
        _check(prior)
        return prior, cross

    for fix in visible(events, deadline, exact=exact):
        if fix.position is None or not np.isfinite(fix.variance) or fix.variance <= 0:
            raise ValueError("Missing measurement uncertainty")
        prior, cross = predict(fix.exposure)
        epoch = fix.exposure
        residual: np.ndarray = fix.position - prior.mean[:, 0]
        variance: np.ndarray = prior.covariance[:, 0, 0] + fix.variance
        # Relative Gaussian log likelihood. Zero mass remains zero
        with np.errstate(divide="ignore"):
            log_mass: np.ndarray = (
                np.log(prior.mass) - (residual**2 / variance + np.log(variance)) / 2
            )
        mass: np.ndarray = np.exp(log_mass - np.max(log_mass))
        gain: np.ndarray = prior.covariance[:, :, 0] / variance[:, None]
        # Joseph form preserves the position and velocity cross term
        left: np.ndarray = np.eye(2) - gain[:, :, None] * np.array([1.0, 0.0])
        state = Components(
            mass / mass.sum(),
            prior.mean + gain * residual[:, None],
            left @ prior.covariance @ left.swapaxes(1, 2)
            + fix.variance * gain[:, :, None] * gain[:, None, :],
        )
        _check(state)
        trace.append(Correction(fix, residual, variance, prior, state, cross))
    return predict(deadline)[0], trace
