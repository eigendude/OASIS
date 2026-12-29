# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline causal approach estimation for irregular direct observations."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Exposure:
    """One distinct camera exposure and its controller availability, in ns."""

    source_ns: int
    available_ns: int


@dataclass(frozen=True)
class Estimate:
    """Position, velocity and acceleration in SI at the prediction epoch.

    The 3 by 3 covariance is conditional on the local polynomial and
    supplied noise. Clock, process and unquantified registration errors
    require separate treatment. No motion or rest authorization.
    """

    source_ns: tuple[int, ...]
    decision_ns: int
    at_ns: int
    state: np.ndarray
    covariance: np.ndarray


def support(
    samples: tuple[Exposure, ...],
    decision_ns: int,
    *,
    count: int = 5,
    span_ns: int = 0,
    gap_ns: int = 200_000_000,
) -> tuple[int, ...]:
    """Indices available by decision, from one camera and calibration epoch.

    Use count alone for a fixed history. With a positive span, extend
    back through the first exposure covering that interval. Refuse
    startup, stale observations and gaps. A repeated exposure cannot
    improve the estimate. Input order is original exposure order.
    """
    if (
        any(type(t) is not int for t in (decision_ns, count, span_ns, gap_ns))
        or count < 5
        or span_ns < 0
        or gap_ns <= 0
        or decision_ns <= 0
    ):
        raise ValueError("Invalid optical window")
    indices: list[int] = []
    for i, x in enumerate(samples):
        if type(x.available_ns) is not int:
            raise ValueError("Invalid availability")
        if x.available_ns > decision_ns:
            continue
        if type(x.source_ns) is not int or not 0 < x.source_ns <= x.available_ns:
            raise ValueError("Invalid optical epoch")
        if indices:
            delta: int = x.source_ns - samples[indices[-1]].source_ns
            if delta <= 0:
                raise ValueError("Repeated or unordered source")
            if delta > gap_ns:
                indices.clear()
        indices.append(i)
    if len(indices) < count:
        return ()
    latest: int = samples[indices[-1]].source_ns
    if decision_ns - latest > gap_ns:
        return ()
    begin: int = len(indices) - count
    while begin and latest - samples[indices[begin]].source_ns < span_ns:
        begin -= 1
    if latest - samples[indices[begin]].source_ns < span_ns:
        return ()
    return tuple(indices[begin:])


def estimate(
    samples: tuple[Exposure, ...],
    rear_m: np.ndarray,
    decision_ns: int,
    at_ns: int,
    local_sd_m: float,
    *,
    count: int = 5,
    span_ns: int = 0,
    shared_sd_m: float = 0.0,
    reference_m: np.ndarray | None = None,
    reference_state: np.ndarray | None = None,
    residual_covariance: np.ndarray | None = None,
) -> Estimate | None:
    """Predict to application from original stamps, using only available rows.

    Supply positions as (exposures,) or (exposures, scenarios). A causal
    motor prior supplies nominal positions, the nominal SI state at at_ns
    and residual state covariance there. Construct it from commands and
    confirmations known at decision_ns. The prior is conditional on the
    same shared position offset. This offset is added once, after fitting.
    """
    if (
        type(at_ns) is not int
        or at_ns < decision_ns
        or not 0 < local_sd_m < math.inf
        or not 0 <= shared_sd_m < math.inf
    ):
        raise ValueError("Invalid prediction epoch or uncertainty")
    take: tuple[int, ...] = support(samples, decision_ns, count=count, span_ns=span_ns)
    if not take:
        return None
    if rear_m.ndim not in (1, 2) or len(rear_m) != len(samples):
        raise ValueError("Inconsistent direct observations")
    y: np.ndarray = rear_m[list(take)]
    if not np.isfinite(y).all():
        raise ValueError("Missing selected observation")
    stamps: tuple[int, ...] = tuple(samples[i].source_ns for i in take)
    t: np.ndarray = np.array([(stamp - at_ns) * 1e-9 for stamp in stamps])
    design: np.ndarray = np.column_stack((np.ones_like(t), t, 0.5 * t * t))
    if np.linalg.matrix_rank(design, tol=1e-9) != 3:
        return None
    weights: np.ndarray
    state: np.ndarray
    cov: np.ndarray
    if reference_m is None and reference_state is None and residual_covariance is None:
        weights = np.linalg.pinv(design, rcond=1e-9)
        if not np.allclose(weights @ design, np.eye(3), atol=1e-6):
            return None
        state = weights @ y
        cov = local_sd_m**2 * (weights @ weights.T)
    else:
        if (
            reference_m is None
            or reference_state is None
            or residual_covariance is None
            or reference_m.shape != rear_m.shape
            or reference_state.shape != (3, *y.shape[1:])
        ):
            raise ValueError("Incomplete motor reference")
        p: np.ndarray = residual_covariance
        ref: np.ndarray = reference_m[list(take)]
        if (
            p.shape != (3, 3)
            or not all(np.isfinite(a).all() for a in (ref, reference_state, p))
            or not np.allclose(p, p.T, atol=1e-15, rtol=1e-10)
            or np.linalg.eigvalsh(p).min() < -1e-14
        ):
            raise ValueError("Invalid reference or covariance")
        noise: np.ndarray = np.eye(len(t)) * local_sd_m**2
        weights = np.linalg.solve(design @ p @ design.T + noise, design @ p).T
        state = reference_state + weights @ (y - ref)
        update: np.ndarray = np.eye(3) - weights @ design
        cov = update @ p @ update.T + weights @ noise @ weights.T
    cov[0, 0] += shared_sd_m**2
    if not np.isfinite(state).all() or not np.isfinite(cov).all():
        raise ValueError("Nonfinite estimate")
    return Estimate(stamps, decision_ns, at_ns, state, cov)


def source_masks(sequence: tuple[int, ...]) -> dict[str, tuple[int, ...]]:
    """Indices into a sealed stream in original sensor order, before fitting.

    Require original source sequence identities, including the gaps.
    Split at resets or wraparound outside this routine. Missing or
    invalid measurements remain missing on their original parity.
    Arrival order and new indices after filtering cannot supply parity.
    """
    if not sequence or any(type(n) is not int or n < 0 for n in sequence):
        raise ValueError("Missing source frame identity")
    if any(a >= b for a, b in zip(sequence, sequence[1:])):
        raise ValueError("Ambiguous source order")
    return {
        "full": tuple(range(len(sequence))),
        "even": tuple(i for i, n in enumerate(sequence) if n % 2 == 0),
        "odd": tuple(i for i, n in enumerate(sequence) if n % 2 == 1),
    }
