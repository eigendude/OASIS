# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Shadow Station return forecasts on paired electrical and mechanical draws."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from oasis_control.measurement.startup import reference


if TYPE_CHECKING:
    from oasis_control.train.returning import Return


@dataclass(frozen=True)
class Anchor:
    """Joint state at epoch_ns, including inputs through input_through_ns.

    Each row is a single draw shared with Pulse, including any common
    registration errors. The exposure may precede a distributed estimate.
    Optical and electrical revisions are pinned in the joint lineage ID.
    """

    lineage: str
    epoch_ns: int
    input_through_ns: int
    exposure_ns: int
    received_ns: int
    rear_m: np.ndarray
    speed_m_s: np.ndarray
    weight: np.ndarray


@dataclass(frozen=True)
class Pulse:
    """One polarity from rest. Electrical edges are offsets from issue.

    A pending edge is a hypothesis. Keep physical rates independent of
    the voltage observation filter. A zero drive draw models no traction.
    """

    lineage: str
    issue_ns: int
    known_ns: int
    pwm: int
    applied_s: np.ndarray
    zero_s: np.ndarray
    delay_s: np.ndarray
    net_m_s2: np.ndarray
    power_rate: np.ndarray
    dry_m_s2: np.ndarray
    brake_rate: np.ndarray


@dataclass(frozen=True)
class Fix:
    """Direct optical position with independent conditional scatter only."""

    exposure_ns: int
    available_ns: int
    rear_m: float
    sd_m: float


@dataclass(frozen=True)
class Forecast:
    """Rows remain aligned. No forecast constitutes direct motion evidence."""

    current: np.ndarray
    cut: np.ndarray
    rest_m: np.ndarray
    weights: np.ndarray
    exposures: tuple[int, ...]
    worst_innovation_sd: float
    effective_draws: float


def _validate(a: Anchor, p: Pulse, now: int) -> None:
    epochs: tuple[int, ...] = (
        a.epoch_ns,
        a.exposure_ns,
        a.input_through_ns,
        a.received_ns,
        p.issue_ns,
        p.known_ns,
        now,
    )
    if (
        any(type(t) is not int or t <= 0 for t in epochs)
        or not a.exposure_ns <= a.epoch_ns == a.input_through_ns <= a.received_ns <= now
        or not p.issue_ns <= p.known_ns <= now
        or type(p.pwm) is not int
        or not 0 < abs(p.pwm) <= 255
        or not a.lineage
        or a.lineage != p.lineage
    ):
        raise ValueError("Incompatible lineage or decision epoch")
    fields = (
        a.rear_m,
        a.speed_m_s,
        a.weight,
        p.applied_s,
        p.zero_s,
        p.delay_s,
        p.net_m_s2,
        p.power_rate,
        p.dry_m_s2,
        p.brake_rate,
    )
    if (
        a.weight.ndim != 1
        or not a.weight.size
        or any(x.shape != a.weight.shape or not np.isfinite(x).all() for x in fields)
        or any(np.any(x < 0) for x in (a.weight, p.applied_s, p.delay_s, p.net_m_s2))
        or any(np.any(x <= 0) for x in (p.power_rate, p.dry_m_s2, p.brake_rate))
        or not 0 < a.weight.sum() < math.inf
        or np.any(p.zero_s < p.applied_s)
        or np.any(a.speed_m_s * p.pwm < 0)
    ):
        raise ValueError("Unsupported pulse or inconsistent joint samples")


def _path(a: Anchor, p: Pulse, seconds: float | np.ndarray) -> np.ndarray:
    # Split the suffix at breakaway and withdrawal. For a moving anchor
    # include the homogeneous velocity term, then stop at first zero.
    begin = (a.epoch_ns - p.issue_ns) * 1e-9
    sign = 1 if p.pwm > 0 else -1
    u = sign * a.speed_m_s
    start = p.applied_s + p.delay_s
    if np.all(u == 0):
        origin = np.maximum(begin, p.applied_s)
        state = reference(
            seconds - origin,
            np.maximum(p.zero_s - origin, 0),
            np.maximum(start - origin, 0),
            p.net_m_s2,
            p.power_rate,
            p.dry_m_s2,
            p.brake_rate,
        )
        state *= sign
        state[..., 0] += a.rear_m
        return state
    if np.any((u > 0) & (begin < start) & (begin < p.zero_s)):
        raise ValueError("Moving before modeled onset")
    k = p.power_rate
    b = p.brake_rate
    c = p.dry_m_s2
    h = np.maximum(0, np.minimum(seconds, p.zero_s) - np.maximum(begin, start))
    integral = -np.expm1(-k * h) / k
    v = u * np.exp(-k * h) + p.net_m_s2 * integral
    x = u * integral + p.net_m_s2 * (h - integral) / k
    coast = np.maximum(0, seconds - np.maximum(begin, p.zero_s))
    stop = np.log1p(b * v / c) / b
    elapsed = np.minimum(coast, stop)
    j = -np.expm1(-b * elapsed) / b
    x += v * j - c * (elapsed - j) / b
    v = np.where(coast >= stop, 0, v * np.exp(-b * elapsed) - c * j)
    acc = np.where(
        (seconds >= start) & (seconds < p.zero_s),
        p.net_m_s2 - k * v,
        np.where(v > 0, -c - b * v, 0),
    )
    return np.stack((a.rear_m + sign * x, sign * v, sign * acc), axis=-1)


def forecast(
    a: Anchor, p: Pulse, decision_ns: int, fixes: tuple[Fix, ...] = ()
) -> Forecast:
    """Roll forward from one anchor with an as-of optical likelihood.

    Recompute from the same joint prior for each decision. Supply only
    direct independent innovations after the anchor. If an earlier fix
    arrives late, roll back the anchor before calling. Never fuse an
    overlapping posterior or use a sample simply because it was exposed.
    """
    _validate(a, p, decision_ns)
    visible = sorted(
        (f for f in fixes if f.available_ns <= decision_ns), key=lambda f: f.exposure_ns
    )
    seen = a.epoch_ns
    w = a.weight / a.weight.sum()
    worst = 0.0
    for f in visible:
        if (
            type(f.exposure_ns) is not int
            or type(f.available_ns) is not int
            or not seen < f.exposure_ns <= f.available_ns
            or not math.isfinite(f.rear_m)
            or not 0 < f.sd_m < math.inf
        ):
            raise ValueError("Rollback required or invalid optical fix")
        seen = f.exposure_ns
        pred = _path(a, p, (seen - p.issue_ns) * 1e-9)[:, 0]
        mean = w @ pred
        sd = math.sqrt(w @ ((pred - mean) ** 2) + f.sd_m**2)
        worst = max(worst, float(abs(mean - f.rear_m) / sd))
        # Robust Student t(4) likelihood. Keep unsupported innovations visible.
        log_w = -2.5 * np.log1p(((pred - f.rear_m) / f.sd_m) ** 2 / 4)
        w = w * np.exp(log_w - log_w[w > 0].max())
        if not 0 < w.sum() < math.inf:
            raise ValueError("No joint support")
        w /= w.sum()
    now = (decision_ns - p.issue_ns) * 1e-9
    prior_cut = p.zero_s < (a.epoch_ns - p.issue_ns) * 1e-9
    current = _path(a, p, now)
    cut = _path(a, p, np.maximum(p.zero_s, (a.epoch_ns - p.issue_ns) * 1e-9))
    speed = abs(cut[:, 1])
    duration = np.log1p(speed * p.brake_rate / p.dry_m_s2) / p.brake_rate
    rest = cut[:, 0] + np.sign(p.pwm) * (speed - p.dry_m_s2 * duration) / p.brake_rate
    # A state received mid-coast can predict the remaining tail but
    # cannot recover the earlier velocity at electrical zero.
    cut[prior_cut] = np.nan
    return Forecast(
        current,
        cut,
        rest,
        w,
        tuple(f.exposure_ns for f in visible),
        worst,
        float(1 / (w @ w)),
    )


def stopping_loss(
    result: Forecast,
    target_m: np.ndarray,
    direction: int,
    overshoot: float,
    tolerance_m: float,
) -> tuple[float, float]:
    """Expected asymmetric excess travel in m and mass inside tolerance."""
    if (
        direction not in (-1, 1)
        or not 1 <= overshoot < math.inf
        or not 0 <= tolerance_m < math.inf
        or target_m.shape != result.rest_m.shape
        or not np.isfinite(target_m).all()
    ):
        raise ValueError("Unsupported Station objective")
    error = direction * (result.rest_m - target_m)
    loss = np.maximum(0, abs(error) - tolerance_m) * np.where(error > 0, overshoot, 1)
    return float(result.weights @ loss), float(
        result.weights @ (abs(error) <= tolerance_m)
    )


def shadow(
    worker: Return,
    anchor: Anchor,
    pulse: Pulse,
    now_ns: int,
    fixes: tuple[Fix, ...],
    registration_m: np.ndarray,
    overshoot: float,
) -> tuple[Forecast, float, float]:
    """Compare an isolated return leg with its own rear goal, read only.

    Use a replay worker at the original decision, on its first constant
    command. A later command needs a fresh history. Pass paired goal
    offsets in the same rear coordinate and on the same lap. This sidecar
    has no access to the actuator, observation gates or profile selection.
    """
    if (
        worker.index != 1
        or len(worker.route) < 2
        or worker.route[0] != 0
        or not 0 < worker.issued <= pulse.issue_ns
        or worker.zero
        or worker.route[1] * worker.profile.sign != pulse.pwm
        or (worker.confirmed and not pulse.issue_ns <= worker.confirmed <= now_ns)
        or registration_m.shape != anchor.weight.shape
    ):
        raise ValueError("Not a matching initial Station leg")
    prediction = forecast(anchor, pulse, now_ns, fixes)
    loss, inside = stopping_loss(
        prediction,
        worker.goal + registration_m,
        worker.profile.sign,
        overshoot,
        worker.dock.half,
    )
    return prediction, loss, inside
