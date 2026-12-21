################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Retrospective local fits to absolute template observations only."""

from __future__ import annotations

from collections.abc import Iterable
from collections.abc import Iterator
from dataclasses import dataclass
from math import hypot
from math import isfinite

import numpy as np

from .track import Track


@dataclass(frozen=True)
class Detection:
    """One unrefined template result. Camera and source ns identify an image."""

    camera: str
    ns: int
    s_mm: float
    sigma_mm: float
    # Subtract the independently calibrated offset. Registration uncertainty
    # is common within the camera, timing jitter independent per exposure.
    bias_mm: float = 0
    registration_mm: float = 0
    jitter_s: float = 0
    # Set on a known placement or a change of registration
    reset: bool = False

    def __post_init__(self) -> None:
        """Reject invalid source keys and nonphysical uncertainty inputs."""
        if not self.camera or type(self.ns) is not int or self.ns < 0:
            raise ValueError("Invalid source identity")
        if (
            self.sigma_mm <= 0
            or min(self.registration_mm, self.jitter_s) < 0
            or not all(
                map(
                    isfinite,
                    (
                        self.s_mm,
                        self.sigma_mm,
                        self.bias_mm,
                        self.registration_mm,
                        self.jitter_s,
                    ),
                )
            )
        ):
            raise ValueError("Invalid detection or uncertainty")


@dataclass(frozen=True)
class Estimate:
    """One supported epoch. Travel starts anew within each segment."""

    ns: int
    segment: int
    reason: str
    s_mm: float
    unwrapped_mm: float
    travel_mm: float
    v_mm_s: float | None
    a_mm_s2: float | None
    # Covariance ordered as position, speed, acceleration, only fitted axes
    covariance: np.ndarray
    sources: tuple[tuple[str, int], ...]
    support_s: float


def _fit(
    samples: list[Detection], distance: np.ndarray, ns: int, shared_mm: float
) -> tuple[np.ndarray, np.ndarray]:
    dt: np.ndarray = np.array([p.ns - ns for p in samples]) * 1e-9
    # At least two spare times for quadratic residuals, and a bracket
    # for any derivative. No one-sided extrapolation at the boundary.
    count: int = len(np.unique(dt))
    order: int = (2 if count >= 5 else 1) if dt.min() < 0 < dt.max() else 0
    if not order:
        here: np.ndarray = dt == 0
        samples = [p for p, keep in zip(samples, here) if keep]
        dt, distance = dt[here], distance[here]
    design: np.ndarray = np.column_stack((np.ones(len(dt)), dt, dt**2 / 2))[
        :, : order + 1
    ]
    noise: np.ndarray = np.array([p.sigma_mm for p in samples])
    jitter: np.ndarray = np.array([p.jitter_s for p in samples])
    variance: np.ndarray = noise**2
    weight: np.ndarray = 1 / variance
    # Standard Huber cutoff (95% Gaussian efficiency). Two reweightings
    # after the initial least-squares estimate, with first-order timing error.
    for _ in range(3):
        normal: np.ndarray = design.T * weight
        influence: np.ndarray = np.linalg.solve(normal @ design, normal)
        state: np.ndarray = influence @ distance
        residual: np.ndarray = distance - design @ state
        if order:
            rate: np.ndarray = state[1] + dt * (state[2] if order == 2 else 0)
            variance = noise**2 + (rate * jitter) ** 2
        weight = 1 / np.maximum(variance, np.abs(residual) * np.sqrt(variance) / 1.345)
    # Conditional linearization, including a shared survey translation
    # and one common offset per camera. Neither averages down with N.
    covariance: np.ndarray = (influence * variance) @ influence.T
    covariance[0, 0] += shared_mm**2
    for camera in sorted({p.camera for p in samples}):
        offset: np.ndarray = influence @ np.array(
            [p.registration_mm if p.camera == camera else 0 for p in samples]
        )
        covariance += np.outer(offset, offset)
    return state, covariance


def reconstruct(
    track: Track,
    observations: Iterable[Detection],
    *,
    window_ns: int,
    max_gap_ns: int,
    max_speed_mm_s: float,
    shared_mm: float = 0,
) -> Iterator[Estimate]:
    """Fit at distinct optical times, in chronological order.

    Supply a full window width, longest supported gap and optical ambiguity
    envelope. The envelope breaks continuity, never clips a measured speed.
    Inputs from different registrations require explicit reset markers.
    """
    if (
        min(window_ns, max_gap_ns, max_speed_mm_s) <= 0
        or shared_mm < 0
        or not all(map(isfinite, (shared_mm, max_speed_mm_s)))
    ):
        raise ValueError("Invalid reconstruction scale")
    unique: dict[tuple[int, str], Detection] = {}
    for p in observations:
        if type(p) is not Detection:
            raise TypeError("Only absolute camera detections are valid")
        if unique.setdefault((p.ns, p.camera), p) != p:
            raise ValueError("Conflicting observations for one exposure")
    samples: list[Detection] = [unique[k] for k in sorted(unique)]
    times: np.ndarray = np.array([p.ns for p in samples], dtype=np.int64)
    distance: np.ndarray = (
        np.array([p.s_mm - p.bias_mm for p in samples], float) % track.length
    )
    starts: dict[int, str] = {0: "start"}
    for i in range(1, len(samples)):
        a, b = samples[i - 1 : i + 1]
        gap: int = b.ns - a.ns
        step: float = track.delta(distance[i], distance[i - 1])
        # Three standard deviations guard the ambiguity test against noise
        limit: float = gap * 1e-9 * max_speed_mm_s + 3 * hypot(
            a.sigma_mm,
            b.sigma_mm,
            a.registration_mm,
            b.registration_mm,
            max_speed_mm_s * a.jitter_s,
            max_speed_mm_s * b.jitter_s,
        )
        if (
            b.reset
            or gap > max_gap_ns
            or limit >= track.length / 2
            or abs(step) > limit
        ):
            if not gap:
                raise ValueError("Ambiguous simultaneous registrations")
            starts[i] = (
                "reset"
                if b.reset
                else (
                    "gap"
                    if gap > max_gap_ns
                    else (
                        "ambiguous winding"
                        if limit >= track.length / 2
                        else "discontinuity"
                    )
                )
            )
        else:
            distance[i] = distance[i - 1] + step
    radius: int = window_ns // 2
    first: np.ndarray = np.searchsorted(times, times - radius)
    last: np.ndarray = np.searchsorted(times, times + radius, side="right")
    for segment, (lo, hi) in enumerate(zip(starts, [*list(starts)[1:], len(samples)])):
        origin: float = 0
        for i in range(lo, hi):
            ns: int = samples[i].ns
            if i > lo and ns == samples[i - 1].ns:
                continue
            left: int = max(lo, int(first[i]))
            right: int = min(hi, int(last[i]))
            block: list[Detection] = samples[left:right]
            state, cov = _fit(block, distance[left:right], ns, shared_mm)
            if len(state) == 1:
                block = [p for p in block if p.ns == ns]
            position: float = float(state[0])
            if i == lo:
                origin = position
            yield Estimate(
                ns,
                segment,
                starts.get(i, ""),
                position % track.length,
                position,
                position - origin,
                float(state[1]) if len(state) > 1 else None,
                float(state[2]) if len(state) > 2 else None,
                cov,
                tuple((p.camera, p.ns) for p in block),
                (block[-1].ns - block[0].ns) * 1e-9,
            )
