################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Conditional optical channels for offline withdrawal comparisons."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ContactPrediction:
    """One physical exposure as predicted in each paired dynamics scenario.

    The key identifies original pixels, including source and camera lifetime.
    A replacement has the same key as its parent. Position is in metres.
    Independent SD excludes common effects. Common loadings, also in metres,
    use identical latent axes across sensors. Unknown systematic errors must
    stay outside this conditional calculation.
    """

    key: str
    exposure_ns: int
    position_m: np.ndarray
    independent_sd_m: float
    common_m: np.ndarray


def likelihood(
    contact: ContactPrediction,
    previous: tuple[tuple[ContactPrediction, float, int], ...],
    edges_m: np.ndarray,
    available_ns: int | None,
    deadline_ns: int,
    usable: np.ndarray,
) -> np.ndarray:
    """Return P(no usable sample, bin 1, ...) by scenario at a deadline.

    Previous rows give prediction, measured metres and receipt ns.
    Their values are already in the posterior. Supply only their latest
    delivered revisions on the same information branch. A replacement must
    rebuild from before its parent. Integrate Gaussian common effects given
    the previous residuals without reweighting the worlds a second time.
    Keep dynamics parameters inside each world, outside common_m.
    """
    n = usable.size
    samples = [s for s, _, _ in previous] + [contact]
    if (
        not n
        or usable.shape != (n,)
        or not np.all((0 <= usable) & (usable <= 1))
        or edges_m.ndim != 1
        or not np.all(np.isfinite(edges_m))
        or not np.all(np.diff(edges_m) > 0)
        or type(deadline_ns) is not int
        or deadline_ns <= 0
        or (
            available_ns is not None
            and (type(available_ns) is not int or available_ns < contact.exposure_ns)
        )
        or len({x.key for x in samples}) != len(samples)
        or not all(math.isfinite(value) for _, value, _ in previous)
    ):
        raise ValueError("Invalid channel or reused exposure")
    for x in samples:
        if (
            not x.key
            or type(x.exposure_ns) is not int
            or x.exposure_ns <= 0
            or x.position_m.shape != (n,)
            or not np.isfinite(x.position_m).all()
            or x.common_m.ndim != 1
            or x.common_m.shape != contact.common_m.shape
            or not np.isfinite(x.common_m).all()
            or not 0 < x.independent_sd_m < math.inf
        ):
            raise ValueError("Incomplete exposure or conditional uncertainty")
    if any(
        type(at) is not int or not x.exposure_ns <= at <= deadline_ns
        for x, _, at in previous
    ):
        raise ValueError("Future observation in the posterior")
    out = np.zeros((n, edges_m.size + 2))
    if available_ns is None or available_ns > deadline_ns:
        out[:, 0] = 1
        return out

    center = contact.position_m
    load = contact.common_m
    variance = contact.independent_sd_m**2
    if previous:
        p = np.stack([x.common_m for x, _, _ in previous])
        noise = np.array([x.independent_sd_m for x, _, _ in previous])
        gain = np.linalg.solve(p @ p.T + np.diag(noise**2), p @ load)
        center = center + gain @ np.stack([v - x.position_m for x, v, _ in previous])
        # Sum squares instead of subtracting nearly equal common variances.
        variance += float(np.sum((gain * noise) ** 2))
        load = load - gain @ p
    sd = math.sqrt(variance + float(load @ load))
    if not 0 < sd < math.inf or not np.isfinite(center).all():
        raise ValueError("Unresolved measurement scale")
    cuts = np.zeros((n, edges_m.size + 2))
    cuts[:, -1] = 1
    z = (edges_m[None, :] - center[:, None]) / (sd * math.sqrt(2.0))
    cuts[:, 1:-1] = np.fromiter(
        (0.5 * math.erfc(-v) for v in z.flat), float, count=z.size
    ).reshape(z.shape)
    out[:, 0] = 1 - usable
    out[:, 1:] = usable[:, None] * np.diff(cuts, axis=1)
    return out
