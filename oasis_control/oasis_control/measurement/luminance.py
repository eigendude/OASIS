# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Offline pixel-integrated localization of isolated luminance transitions."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Localization:
    """Conditional profile fit in pixels and original luminance units.

    Edge zero is the center of the first pixel. The covariance order is
    [dark-side baseline, signed contrast, edge, log blur scale]. This
    working covariance excludes transfer, row, exposure and calibration
    errors. Correlated pixels can make it optimistic.
    """

    edge_px: float
    scale_px: float
    contrast: float
    covariance: np.ndarray
    residual: np.ndarray
    weights: np.ndarray


def profile(x: np.ndarray, edge: float, scale: float) -> np.ndarray:
    """Mean logistic transition across unit pixels at the given centers."""
    if not (0 < scale < np.inf and np.isfinite(edge) and np.isfinite(x).all()):
        raise ValueError("finite pixel geometry required")
    d = x - edge
    return scale * (
        np.logaddexp(0, (d + 0.5) / scale) - np.logaddexp(0, (d - 0.5) / scale)
    )


def localize(y: np.ndarray, noise: float) -> Localization:
    """Fit a single isolated edge by robust, reweighted Gauss-Newton.

    Caller supplies a contiguous, unsaturated single-edge crop with
    plateaus at both ends and a positive noise floor in luminance units.
    The fitted blur summarizes optics, pixel response and motion. An
    accepted fit does not establish a physical contact or a shutter time.
    """
    v = np.asarray(y, dtype=float)
    if v.ndim != 1 or len(v) < 10 or not np.isfinite(v).all() or not 0 < noise < np.inf:
        raise ValueError("invalid luminance samples")
    left, right = float(np.median(v[:3])), float(np.median(v[-3:]))
    if abs(right - left) < 6 * noise:
        raise ValueError("insufficient contrast")
    x = np.arange(len(v), dtype=float)
    start = np.argmin(abs(v - (left + right) * 0.5))
    p = np.array([left, right - left, float(start), np.log(0.65)])

    def evaluate(a: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        base, height, edge, log_scale = a
        scale = np.exp(log_scale)
        step = profile(x, edge, scale)
        high = (x + 0.5 - edge) / scale
        low = (x - 0.5 - edge) / scale
        s1 = 0.5 + 0.5 * np.tanh(0.5 * high)
        s0 = 0.5 + 0.5 * np.tanh(0.5 * low)
        jac = np.stack(
            (
                np.ones_like(x),
                step,
                height * (s0 - s1),
                height * (step - scale * (high * s1 - low * s0)),
            ),
            axis=1,
        )
        err = v - (base + height * step)
        w = np.minimum(1.0, 1.5 * noise / np.maximum(abs(err), noise))
        return err, w, jac

    for _ in range(40):
        e, w, H = evaluate(p)
        delta, _, rank, _ = np.linalg.lstsq(
            H * np.sqrt(w[:, None]), e * np.sqrt(w), rcond=1e-10
        )
        if rank < 4:
            raise ValueError("unresolved edge")
        delta *= min(1, 1 / max(1, abs(delta[2]), abs(delta[3]) * 2))
        p += delta
        if not 1 <= p[2] <= len(v) - 2 or not -4 < p[3] < 3:
            raise ValueError("edge outside crop")
        if np.linalg.norm(delta) < 1e-6:
            break
    else:
        raise ValueError("edge failed to converge")
    e, w, H = evaluate(p)
    if np.sum(w < 0.5) > 0.25 * len(v) or min(p[2], len(v) - 1 - p[2]) < 2 * np.exp(
        p[3]
    ):
        raise ValueError("poor edge support")
    cov = np.linalg.inv(H.T @ (w[:, None] * H)) * max(
        noise**2, float(w @ (e**2)) / (len(v) - 4)
    )
    return Localization(float(p[2]), float(np.exp(p[3])), float(p[1]), cov, e, w)
