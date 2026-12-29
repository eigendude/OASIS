# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Hybrid rest-to-rest reference for offline inference on a flat tangent."""

from __future__ import annotations

import numpy as np


Field = float | np.ndarray


def reference(
    elapsed_s: Field,
    duration_s: Field,
    onset_s: Field,
    drive_m_s2: Field,
    powered_rate: Field,
    rolling_m_s2: Field,
    brake_rate: Field,
    *,
    deficit_fraction: Field = 0.0,
    rise_s: Field = 0.02,
    outage: tuple[float, float] | None = None,
) -> np.ndarray:
    """Return displacement, speed and right acceleration along the drive.

    SI inputs broadcast together. Elapsed time is relative to application.
    From mechanical onset, net acceleration at zero speed starts at
    drive * (1 - deficit_fraction) and approaches drive exponentially.
    Powered viscous damping and brake damping are positive rates in 1/s.
    Brake deceleration includes positive dry friction down to the first
    stop. Onset beyond withdrawal represents a stuck trial.

    An optional contact outage uses the same brake law between its two
    application-relative edges. Recovery resumes the powered law from
    the remaining speed. The deficit clock continues through the outage.
    This is a sensitivity hypothesis. No electrical sensor model enters
    this function.
    """
    t, end, start, drive, k, dry, b, loss, rise = np.broadcast_arrays(
        elapsed_s,
        duration_s,
        onset_s,
        drive_m_s2,
        powered_rate,
        rolling_m_s2,
        brake_rate,
        deficit_fraction,
        rise_s,
    )
    if not all(
        np.all(np.isfinite(x)) for x in (t, end, start, drive, k, dry, b, loss, rise)
    ) or np.any(
        (end < 0)
        | (start < 0)
        | (drive < 0)
        | (k <= 0)
        | (dry <= 0)
        | (b <= 0)
        | (loss < 0)
        | (loss > 1)
        | (rise <= 0)
    ):
        raise ValueError("Invalid timing, resistance or forcing")
    u = np.clip(np.minimum(t, end) - start, 0, None)
    zero = np.zeros_like(u)

    def powered(
        h: np.ndarray, v: np.ndarray, offset: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        p = -np.expm1(-k * h) / k
        delta = drive * loss * np.exp(-offset / rise)
        # Divided differences have finite limits at equal rates.
        r = 1 / rise
        close = np.abs(k - r) <= 1e-6 * k
        den = np.where(close, 1, k - r)
        j = np.where(close, h * np.exp(-k * h), (np.exp(-r * h) - np.exp(-k * h)) / den)
        integral = np.where(
            close, (p - h * np.exp(-k * h)) / k, (-np.expm1(-r * h) / r - p) / den
        )
        return (
            v * p + drive * (h - p) / k - delta * integral,
            np.maximum(0, v * np.exp(-k * h) + drive * p - delta * j),
        )

    def coast(h: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        stop = np.log1p(v * b / dry) / b
        d = np.minimum(h, stop)
        p = -np.expm1(-b * d) / b
        return v * p - dry * (d - p) / b, np.where(
            h >= stop, 0, v * np.exp(-b * d) - dry * p
        )

    driving = (t >= start) & (t < end) & (drive > 0)
    if outage is None:
        x, v = powered(u, zero, zero)
    else:
        lo, hi = outage
        if not 0 <= lo < hi < np.inf:
            raise ValueError("Invalid outage")
        driving &= (t < lo) | (t >= hi)
        h1 = np.clip(lo - start, 0, u)
        h2 = np.clip(hi - start, 0, u)
        x1, v1 = powered(h1, zero, zero)
        gap, v2 = coast(h2 - h1, v1)
        x3, v = powered(u - h2, v2, h2)
        x = x1 + gap + x3
    tail, v = coast(np.maximum(t - end, 0), v)
    a = np.where(
        driving,
        drive * (1 - loss * np.exp(-u / rise)) - k * v,
        np.where(v > 0, -dry - b * v, 0),
    )
    return np.stack((x + tail, v, a), axis=-1)
