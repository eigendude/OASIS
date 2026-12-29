# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline current channel model for synchronous branch waveform hypotheses.

All inputs must share one physical aperture. Samples represent the signals
after bandwidth limitation. The voltage argument is the measured node.
Do not substitute sparse independent taps or a different return voltage.
"""
from dataclasses import dataclass
from math import isfinite
from math import sqrt

import numpy as np

from oasis_control.measurement.feeder import Feeder


@dataclass(frozen=True)
class Aperture:
    """Mean and RMS at the branch, indication, and signed active power."""

    mean_a: float
    rms_a: float
    indicated_mean_a: float
    indicated_rms_a: float
    node_w: float
    indicated_w: float


def observe(
    feeder: Feeder,
    current_a: np.ndarray,
    voltage_v: np.ndarray,
    *,
    sample_count: int,
    span_a: float,
) -> Aperture:
    """Propagate a synchronous aperture with independent zero-mean noise.

    Assumes no clipping and additive residuals independent of voltage.
    Enforce mean-path headroom only. Measured overloads or invalid support
    must be rejected upstream. No instantaneous conversion from IRMS.
    """
    if (
        type(sample_count) is not int
        or sample_count <= 0
        or not (isfinite(span_a) and span_a > 0)
        or current_a.shape != (sample_count,)
        or voltage_v.shape != current_a.shape
        or not np.isfinite(current_a).all()
        or not np.isfinite(voltage_v).all()
        or not np.isrealobj(current_a)
        or not np.isrealobj(voltage_v)
    ):
        raise ValueError("incomplete or invalid support")
    i: np.ndarray = current_a.astype(float)
    v: np.ndarray = voltage_v.astype(float)
    y: np.ndarray = feeder.gain * i + feeder.offset_a
    if np.any(np.abs(y) >= span_a):
        raise ValueError("outside linear range")
    mean: float = float(i.mean())
    second: float = float(np.mean(i * i))
    return Aperture(
        mean,
        sqrt(second),
        float(y.mean()),
        feeder.rms(mean, second),
        float(np.mean(i * v)),
        float(np.mean(y * v)),
    )


@dataclass(frozen=True)
class DriftContrast:
    """Drift-corrected step with conditional variance and restoration gap."""

    shift: float
    sd: float
    restoration: float
    restoration_sd: float


def drift_contrast(
    centers_ns: tuple[int, int, int],
    means: tuple[float, float, float],
    covariance: np.ndarray,
) -> DriftContrast:
    """Compare a middle block against the time-interpolated two baselines.

    The final baseline must be independently identified as restored.
    Covariance is for the three block means. A shared additive datum
    cancels. Curvature and boot effects are separate sensitivity cases.
    """
    a, b, c = centers_ns
    if (
        not a < b < c
        or any(type(t) is not int for t in centers_ns)
        or not all(map(isfinite, means))
        or covariance.shape != (3, 3)
        or not np.isrealobj(covariance)
        or not np.isfinite(covariance).all()
        or not np.allclose(covariance, covariance.T, atol=1e-14, rtol=1e-12)
        or np.linalg.eigvalsh(covariance)[0] < -1e-12
    ):
        raise ValueError("invalid baseline order or covariance")
    w: float = (b - a) / (c - a)
    A: np.ndarray = np.array([[w - 1, 1.0, -w], [-1.0, 0.0, 1.0]])
    delta: np.ndarray = A @ np.array(means)
    sd: np.ndarray = np.sqrt(np.maximum(0.0, np.diag(A @ covariance @ A.T)))
    return DriftContrast(float(delta[0]), float(sd[0]), float(delta[1]), float(sd[1]))
