################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""First-order conditioning of correlated vector and rigid measurements."""

from __future__ import annotations

import cv2 as cv
import numpy as np
from oasis_perception.spatial import skew

from .factors import Estimate
from .factors import propagate


def residual(a: Estimate, b: Estimate) -> Estimate:
    """Left SO(3) log and separate centre displacement, in parent axes."""
    rotation: np.ndarray = a.mean[:3, :3] @ b.mean[:3, :3].T
    # atan2 retains small angles where matrix-to-vector has a dead band
    sine: np.ndarray = (rotation - rotation.T)[[2, 0, 1], [1, 2, 0]] / 2
    norm: float = float(np.linalg.norm(sine))
    cosine: float = float((np.trace(rotation) - 1) / 2)
    if cosine <= 0:
        raise ValueError("Outside local rotation chart")
    angle: float = float(np.arctan2(norm, cosine))
    log: np.ndarray = sine * (angle / norm) if norm else sine
    w: np.ndarray = skew(log)
    # Inverse left Jacobian. Use its series before cotangent cancellation
    factor: float = (
        1 / 12 + angle**2 / 720
        if angle < np.finfo(float).eps ** 0.25
        else (1 - angle / 2 / np.tan(angle / 2)) / angle**2
    )
    j: np.ndarray = np.eye(6)
    j[3:, 3:] += -w / 2 + factor * w @ w
    k: np.ndarray = -j.copy()
    k[3:, 3:] = -j[3:, 3:] @ rotation
    return propagate(np.r_[a.mean[:3, 3] - b.mean[:3, 3], log], (a, j), (b, k))


def condition(target: Estimate, residual: Estimate) -> Estimate:
    """One joint linearized update. Reuse the SAME innovation
    on every correlated state, once. Do not update the physical datum.
    """
    c: np.ndarray = residual.cross(residual)
    if np.linalg.matrix_rank(c) != residual.size:
        raise ValueError("Unidentified innovation dispersion")
    gain: np.ndarray = -np.linalg.solve(c, residual.cross(target)).T
    if not np.any(gain):
        return target
    delta: np.ndarray = gain @ residual.mean
    if target.mean.ndim == 2:
        mean: np.ndarray = target.mean.copy()
        mean[:3, 3] += delta[:3]
        # Convert the additive correction to fixed-axis errors at the new mean.
        rot, derivative = cv.Rodrigues(delta[3:])
        mean[:3, :3] = rot @ mean[:3, :3]
        j: np.ndarray = np.eye(6)
        j[3:, 3:] = rot
        gain[3:] = (
            np.column_stack(
                [(v.reshape(3, 3) @ rot.T)[[2, 0, 1], [1, 2, 0]] for v in derivative]
            )
            @ gain[3:]
        )
    else:
        mean = target.mean + delta
        j = np.eye(target.size)
    return propagate(mean, (target, j), (residual, gain))
