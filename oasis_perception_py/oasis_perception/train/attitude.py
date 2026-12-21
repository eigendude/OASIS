################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Stabilize the measured orientation only while both cameras track the car."""

from __future__ import annotations

import cv2 as cv
import numpy as np


class AttitudeFilter:
    """Smooth on SO(3) using exposure times in ns and track travel in mm."""

    def __init__(self) -> None:
        self.previous: int = 0
        self.travel: float = 0.0
        self.mean: np.ndarray = np.eye(3)
        self.output: np.ndarray = np.eye(3)
        self.count: int = 0

    def reset(self) -> None:
        self.count = 0

    def update(self, stamp: int, travel: float, rotation: np.ndarray) -> np.ndarray:
        dt: float = (stamp - self.previous) * 1e-9
        self.previous = stamp
        # Reacquire after half a second or motion beyond Station's pixel noise
        if not self.count or not 0 < dt < 0.5 or abs(travel - self.travel) > 2.0:
            self.travel = travel
            self.mean = rotation.copy()
            self.output = self.mean
            self.count = 1
            return self.output
        self.count += 1
        delta: np.ndarray = cv.Rodrigues(self.mean.T @ rotation)[0]
        # Parked scatter was 0.3 to 0.6 degrees per axis. Average over
        # 0.85 s at rest and follow changes above 2 degrees in 0.10 s
        moving: bool = bool(np.linalg.norm(delta) > np.deg2rad(2))
        tau: float = 0.10 if moving else 0.85
        gain: float = max(1 / self.count, 1 - np.exp(-dt / tau))
        self.mean = self.mean @ cv.Rodrigues(gain * delta)[0]
        # Suppress sub-noise changes in the smoothed rotation, including
        # spurious Euler wrap near zero. Position is never held or filtered.
        distance: float = float(
            np.linalg.norm(cv.Rodrigues(self.output.T @ self.mean)[0])
        )
        if moving or distance > np.deg2rad(0.38):
            self.output = self.mean
        return self.output
