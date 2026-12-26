################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Closed rail survey in millimeters. Chainage starts at J0."""

from __future__ import annotations

from pathlib import Path

import cv2 as cv
import numpy as np


# J1 is the contact midpoint, one brick (three 3.2 mm plates) above
# the support plane. All distances in this survey are millimetres.
BASE_FRAME: str = "J1_base"
J1_HEIGHT_MM: float = 9.6


class Track:
    """The calibrated route and fixed Hallway optical extrinsic."""

    def __init__(self, path: Path) -> None:
        with np.load(path) as data:
            self.joints: np.ndarray = data["joints"]
            self.along: np.ndarray = data["along"]
            self.slope: np.ndarray = data["deriv"]
            self.world: np.ndarray = np.eye(4)
            self.world[2, 3] = J1_HEIGHT_MM
            # Only the original survey files use the print-based axes.
            self.from_survey: np.ndarray = self.world @ np.linalg.inv(data["world"])
            axes: np.ndarray = self.from_survey[:3, :3]
            self.hallway: np.ndarray = data["hallway"]
            self.k: np.ndarray = data["hallway_k"]
            self.d: np.ndarray = data["hallway_d"]
            self.covariance: np.ndarray = axes @ data["covariance"] @ axes.T
        self.length: float = float(self.along[-1])

    def delta(self, a: float, b: float) -> float:
        """Signed shortest travel from b to a, including across J78."""
        return (a - b + self.length / 2) % self.length - self.length / 2

    def points(self, s: np.ndarray) -> np.ndarray:
        """Periodic cubic Hermite XY with linear grades between supports."""
        u: np.ndarray = s % self.length
        i: np.ndarray = np.searchsorted(self.along, u, side="right") - 1
        span: np.ndarray = self.along[i + 1] - self.along[i]
        t: np.ndarray = ((u - self.along[i]) / span)[:, None]
        a: np.ndarray = self.joints[i]
        b: np.ndarray = self.joints[i + 1]
        result: np.ndarray = a + (b - a) * t
        result[:, :2] += (
            t
            * (1 - t)
            * (
                (1 - 2 * t) * (a - b)[:, :2]
                + span[:, None] * ((1 - t) * self.slope[i] - t * self.slope[i + 1])
            )
        )
        return result

    def poses(self, s: np.ndarray) -> np.ndarray:
        """Track-from-car, with the two outer axle contacts 160 mm apart."""
        rear: np.ndarray = self.points(s)
        distance: np.ndarray = np.full(len(s), 160.0)
        # Adjust arc distance for the shorter chord on R40 bends
        for _ in range(3):
            chord: np.ndarray = self.points(s + distance) - rear
            distance *= 160 / np.linalg.norm(chord, axis=1)
        forward: np.ndarray = chord / np.linalg.norm(chord, axis=1)[:, None]
        left: np.ndarray = np.cross([0.0, 0.0, 1.0], forward)
        left /= np.linalg.norm(left, axis=1)[:, None]
        poses: np.ndarray = np.tile(np.eye(4), (len(s), 1, 1))
        poses[:, :3, 0] = forward
        poses[:, :3, 1] = left
        poses[:, :3, 2] = np.cross(forward, left)
        poses[:, :3, 3] = rear
        return poses

    def pose(self, s: float) -> np.ndarray:
        """J1_base from car with the rear contact snapped to chainage s."""
        return self.world @ self.poses(np.array([s]))[0]


class View:
    """Optical-from-track, camera matrix and optional raw distortion."""

    def __init__(
        self, camera: np.ndarray, k: np.ndarray, d: np.ndarray | None = None
    ) -> None:
        self.camera: np.ndarray = camera
        self.k: np.ndarray = k
        self.d: np.ndarray | None = d

    def project(self, poses: np.ndarray, points: np.ndarray) -> np.ndarray:
        """Project a batch of car-local points, one row per track pose."""
        optical: np.ndarray = self.camera @ poses
        xyz: np.ndarray = (
            points @ optical[:, :3, :3].transpose(0, 2, 1) + optical[:, None, :3, 3]
        )
        if self.d is not None:
            uv: np.ndarray = cv.projectPoints(
                xyz.reshape(-1, 3), np.zeros(3), np.zeros(3), self.k, self.d
            )[0].reshape(len(poses), -1, 2)
        else:
            uvw: np.ndarray = xyz @ self.k.T
            uv = uvw[:, :, :2] / np.maximum(uvw[:, :, 2:], 1)
        uv[xyz[:, :, 2] <= 1] = -1
        return uv
