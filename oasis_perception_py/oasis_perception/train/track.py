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

import numpy as np

from .coordinates import calibration
from .coordinates import joint_axes
from .coordinates import rigid
from .coordinates import running_offsets


class Track:
    """The calibrated route and fixed Hallway optical extrinsic."""

    def __init__(self, path: Path) -> None:
        data: dict[str, np.ndarray] = calibration(path, "track")
        self.extra_z: np.ndarray = data.get(
            "construction_z_cov_mm2", np.zeros((79, 79))
        )
        self.joints: np.ndarray = data["joints"]
        self.contact_residual: np.ndarray = data["contact_residual"]
        self.along: np.ndarray = data["along"]
        self.plan_derivative: np.ndarray = data["deriv"]
        self.turn: np.ndarray = data["turn"]
        self.bank: np.ndarray = data["bank"]
        self.from_survey: np.ndarray = rigid(data["from_print"])
        self.hallway: np.ndarray = rigid(data["hallway"])
        self.k: np.ndarray = data["hallway_k"]
        self.d: np.ndarray = data["hallway_d"]
        self.covariance: np.ndarray = data["covariance"]
        if (
            self.along.shape != (79,)
            or self.along[0] != 0
            or not np.isfinite(self.along).all()
            or not np.all(np.diff(self.along) > 0)
            or self.joints.shape != (79, 3)
            or self.contact_residual.shape != (79, 3)
            or self.plan_derivative.shape != (79, 2)
            or self.turn.shape != (79,)
            or not np.all(
                np.linalg.norm(np.diff(self.joints[:, :2], axis=0), axis=1) > 0
            )
            or self.bank.shape != (79,)
            or self.covariance.shape != (79, 3, 3)
            or not np.all(np.linalg.norm(self.plan_derivative, axis=1) > 0)
            or any(
                not np.isfinite(a).all() or not np.allclose(a[0], a[-1])
                for a in (
                    self.joints,
                    self.plan_derivative,
                    self.turn,
                    self.bank,
                    self.covariance,
                    self.contact_residual,
                )
            )
        ):
            raise ValueError("Invalid closed T0 survey")
        self.length: float = float(self.along[-1])

        self.running_surface: np.ndarray = self.joints + running_offsets(
            self.joints, self.turn, self.bank
        )
        self.contact_centers: np.ndarray = self.running_surface + self.contact_residual

    def joint(self, index: int, *, incoming: bool = False) -> np.ndarray:
        """T0 from the mounting surface. Default to the outgoing grade."""
        pose: np.ndarray = np.eye(4)
        pose[:3, :3] = joint_axes(
            self.joints, self.turn, self.bank, index, incoming=incoming
        )
        pose[:3, 3] = self.joints[index]
        return pose

    def tabletop(self, index: int) -> np.ndarray:
        """T0 from Tn. At 0/78 return the wall datum, not the rail foot."""
        if index in (0, 78):
            return np.eye(4)
        return self.projection(index)

    def projection(self, index: int) -> np.ndarray:
        """Horizontal joint foot, including J0 at nominal Y=180 mm."""
        joint: np.ndarray = self.joint(index)
        pose: np.ndarray = np.eye(4)
        x, y = joint[:2, 0] / np.linalg.norm(joint[:2, 0])
        pose[:2, :2] = [[x, -y], [y, x]]
        pose[:2, 3] = joint[:2, 3]
        return pose

    def delta(self, a: float, b: float) -> float:
        """Signed shortest travel from b to a, including across J78."""
        return (a - b + self.length / 2) % self.length - self.length / 2

    def contacts(self, s: np.ndarray) -> np.ndarray:
        """Registered wheel path. Hermite XY and linear height between rail tops."""
        u: np.ndarray = s % self.length
        i: np.ndarray = np.searchsorted(self.along, u, side="right") - 1
        span: np.ndarray = self.along[i + 1] - self.along[i]
        t: np.ndarray = ((u - self.along[i]) / span)[:, None]
        a: np.ndarray = self.contact_centers[i]
        b: np.ndarray = self.contact_centers[i + 1]
        result: np.ndarray = a + (b - a) * t
        result[:, :2] += (
            t
            * (1 - t)
            * (
                (1 - 2 * t) * (a - b)[:, :2]
                + span[:, None]
                * ((1 - t) * self.plan_derivative[i] - t * self.plan_derivative[i + 1])
            )
        )
        return result

    def poses(self, s: np.ndarray) -> np.ndarray:
        """T0-from-car, using a 160 mm effective tracking chord."""
        rear: np.ndarray = self.contacts(s)
        distance: np.ndarray = np.full(len(s), 160.0)
        # Adjust arc distance for the shorter chord on R40 bends
        for _ in range(3):
            chord: np.ndarray = self.contacts(s + distance) - rear
            distance *= 160 / np.linalg.norm(chord, axis=1)
        forward: np.ndarray = chord / np.linalg.norm(chord, axis=1)[:, None]
        left: np.ndarray = np.cross([0.0, 0.0, 1.0], forward)
        left /= np.linalg.norm(left, axis=1)[:, None]
        roll: np.ndarray = np.interp(s % self.length, self.along, self.bank)[:, None]
        left = left * np.cos(roll) + np.cross(forward, left) * np.sin(roll)
        poses: np.ndarray = np.tile(np.eye(4), (len(s), 1, 1))
        poses[:, :3, 0] = forward
        poses[:, :3, 1] = left
        poses[:, :3, 2] = np.cross(forward, left)
        poses[:, :3, 3] = rear
        return poses

    def pose(self, s: float) -> np.ndarray:
        """T0 from car with the rear contact snapped to chainage s."""
        return self.poses(np.array([s]))[0]


class View:
    """Optical-from-T0, camera matrix and optional raw distortion."""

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
            import cv2 as cv

            uv: np.ndarray = cv.projectPoints(
                xyz.reshape(-1, 3), np.zeros(3), np.zeros(3), self.k, self.d
            )[0].reshape(len(poses), -1, 2)
        else:
            uvw: np.ndarray = xyz @ self.k.T
            uv = uvw[:, :, :2] / np.maximum(uvw[:, :, 2:], 1)
        uv[xyz[:, :, 2] <= 1] = -1
        return uv
