# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""One fixed side-view calibration for the native and decoded print."""

from __future__ import annotations

import cv2 as cv
import numpy as np

from oasis_control.measurement.support import Row


def _rigid(value: object) -> np.ndarray:
    pose: np.ndarray = np.asarray(value, dtype=float)
    if (
        pose.shape != (4, 4)
        or not np.isfinite(pose).all()
        or not np.allclose(pose[3], [0, 0, 0, 1], rtol=0, atol=1e-12)
    ):
        raise ValueError("Expected finite rigid transform in mm")
    rotation: np.ndarray = pose[:3, :3]
    if np.linalg.det(rotation) <= 0 or not np.allclose(
        rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-7
    ):
        raise ValueError("Invalid Station rotation")
    return pose


def centers(mapping: Row, info: Row) -> np.ndarray:
    """Project 9 by 7 cell centres once using the pinned T0 contact pose."""
    k: np.ndarray = np.asarray(mapping["K"], dtype=float)
    d: np.ndarray = np.asarray(mapping["D"], dtype=float)
    if not (
        mapping["size"] == [info["width"], info["height"]] == [640, 480]
        and k.shape == (3, 3)
        and d.shape == (5,)
        and np.array_equal(k.ravel(), info["k"])
        and np.array_equal(d, info["d"])
    ):
        raise ValueError("Station lens or grid changed")
    camera: np.ndarray = _rigid(mapping["camera_from_T0_mm"]) @ _rigid(
        mapping["print_in_T0_mm"]
    )

    # The 8 by 6 inner lattice is inset half a 25 mm square from
    # the outside cell centres. Board X points right and Y points up.
    def project(w: int, h: int) -> np.ndarray:
        xyz: np.ndarray = np.array(
            [
                [25.0 * (x - (w - 1) / 2), 25.0 * ((h - 1) / 2 - y), 0.0]
                for y in range(h)
                for x in range(w)
            ]
        )
        points: np.ndarray = xyz @ camera[:3, :3].T + camera[:3, 3]
        if not np.all(points[:, 2] > 0):
            raise ValueError("Print behind Station")
        return cv.projectPoints(points, np.zeros(3), np.zeros(3), k, d)[0]

    uv: np.ndarray = np.array(mapping["grid_px"], dtype=float)
    if uv.shape != (24, 2) or not np.all((uv >= [8, 8]) & (uv < [632, 172])):
        raise ValueError("Cropped native grid")
    errors: np.ndarray = np.linalg.norm(project(8, 6)[:24, 0] - uv, axis=1)
    if not (np.median(errors) <= 0.8 and errors.max() <= 2):
        raise ValueError("Native print and contact pose disagree")
    cells: np.ndarray = project(9, 7)
    # Preserve the complete 3 px sampling pattern and bilinear footprint
    if not np.all((cells >= [3, 3]) & (cells < [636, 476])):
        raise ValueError("Cropped occupancy grid")
    return cells
