# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Passive Station print diagnostics in distorted pixels, outside control."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from .boxcar import _top_border
from .geometry import CORNERS
from .geometry import PITCH_MM
from .geometry import SIZE


@dataclass(frozen=True)
class BoardAudit:
    """Evidence for checking a fixed mount. No stripe registration authority."""

    # Missing, ambiguous, rejected, partial or full print, independent of age
    state: str
    # Detected raw pixels in row-major order, with the top row first
    corners: np.ndarray
    # Euclidean raw pixel residual at each corner of the all-row fit
    errors: np.ndarray
    # Lower row errors in pixels when fitting only the four upper rows
    withheld: np.ndarray
    # Optical from print (right, up, toward camera), mm, for usable fits
    transform: np.ndarray | None


def audit_board(camera: dict[str, Any], image: np.ndarray) -> BoardAudit:
    """Fit visible full-width rows, checking phase against the top margin.

    Keep the full board origin when lower rows are hidden. Withheld errors
    measure extrapolation within this image, not independent axle accuracy.
    Do not supply these results to the running edge detector.
    """
    if (
        camera["model"] != "plumb_bob"
        or (camera["width"], camera["height"]) != SIZE
        or image.shape != (*SIZE[::-1], 3)
        or image.dtype != np.uint8
    ):
        raise ValueError("Expected a raw Station SD exposure")
    k: np.ndarray = np.asarray(camera["k"], float).reshape(3, 3)
    d: np.ndarray = np.asarray(camera["d"], float).ravel()
    if (
        d.size not in (4, 5, 8, 12, 14)
        or not np.isfinite(d).all()
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
        or not np.array_equal(k[2], [0, 0, 1])
    ):
        raise ValueError("Invalid raw lens")
    gray: np.ndarray = image.max(axis=2)
    width, height = CORNERS
    # Four visible rows are required by the existing phase test
    seed: int = width * 4
    empty: np.ndarray = np.empty(0)
    rows: int
    found: bool
    corners: np.ndarray
    for rows in range(height, 3, -1):
        found, corners = cv2.findChessboardCornersSB(
            gray, (width, rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if found:
            break
    else:
        return BoardAudit("missing", empty.reshape(0, 2), empty, empty, None)
    corners = corners.reshape(-1, 2)
    if corners[0, 0] > corners[-1, 0]:
        corners = corners[::-1].copy()
    grid: np.ndarray = np.indices(CORNERS).T.reshape(-1, 2)
    points: np.ndarray = np.zeros((len(corners), 3))
    points[:, :2] = (grid[: len(corners)] - grid.mean(axis=0)) * PITCH_MM
    r: np.ndarray
    t: np.ndarray
    found, r, t = cv2.solvePnP(points, corners, k, d)
    if not found:
        return BoardAudit("rejected", corners, empty, empty, None)
    # The border test expects an undistorted image and its camera matrix
    if corners[-1, 1] <= corners[0, 1] or not _top_border(
        cv2.undistort(gray, k, d), r, t, k
    ):
        return BoardAudit("ambiguous", corners, empty, empty, None)

    def residual(rotation: np.ndarray, shift: np.ndarray) -> np.ndarray:
        pixels: np.ndarray = cv2.projectPoints(points, rotation, shift, k, d)[0]
        return np.linalg.norm(pixels.reshape(-1, 2) - corners, axis=1)

    errors: np.ndarray = residual(r, t)
    withheld: np.ndarray = empty
    if len(points) > seed:
        rotation: np.ndarray
        shift: np.ndarray
        found, rotation, shift = cv2.solvePnP(points[:seed], corners[:seed], k, d)
        if not found:
            return BoardAudit("rejected", corners, errors, empty, None)
        withheld = residual(rotation, shift)[seed:]
    axes: np.ndarray = cv2.Rodrigues(r)[0]
    # As in SideView, reject a nonphysical depth or over one pixel RMS
    if not (
        np.isfinite(withheld).all()
        and axes[:, 2] @ t[:, 0] > 0
        and np.mean(errors**2) <= 1
    ):
        return BoardAudit("rejected", corners, errors, withheld, None)
    mat: np.ndarray = np.eye(4)
    mat[:3, :3] = axes @ np.diag([1, -1, -1])
    mat[:3, 3] = t[:, 0]
    return BoardAudit(
        "full" if rows == height else "partial", corners, errors, withheld, mat
    )
