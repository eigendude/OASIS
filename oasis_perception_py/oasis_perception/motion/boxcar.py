################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Sideways displacement at a striped wagon's trailing edge."""

from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np


# Station's 9 by 7 square calibration print, at full size
CORNERS: tuple[int, int] = (8, 6)
PITCH_MM: float = 25.0
SIZE: tuple[int, int] = (640, 480)
# Right edge of the camera-facing yellow panel, above the black stripe
EDGE_ROW: int = 318
# Four studs of body width put the visible side two studs nearer the lens
DEFAULT_FACE_MM: float = 185.0 + 2 * 8.0


@dataclass(frozen=True)
class SideView:
    """Fixed camera pose for straight track parallel to the print."""

    # Raw BGR to rectified pixel maps at Station SD resolution
    maps: tuple[np.ndarray, np.ndarray]
    # Rectified pixel to horizontal and vertical mm relative to board center
    inverse: np.ndarray
    # RMS distance in rectified pixels between observed and fitted corners
    residual_px: float
    # Perpendicular distance from lens center to the checkerboard, in mm
    board_mm: float

    @classmethod
    def calibrate(
        cls, camera: dict[str, Any], empty: np.ndarray, face_mm: float = DEFAULT_FACE_MM
    ) -> "SideView":
        """Fit the empty board once, then move its plane toward the lens."""
        if (
            camera["model"] != "plumb_bob"
            or (camera["width"], camera["height"]) != SIZE
            or empty.shape != (SIZE[1], SIZE[0], 3)
        ):
            raise ValueError("Expected the raw Station SD view and calibration")
        k: np.ndarray = np.asarray(camera["k"], float).reshape(3, 3)
        p: np.ndarray = np.asarray(camera["p"], float).reshape(3, 4)[:, :3]
        d: np.ndarray = np.asarray(camera["d"], float)
        rect: np.ndarray = np.asarray(camera["r"], float).reshape(3, 3)
        if (
            not all(np.isfinite(x).all() for x in (k, p, d, rect))
            or min(k[0, 0], k[1, 1], p[0, 0], p[1, 1]) <= 0
        ):
            raise ValueError("Invalid camera intrinsics")
        maps: tuple[np.ndarray, np.ndarray] = cv2.initUndistortRectifyMap(
            k, d, rect, p, SIZE, cv2.CV_32FC1
        )
        corrected: np.ndarray = cv2.remap(empty, *maps, cv2.INTER_LINEAR)
        # A saturated blue or red LED can make luminance nearly black
        gray: np.ndarray = cv2.normalize(
            corrected.max(axis=2), None, 0, 255, cv2.NORM_MINMAX
        )
        found: bool
        corners: np.ndarray
        found, corners = cv2.findChessboardCornersSB(
            gray, CORNERS, flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if not found:
            raise ValueError("Need an unobstructed calibration frame")
        corners = corners.reshape(-1, 2)
        if corners[0, 0] > corners[-1, 0]:
            corners = corners[::-1].copy()
        # Put the origin half way between the central corners
        grid: np.ndarray = np.indices(CORNERS).T.reshape(-1, 2)
        points: np.ndarray = np.zeros((len(grid), 3))
        points[:, :2] = (grid - grid.mean(axis=0)) * PITCH_MM
        rotation: np.ndarray
        shift: np.ndarray
        found, rotation, shift = cv2.solvePnP(points, corners, p, None)
        if not found:
            raise ValueError("No board pose")
        axes: np.ndarray = cv2.Rodrigues(rotation)[0]
        distance: float = float(axes[:, 2] @ shift[:, 0])
        fitted: np.ndarray = cv2.projectPoints(points, rotation, shift, p, None)[
            0
        ].reshape(-1, 2)
        error: float = float(np.sqrt(np.mean(np.sum((fitted - corners) ** 2, axis=1))))
        # Reject a poor fit exceeding one pixel RMS or an impossible depth
        if not (error <= 1.0 and 0 < face_mm < distance):
            raise ValueError("Unreliable board fit or face depth")
        origin: np.ndarray = shift[:, 0] - face_mm * axes[:, 2]
        plane: np.ndarray = p @ np.column_stack((axes[:, :2], origin))
        return cls(maps, np.linalg.inv(plane), error, distance)

    def rectify(self, raw: np.ndarray) -> np.ndarray:
        if raw.shape != (SIZE[1], SIZE[0], 3) or raw.dtype != np.uint8:
            raise ValueError("Expected an unrectified BGR8 Station frame")
        return cv2.remap(raw, *self.maps, cv2.INTER_LINEAR)

    def horizontal_mm(self, x: int, row: int = EDGE_ROW) -> float:
        """Return board-parallel position, increasing toward image right."""
        ray: np.ndarray = self.inverse @ np.array([x, row, 1.0])
        return float(ray[0] / ray[2])


def side_edge(rectified: np.ndarray) -> int | None:
    """Find the right end of the yellow panel, even when its left end exits."""
    # The yellow panel reflects red and green. Compare to the dark stripe
    # at row 333, avoiding blue spill from the wall. Average each band
    # vertically to reduce low-light noise from the cycling LEDs
    band: np.ndarray = (
        rectified[EDGE_ROW - 6 : EDGE_ROW + 48, :, 1:].astype(np.float32).mean(axis=2)
    )
    dark: np.ndarray = band[18:24].mean(axis=0)
    above: np.ndarray = band[2:10].mean(axis=0) - dark
    below: np.ndarray = band[40:46].mean(axis=0) - dark
    # Require bright material on both sides of the stripe. Use a
    # 1.5 px blur and ignore contrasts below six 8-bit levels
    score: np.ndarray = cv2.GaussianBlur(
        np.minimum(above, below)[None, :], (7, 1), 1.5
    )[0]
    contrast: float = float(np.percentile(score, 90))
    mask: np.ndarray = (score >= max(6.0, 0.4 * contrast)).astype(np.uint8)
    # Bridge short interruptions from trim, up to 18 px at this scale
    mask = cv2.morphologyEx(mask[None, :], cv2.MORPH_CLOSE, np.ones((1, 19), np.uint8))[
        0
    ]
    runs: np.ndarray = np.flatnonzero(np.diff(np.r_[0, mask, 0])).reshape(-1, 2)
    # A complete body spans about 330 px. Require roughly a quarter of
    # that width and reject split candidates or a cropped right edge
    matches: np.ndarray = runs[(runs[:, 1] - runs[:, 0]) >= 80]
    if len(matches) != 1:
        return None
    left: int = int(matches[0, 0])
    right: int = int(matches[0, 1])
    if right - left > 380 or right > SIZE[0] - 5:
        return None
    # Tilt and reflections can hide the last quarter of the stripe.
    # Search up to 80 px outward from the stripe and refine with
    # a 6 px horizontal intensity drop centered on the upper side edge
    profile: np.ndarray = cv2.GaussianBlur(band[1:11].mean(axis=0)[None, :], (9, 1), 2)[
        0
    ]
    drop: np.ndarray = profile[:-6] - profile[6:]
    start: int = right - 10
    index: int = start + int(np.argmax(drop[start : right + 80]))
    # A flat or very dim region provides no reliable measurement
    if drop[index] < max(3, 0.18 * contrast):
        return None
    return index + 3
