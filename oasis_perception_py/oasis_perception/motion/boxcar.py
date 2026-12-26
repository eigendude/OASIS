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
from oasis_perception.motion.geometry import CORNERS
from oasis_perception.motion.geometry import DEFAULT_FACE_MM
from oasis_perception.motion.geometry import EDGE_ROW
from oasis_perception.motion.geometry import PITCH_MM
from oasis_perception.motion.geometry import SIZE
from oasis_perception.motion.geometry import TRACK_MM


def _lower_grid(gray: np.ndarray, predicted: np.ndarray) -> bool:
    """Verify the two omitted rows to the right of a partially hidden print."""
    # Four rightmost corners in both rows. Require alternating saddle points
    # close to the projection. A row shift can fit all 32 upper corners but
    # cannot predict both remaining rows on the 9 by 7 print.
    coords: np.ndarray = (
        predicted.reshape(6, 8, 2)[4:, 4:].reshape(-1, 2).astype(np.float32)
    )
    if not np.all((coords >= 10) & (coords < np.array(SIZE) - 10)):
        return False
    # The grid has at least 24 pixels per cell here. Use a quarter-cell
    # radius and allow two pixels for lens residuals and pixel rounding.
    refined: np.ndarray = cv2.cornerSubPix(
        gray, coords.copy(), (6, 6), (-1, -1), (3, 30, 0.01)
    )
    if not np.all(np.linalg.norm(refined - coords, axis=1) <= 2):
        return False
    for index, (x, y) in enumerate(np.rint(refined).astype(int)):
        values: list[float] = [
            np.median(gray[j - 2 : j + 3, i - 2 : i + 3])
            for j in (y - 6, y + 6)
            for i in (x - 6, x + 6)
        ]
        black: list[float] = [values[0], values[3]]
        white: list[float] = [values[1], values[2]]
        if (index // 4 + index % 4) % 2:
            black, white = white, black
        if max(black) >= min(white):
            return False
    return True


def _top_border(
    gray: np.ndarray, rotation: np.ndarray, shift: np.ndarray, p: np.ndarray
) -> bool:
    """Identify the first row independently of an older camera pose."""
    # Whole-width 8x4 corners alone can skip two rows without changing
    # phase. Check all nine columns of paper a quarter pitch above the
    # print, and alternating phase in every complete row of the seed.
    points: np.ndarray = (
        np.array([(x - 4, y, 0) for y in (-3.75, -3, -2, -1, 0) for x in range(9)])
        * PITCH_MM
    )
    pixels: np.ndarray = cv2.projectPoints(points, rotation, shift, p, None)[0].reshape(
        -1, 2
    )
    if not np.all((pixels >= 2) & (pixels < np.array(SIZE) - 3)):
        return False
    samples: np.ndarray = np.array(
        [
            np.median(gray[y - 2 : y + 3, x - 2 : x + 3])
            for x, y in np.rint(pixels).astype(int)
        ]
    ).reshape(5, 9)
    dark: np.ndarray = np.indices((4, 9)).sum(axis=0) % 2 == 0
    black: np.ndarray = np.where(dark, samples[1:], -np.inf).max(axis=0)
    white: np.ndarray = np.where(dark, np.inf, samples[1:]).min(axis=0)
    return bool(np.all(np.minimum(samples[0], white) >= black + 7))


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
    # Right-handed wall frame in mm, x right, y up, z toward the track.
    # The optical frame of the rectified camera is right, down, forward.
    camera_from_board: np.ndarray
    face_mm: float

    @classmethod
    def calibrate(
        cls,
        camera: dict[str, Any],
        empty: np.ndarray,
        face_mm: float = DEFAULT_FACE_MM,
        *,
        tilted_from: "SideView | None" = None,
        top_border: bool = False,
    ) -> "SideView":
        """Fit the print, optionally using only its top four rows after a tilt.

        Use either a full anchor for a tilt or the observed top margin.
        It never changes the stream that reports actual board occlusion.
        """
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
        if top_border and tilted_from is not None:
            raise ValueError("Choose one registration method")
        pattern: tuple[int, int] = (
            (CORNERS[0], 4) if top_border or tilted_from is not None else CORNERS
        )
        found: bool
        corners: np.ndarray
        found, corners = cv2.findChessboardCornersSB(
            gray, pattern, flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if not found:
            raise ValueError("Missing calibration corners")
        corners = corners.reshape(-1, 2)
        if corners[0, 0] > corners[-1, 0]:
            corners = corners[::-1].copy()
        # Put the origin half way between the central corners
        grid: np.ndarray = np.indices(CORNERS).T.reshape(-1, 2)
        points: np.ndarray = np.zeros((len(grid), 3))
        points[:, :2] = (grid - grid.mean(axis=0)) * PITCH_MM
        # Keep the origin of the full print. A cropped grid has a different
        # centroid, and the fit residual cannot detect an integer row shift.
        full_grid: np.ndarray = points
        points = points[: len(corners)]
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
        extrinsic: np.ndarray = np.eye(4)
        extrinsic[:3, :3] = axes @ np.diag([1.0, -1.0, -1.0])
        extrinsic[:3, 3] = shift[:, 0]
        if top_border and (
            corners[-1, 1] <= corners[0, 1] or not _top_border(gray, rotation, shift, p)
        ):
            raise ValueError("Ambiguous print origin or checker phase")
        if tilted_from is not None:
            prior: np.ndarray = tilted_from.camera_from_board
            old_center: np.ndarray = -prior[:3, :3].T @ prior[:3, 3]
            center: np.ndarray = -extrinsic[:3, :3].T @ extrinsic[:3, 3]
            if (
                tilted_from.face_mm != face_mm
                or not np.isfinite(center).all()
                or (
                    np.linalg.norm(center - old_center) >= PITCH_MM / 2
                    and not _lower_grid(
                        gray, cv2.projectPoints(full_grid, rotation, shift, p, None)[0]
                    )
                )
            ):
                raise ValueError("Ambiguous row registration after tilt")
        return cls(maps, np.linalg.inv(plane), error, distance, extrinsic, face_mm)

    def registered(self, current: "SideView") -> "SideView":
        """Sample today's raw frames in the original side-panel coordinates."""
        # Map each reference pixel to millimeters on the visible face, then
        # into the new rectified camera. Compose both remaps at the panel
        # depth so camera translation preserves parallax relative to the wall.
        if current.face_mm != self.face_mm:
            raise ValueError("Panel depth changed between views")
        transform: np.ndarray = np.linalg.solve(current.inverse, self.inverse)
        corners: np.ndarray = np.array(
            [[[0.0, 0.0], [639.0, 0.0], [639.0, 479.0], [0.0, 479.0]]]
        )
        projected: np.ndarray = cv2.perspectiveTransform(corners, transform)
        # Bound extrapolation over the image, then require full coverage
        # of the local track window used for leading and trailing edges.
        if not np.isfinite(projected).all() or np.max(np.abs(projected - corners)) > 64:
            raise ValueError("Camera moved outside the local registration range")

        window: np.ndarray = np.array(
            [[[35.0, 272.0], [510.0, 272.0], [510.0, 380.0], [35.0, 380.0]]]
        )
        mapped: np.ndarray = cv2.perspectiveTransform(window, transform)
        if not (np.all(mapped >= 0) and np.all(mapped < np.array(SIZE) - 1)):
            raise ValueError("Panel window outside current view")

        def compose(channel: np.ndarray) -> np.ndarray:
            return cv2.warpPerspective(
                channel,
                transform,
                SIZE,
                flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                borderValue=-1,
            )

        return SideView(
            (compose(current.maps[0]), compose(current.maps[1])),
            self.inverse,
            current.residual_px,
            current.board_mm,
            current.camera_from_board,
            current.face_mm,
        )

    def registered_tilt(self, anchor: "SideView", current: "SideView") -> "SideView":
        """Register through the last full view and reject lost tracking pixels."""
        # Each step has its own displacement and extrapolation checks. Only
        # maps are composed here. The live frame still gets one resampling.
        result: SideView = self.registered(anchor.registered(current))
        for channel, limit in zip(result.maps, SIZE):
            roi: np.ndarray = channel[216:430, 35:592]
            if not np.all((roi >= 0) & (roi < limit - 1)):
                raise ValueError("Tilt cropped the tracking area")
            # Catch partially interpolated border values from either step.
            if any(np.max(np.abs(np.diff(roi, axis=i))) > 2 for i in (0, 1)):
                raise ValueError("Discontinuous tilt map")
        return result

    def rectify(self, raw: np.ndarray) -> np.ndarray:
        if raw.shape != (SIZE[1], SIZE[0], 3) or raw.dtype != np.uint8:
            raise ValueError("Expected an unrectified BGR8 Station frame")
        return cv2.remap(raw, *self.maps, cv2.INTER_LINEAR)

    def horizontal_mm(self, x: int, row: int = EDGE_ROW) -> float:
        """Return board-parallel position, increasing toward image right."""
        return self.panel_xyz(x, row)[0]

    def panel_xyz(self, x: int, row: int = EDGE_ROW) -> tuple[float, float, float]:
        """Intersect a tracking pixel with the assumed side, in wall mm."""
        ray: np.ndarray = self.inverse @ np.array([x, row, 1.0])
        if not np.isfinite(ray).all() or ray[2] <= 0:
            raise ValueError("Panel intersection behind camera or undefined")
        return float(ray[0] / ray[2]), -float(ray[1] / ray[2]), self.face_mm

    def left_cell_at_track(self) -> float:
        """X of the sightline to the left column center at track depth."""
        camera: np.ndarray = self.camera_from_board
        center: np.ndarray = -camera[:3, :3].T @ camera[:3, 3]
        left: float = -CORNERS[0] * PITCH_MM / 2
        return left + (float(center[0]) - left) * TRACK_MM / self.board_mm

    def optical_xyz(self, point: tuple[float, float, float]) -> np.ndarray:
        """Transform a wall point into the present rectified camera frame."""
        return (self.camera_from_board @ np.array([*point, 1.0]))[:3]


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
