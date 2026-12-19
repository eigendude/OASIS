################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Two-camera registration on the straight through J1. Distances are mm."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2 as cv
import numpy as np


def transform(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def project(camera: np.ndarray, k: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Project points into a rectified pinhole camera."""
    uvw: np.ndarray = transform(camera, points) @ k.T
    return uvw[:, :2] / uvw[:, 2:]


def camera_pose(
    tags: np.ndarray, quads: dict[int, np.ndarray], k: np.ndarray
) -> np.ndarray | None:
    """Fit optical-from-world from distinct complete tag quads in one exposure."""
    ids: list[int] = [i for i in quads if 0 <= i < len(tags)]
    # Require the nearby WORLD and two independent room landmarks
    if 0 not in ids or len(ids) < 3:
        return None
    xyz: np.ndarray = tags[ids].reshape(-1, 3)
    uv: np.ndarray = np.vstack([quads[i] for i in ids]).astype(float)
    if (
        not np.isfinite(uv).all()
        or not np.isfinite(k).all()
        or min(k[0, 0], k[1, 1]) <= 0
    ):
        return None
    # A 4 px inlier limit allows the surveyed paper and lens residuals
    ok, r, t, _ = cv.solvePnPRansac(xyz, uv, k, None, reprojectionError=4.0)
    if not ok:
        return None
    error: np.ndarray = cv.projectPoints(xyz, r, t, k, None)[0][:, 0] - uv
    good: np.ndarray = np.max(np.linalg.norm(error, axis=1).reshape(-1, 4), axis=1) < 5
    if not good[ids.index(0)] or good.sum() < 3:
        return None
    keep: np.ndarray = np.repeat(good, 4)
    r, t = cv.solvePnPRefineLM(xyz[keep], uv[keep], k, None, r, t)
    m: np.ndarray = np.eye(4)
    m[:3, :3] = cv.Rodrigues(r)[0]
    m[:3, 3] = t.ravel()
    if not np.isfinite(m).all() or np.min(transform(m, xyz[keep])[:, 2]) <= 0:
        return None
    return m


def _grid(side: bool, margin: int) -> np.ndarray:
    # Survey crops start at 157 mm along the side or 15 mm across the end,
    # at 118 mm height. Both are sampled at two pixels per millimeter
    start: int = 157 if side else 15
    stop: int = 1 if side else -15
    u, v = np.meshgrid(
        np.arange(start + margin, stop - margin, -0.5), np.arange(118, 41, -0.5)
    )
    return _panel(u.ravel(), v.ravel(), side)


def _panel(u: np.ndarray, v: np.ndarray, side: bool) -> np.ndarray:
    # Visible wall at two studs from center. Rear wall 1 mm behind axle
    if side:
        return np.column_stack((u, np.full_like(u, 16), v))
    return np.column_stack((-np.ones_like(u), u, v))


def _sample(red: np.ndarray, uv: np.ndarray) -> np.ndarray:
    return cv.remap(
        red, uv.astype(np.float32).reshape(154, -1, 2), None, cv.INTER_LINEAR
    )


def _score(image: np.ndarray, reference: np.ndarray) -> float:
    return float(cv.matchTemplate(image, reference, cv.TM_CCOEFF_NORMED)[0, 0])


def _detail(image: np.ndarray) -> np.ndarray:
    # Remove horizontal stripes so the door and grab rails determine travel
    return (image - image.mean(axis=1, keepdims=True)).astype(np.float32)


@dataclass(frozen=True)
class Side:
    """Station observation. Travel is rear axle X in mm, panel is red intensity."""

    travel: float
    panel: np.ndarray


def _flow(
    ref: np.ndarray, image: np.ndarray, side: bool
) -> tuple[np.ndarray, np.ndarray] | None:
    """Track distinctive corners on each orthorectified face in half-mm pixels."""
    a: np.ndarray = cv.normalize(ref, None, 0, 255, cv.NORM_MINMAX)
    b: np.ndarray = cv.normalize(image, None, 0, 255, cv.NORM_MINMAX)
    corners: np.ndarray | None = cv.goodFeaturesToTrack(a, 40, 0.025, 9)
    if corners is None:
        return None
    moved, ok, err = cv.calcOpticalFlowPyrLK(
        a, b, corners, None, winSize=(19, 19), maxLevel=1
    )
    good: np.ndarray = (
        (ok == 1) & (err < 32) & (np.linalg.norm(moved - corners, axis=2) < 12)
    ).ravel()
    if good.sum() < 4:
        return None
    u, v = corners[good, 0].T
    pts: np.ndarray = _panel((157 if side else 15) - u * 0.5, 118 - v * 0.5, side)
    return pts, (moved - corners)[good, 0] * -0.5


def _adjust(pairs: list[tuple[np.ndarray, np.ndarray, np.ndarray, int]]) -> np.ndarray:
    """Linearized rigid pose fit about the rear wheel contact at J1."""
    # Soft rail constraints in radians and mm limit poorly observed axes
    prior: np.ndarray = np.diag(1 / np.array([0.035, 0.025, 0.03, 2.0, 1.5, 1.0]))
    rows: list[np.ndarray] = [prior]
    shifts: list[np.ndarray] = [np.zeros(6)]
    for points, motion, eye, normal in pairs:
        # Intersect sight lines with the nominal panel to differentiate
        # projected displacement with respect to the six rigid motion axes
        rays: np.ndarray = points - eye
        basis: np.ndarray = np.eye(3)
        jac: np.ndarray = (
            basis - rays[:, :, None] / rays[:, normal, None, None] * basis[normal]
        )
        rot: np.ndarray = np.cross(basis[:, None, :], points).transpose(1, 2, 0)
        design: np.ndarray = np.concatenate(
            (rot, np.broadcast_to(basis, rot.shape)), axis=2
        )
        # The narrow end has lower pixel density than the Station side
        sigma: float = 0.85 if normal == 1 else 1.8
        rows.append((jac @ design)[:, [1 - normal, 2]].reshape(-1, 6) / sigma)
        shifts.append(motion.ravel() / sigma)
    step: np.ndarray = np.linalg.lstsq(
        np.vstack(rows), np.concatenate(shifts), rcond=None
    )[0]
    m: np.ndarray = np.eye(4)
    m[:3, :3] = cv.Rodrigues(step[:3])[0]
    m[:3, 3] = step[3:]
    return m


class Registration:
    """Surveyed tag corners and two fixed appearance references at J1."""

    def __init__(self, path: Path) -> None:
        with np.load(path) as survey:
            self.tags: np.ndarray = survey["world_tags"]
            self.track: np.ndarray = survey["world_track"]
            self.side: np.ndarray = survey["side"]
            self.end: np.ndarray = survey["end"]
            self.station_k: np.ndarray = survey["station_k"]
            self.station_d: np.ndarray = survey["station_d"]
            e: np.ndarray = survey["station"]
        self.origin: np.ndarray = np.linalg.inv(e)[:3, 3]
        # Only search where the entire car side fits in the Station view
        self.margin: int = 55
        self.side_uv: np.ndarray = cv.projectPoints(
            _grid(True, self.margin),
            cv.Rodrigues(e[:3, :3])[0],
            e[:3, 3],
            self.station_k,
            self.station_d,
        )[0][:, 0]
        self.end_xyz: np.ndarray = _grid(False, 0)

    def locate(self, red: np.ndarray) -> Side | None:
        """Find a complete side panel in a raw 640 by 480 Station exposure."""
        if red.shape != (480, 640):
            return None
        strip: np.ndarray = _sample(red, self.side_uv)
        corr: np.ndarray = cv.matchTemplate(strip, self.side, cv.TM_CCOEFF_NORMED)[0]
        shift: int = int(np.argmax(corr))
        crop: np.ndarray = strip[:, shift : shift + self.side.shape[1]]
        # Reject stripe-only matches and loss of either end of the side panel
        if corr[shift] < 0.70 or _score(_detail(crop), _detail(self.side)) < 0.43:
            return None
        if (
            min(
                _score(a, b)
                for a, b in zip(np.hsplit(crop, 2), np.hsplit(self.side, 2))
            )
            < 0.60
        ):
            return None
        return Side(self.margin - shift * 0.5, crop)

    def fuse(
        self, side: Side, red: np.ndarray, k: np.ndarray, camera: np.ndarray
    ) -> np.ndarray | None:
        """Require a matching end on Falcon. Return world-from-car or no pose."""
        initial: np.ndarray = self.track.copy()
        initial[:3, 3] += side.travel * initial[:3, 0]
        optical: np.ndarray = camera @ initial
        eye: np.ndarray = np.linalg.inv(optical)[:3, 3]
        # Limit foreshortening to views of the actual rear face
        if eye[0] >= 0 or abs(eye[1]) > -eye[0] or optical[2, 3] < 200:
            return None
        uv: np.ndarray = project(optical, k, self.end_xyz)
        if np.any(uv < 0) or np.any(uv >= np.array(red.shape[::-1]) - 1):
            return None
        crop: np.ndarray = _sample(red, uv)
        if (
            _score(crop, self.end) < 0.60
            or _score(_detail(crop), _detail(self.end)) < 0.2
        ):
            return None
        front = _flow(self.side, side.panel, True)
        rear = _flow(self.end, crop, False)
        if front is None or rear is None:
            return None
        correction: np.ndarray = _adjust(
            [(*front, self.origin - [side.travel, 0, 0], 1), (*rear, eye, 0)]
        )
        return initial @ correction
