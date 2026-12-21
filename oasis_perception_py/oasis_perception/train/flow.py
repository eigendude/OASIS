################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Temporal optical flow constrained to the projected route."""

from __future__ import annotations

from dataclasses import dataclass

import cv2 as cv
import numpy as np

from .track import Track
from .track import View


# Bounds of the two yellow panels in the measured model, in mm
BODY: np.ndarray = np.array(
    [[x, y, z] for x in (-1, 159) for y in (-16, 16) for z in (41, 120)], float
)


@dataclass(frozen=True)
class Fix:
    """Rear axle chainage and one-sigma visual localization error, both mm."""

    s: float
    sigma: float
    # Signed LK speed and standard deviation in mm/s. Negative sigma
    # indicates an unavailable or rejected velocity observation.
    speed: float = 0.0
    speed_sigma: float = -1.0
    cameras: int = 0
    # Source of accepted displacement (ns), zero for unavailable or external
    flow_from_ns: int = 0


def motion(
    before: np.ndarray, after: np.ndarray, hull: np.ndarray
) -> np.ndarray | None:
    """Robust pixel displacement of corners inside the previous car silhouette."""
    # Bound both pyramids to the previous body and a 48 px motion margin
    x, y = np.maximum(0, np.floor(hull.min(0)).astype(int) - 48)
    r, b = np.minimum(before.shape[::-1], np.ceil(hull.max(0)).astype(int) + 49)
    if r - x < 15 or b - y < 15:
        return None
    hull = hull - [x, y]
    before = before[y:b, x:r]
    after = after[y:b, x:r]
    mask: np.ndarray = np.zeros_like(before)
    cv.fillConvexPoly(mask, cv.convexHull(np.rint(hull).astype(np.int32)), 255)
    # Stay off the edges where stationary background can dominate a patch
    mask = cv.erode(mask, np.ones((3, 3), np.uint8))
    corners: np.ndarray | None = cv.goodFeaturesToTrack(before, 55, 0.015, 3, mask=mask)
    if corners is None or len(corners) < 4:
        return None
    moved, ok, err = cv.calcOpticalFlowPyrLK(
        before, after, corners, None, winSize=(15, 15), maxLevel=3
    )
    back, valid, _ = cv.calcOpticalFlowPyrLK(
        after, before, moved, None, winSize=(15, 15), maxLevel=3
    )
    # Reject failed tracks, high patch error and >1 px round trip error
    good: np.ndarray = (
        (ok == 1)
        & (valid == 1)
        & (err < 24)
        & (np.linalg.norm(back - corners, axis=2) < 1)
    ).ravel()
    if good.sum() < 4:
        return None
    offsets: np.ndarray = (moved - corners)[good, 0]
    median: np.ndarray = np.median(offsets, axis=0)
    inliers: np.ndarray = np.linalg.norm(offsets - median, axis=1) < 1.5
    if inliers.sum() < max(4, len(offsets) * 0.55):
        return None
    return np.median(offsets[inliers], axis=0)


class Flow:
    """One camera, increasing exposure timestamps, no prediction across a miss."""

    def __init__(self, track: Track) -> None:
        self.track: Track = track
        self.t: int = 0
        self.s: float = 0.0
        self.image: np.ndarray | None = None
        self.hull: np.ndarray = np.empty((0, 2))

    def reset(self) -> None:
        self.image = None

    def update(self, t: int, image: np.ndarray, view: View, fix: Fix) -> Fix:
        """Re-anchor every prediction to an independent visual detection."""
        gray: np.ndarray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
        s: float = fix.s
        self.speed: float = 0.0
        self.speed_sigma: float = -1.0
        gap: float = (t - self.t) * 1e-9
        # A quarter second is the longest usable frame gap at 10-15 Hz
        if (
            self.image is not None
            and self.image.shape == gray.shape
            and 0 < gap < 0.25
            and abs(self.track.delta(s, self.s)) < 110
        ):
            step = motion(self.image, gray, self.hull)
            if step is not None:
                s = self.refine(step, view, fix, gap)
        self.s = s % self.track.length
        self.hull = view.project(self.track.poses(np.array([self.s])), BODY)[0]
        self.image = gray
        start: int = self.t if self.speed_sigma > 0 else 0
        self.t = t
        return Fix(self.s, fix.sigma, self.speed, self.speed_sigma, flow_from_ns=start)

    def refine(self, step: np.ndarray, view: View, fix: Fix, gap: float) -> float:
        # Reproject the old pose to remove camera motion. Estimate pixels/mm
        # by central differences over 8 mm, one LEGO stud
        uv: np.ndarray = view.project(
            self.track.poses(self.s + np.array([-4, 0, 4])), BODY
        )
        velocity: np.ndarray = (uv[2] - uv[0]).mean(0) / 8
        displacement: np.ndarray = step - (uv[1] - self.hull).mean(0)
        # A 1 px error above 25 mm is too large for useful refinement
        scale: float = float(velocity @ velocity)
        if scale < 0.04**2:
            return fix.s
        ds: float = float(displacement @ velocity) / scale
        error: float = self.track.delta(fix.s, self.s + ds)
        # Reject transverse motion, jumps and false locks on stationary clutter
        if np.linalg.norm(displacement - velocity * ds) > 2 or abs(error) > max(
            3.0, min(28.0, fix.sigma * 2.5)
        ):
            return fix.s
        # Allow half a pixel of tracking error and a 25 mm/s floor.
        self.speed = ds / gap
        self.speed_sigma = max(25.0, 0.5 / (np.sqrt(scale) * gap))
        # Optical flow is relative. Correct a fifth of the absolute error
        # each exposure so a small bias cannot accumulate without bound.
        return self.s + ds + 0.20 * error
