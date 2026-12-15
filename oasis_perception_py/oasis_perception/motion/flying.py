################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Observe motion between independently recognized platform and panel edges."""

from __future__ import annotations

import cv2
import numpy as np
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.edge import PANEL_ROW
from oasis_perception.motion.edge import locate
from oasis_perception.motion.lap import LapPanel


def translation(before: np.ndarray, after: np.ndarray) -> tuple[float | None, int]:
    """Return measured horizontal flow in pixels and supporting corner count."""
    # Restrict features to the side and roof of an entering car. At the
    # handoff the car covers the right half of this registered 640 px view.
    pts: np.ndarray | None = cv2.goodFeaturesToTrack(before, 64, 0.01, 6)
    if pts is None or len(pts) < 5:
        return None, 0
    # Three pyramid levels cover inter-frame shifts up to 34 px at 15 Hz
    dest, valid, _ = cv2.calcOpticalFlowPyrLK(before, after, pts, None, maxLevel=2)
    if dest is None or valid is None:
        return None, 0
    back, ok, _ = cv2.calcOpticalFlowPyrLK(after, before, dest, None, maxLevel=2)
    if back is None or ok is None:
        return None, 0
    dx, dy = (dest - pts).reshape(-1, 2).T
    # Drop bad round trips (>1.5 px) and vertical excursions (>5 px)
    residual: np.ndarray = np.linalg.norm((back - pts).reshape(-1, 2), axis=1)
    good: np.ndarray = (
        (valid.ravel() == 1) & (ok.ravel() == 1) & (residual < 1.5) & (np.abs(dy) < 5)
    )
    if not good.any():
        return None, 0
    # Demand a spatially distributed majority within 3 px of median flow.
    # Neither a static background nor one handle can establish a passage.
    inliers: np.ndarray = good & (np.abs(dx - np.median(dx[good])) <= 3)
    count: int = int(inliers.sum())
    if count < max(5, len(pts) // 2 + 1) or np.ptp(pts[inliers, 0, 0]) < 40:
        return None, count
    return float(np.median(dx[inliers])), count


class FlyingPanel(LapPanel):
    """Publish both end observations and inter-exposure optical evidence."""

    def __init__(self, view: SideView, seed: int) -> None:
        super().__init__(view, seed)
        self.previous: np.ndarray | None = None
        self.stamp: int = 0
        # Independent search at the right entrance. The ordinary departure
        # tracker remains seeded on the left after an exit.
        self.right: int = 520

    def sample(self, stamp: int, pixels: np.ndarray) -> dict[str, int | float | None]:
        registered: np.ndarray = self.view.rectify(pixels)
        reading: dict[str, int | float | None] = self.landmarks(
            stamp, pixels, registered
        )
        # Exclude the print above the panel and the right rectification seam
        roi: np.ndarray = cv2.cvtColor(registered[266:406, 305:580], cv2.COLOR_BGR2GRAY)
        # Increase contrast on the dark side panel under cycling LEDs
        roi = cv2.convertScaleAbs(roi, alpha=3)
        shift: float | None = None
        count: int = 0
        if self.previous is not None:
            shift, count = translation(self.previous, roi)
        rear: int | None = locate(registered, self.right)
        if rear is None and self.right != 520:
            rear = locate(registered, 520)
        self.right = rear if rear is not None else 520
        reading.update(
            flow_from_ns=self.stamp,
            flow_px=shift,
            flow_count=count,
            return_x=rear,
            return_mm=(
                self.view.panel_xyz(rear, PANEL_ROW)[0] if rear is not None else None
            ),
        )
        self.previous, self.stamp = roi, stamp
        return reading
