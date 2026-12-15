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


def rail_translation(
    before: np.ndarray, after: np.ndarray, rail_dx: int
) -> tuple[float | None, int]:
    """Confirm a measured leftward platform step with fresh side patches."""
    if not -50 <= rail_dx <= -1:
        return None, 0
    # Split the 275 x 140 crop into 16 disjoint tiles with a 50 px
    # horizontal search margin. Look for the current texture in the
    # preceding image, independently of the two measured rail positions.
    matches: list[tuple[int, int, int]] = []
    usable: int = 0
    for y in range(0, 140, 35):
        for x in range(8, 216, 52):
            tile: np.ndarray = after[y : y + 35, x : x + 52]
            if np.ptp(tile) == 0:
                continue
            scores: np.ndarray = cv2.matchTemplate(
                before[y : y + 35, x : x + 102], tile, cv2.TM_CCOEFF_NORMED
            )
            offset: int = int(scores.argmax())
            # Use only well-correlated texture. Count static or conflicting
            # matches against the majority, including wall features.
            if scores[0, offset] < 0.8:
                continue
            usable += 1
            if offset and abs(-offset - rail_dx) <= 4:
                matches.append((x, y, -offset))
    count: int = len(matches)
    if count < max(6, usable // 2 + 1):
        return None, count
    a: np.ndarray = np.asarray(matches)
    if np.ptp(a[:, 0]) < 104 or np.ptp(a[:, 1]) < 70:
        return None, count
    return float(np.median(a[:, 2])), count


class FlyingPanel(LapPanel):
    """Publish both end observations and inter-exposure optical evidence."""

    def __init__(self, view: SideView, seed: int) -> None:
        super().__init__(view, seed)
        self.previous: np.ndarray | None = None
        self.front: int | None = None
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
        leading = reading["front_x"]
        measured = leading if type(leading) is int else None
        method: str = "corners"
        if self.previous is not None:
            shift, count = translation(self.previous, roi)
            if shift is None and measured is not None and self.front is not None:
                shift, count = rail_translation(
                    self.previous, roi, measured - self.front
                )
                method = "rail_and_tiles"
        self.front = measured
        reading["rail_flow"] = shift is not None and method == "rail_and_tiles"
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
