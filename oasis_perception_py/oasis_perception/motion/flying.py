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
from oasis_perception.motion.lap import front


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


def _match(
    source: np.ndarray, target: np.ndarray, x: int, y: int
) -> tuple[int, int] | None:
    """Search both directions, including small vertical shifts on the grade."""
    tile: np.ndarray = source[y : y + 40, x : x + 52]
    if np.ptp(tile) < 6:
        return None
    left: int = max(0, x - 50)
    top: int = max(0, y - 4)
    search: np.ndarray = target[top : y + 44, left : x + 102]
    score: np.ndarray = cv2.matchTemplate(search, tile, cv2.TM_CCOEFF_NORMED)
    _, strength, _, point = cv2.minMaxLoc(score)
    if strength < 0.8:
        return None
    return left + point[0], top + point[1]


def side_translation(before: np.ndarray, after: np.ndarray) -> tuple[float | None, int]:
    """Require a distributed majority of reversible roof and side matches."""
    # Thirty disjoint source tiles in the registered 364 x 214 crop.
    # Stationary reflections, reverse motion and ambiguous returns count
    # against the majority. Do not derive motion from the expected speed.
    matches: list[tuple[int, int, int]] = []
    usable: int = 0
    for y in range(6, 175, 40):
        for x in range(8, 280, 52):
            old = _match(after, before, x, y)
            if old is None:
                continue
            usable += 1
            if old[0] <= x:
                continue
            back = _match(before, after, *old)
            if back and abs(back[0] - x) <= 2 and abs(back[1] - y) <= 2:
                matches.append((x, y, x - old[0]))
    minimum: int = max(8, usable // 2 + 1)
    if len(matches) < minimum:
        return None, len(matches)
    a: np.ndarray = np.asarray(matches)
    a = a[np.abs(a[:, 2] - np.median(a[:, 2])) <= 4]
    n: int = len(a)
    if n < minimum or np.ptp(a[:, 0]) < 104 or np.ptp(a[:, 1]) < 80:
        return None, n
    step: float = float(np.median(a[:, 2]))
    return (step if -50 <= step <= -3 else None), n


def narrow_step(
    image: np.ndarray, previous: int | None, shift: float | None, support: int
) -> int | None:
    """Recheck a dim rail only during a corroborated moving handoff."""
    if (
        previous is None
        or not 245 <= previous <= 380
        or shift is None
        or not -50 <= shift <= -5
        or support < 5
    ):
        return None
    # Center highlights can survive even when both flanks are in shadow.
    # Never advance by optical flow alone or acquire from a static cable.
    x = front(image, narrow=True)
    if x is None or x >= previous or abs(x - previous - shift) > 4:
        return None
    return x


def lower_corners(
    image: np.ndarray, maps: tuple[np.ndarray, np.ndarray], x: int
) -> bool:
    """Verify the side below the stripe where the upper end can be clipped."""
    if not 530 <= x <= 605:
        return False
    line: np.ndarray = image[361:373, :, 1:].mean(axis=(0, 2))
    delta: np.ndarray = line[:-10] - line[10:]
    # The angled face narrows at the bottom. Require both a rising
    # front and falling rear edge, with the intervening body width.
    rear: int = x - 34 + int(delta[x - 34 : x - 6].argmax())
    front: int = x - 370 + int(delta[x - 370 : x - 305].argmin())
    if delta[rear] < 6 or delta[front] > -6 or not 285 <= rear - front <= 340:
        return False
    # Remap padding must never act as the falling edge.
    for field, limit in zip(maps, (639, 479)):
        values = field[361:373, front : rear + 14]
        if not np.all((values > 0) & (values < limit)):
            return False
    return True


class FlyingPanel(LapPanel):
    """Publish both end observations and inter-exposure optical evidence."""

    verify_end: bool = True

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
        edge = reading["x"]
        reading["lower_corners"] = type(edge) is int and lower_corners(
            registered, self.view.maps, edge
        )
        # Exclude the print above the panel and the right rectification seam
        wide: np.ndarray = cv2.cvtColor(
            registered[216:430, 228:592], cv2.COLOR_BGR2GRAY
        )
        # Increase contrast on the dark side panel under cycling LEDs
        wide = cv2.convertScaleAbs(wide, alpha=3)
        roi: np.ndarray = wide[50:190, 77:352]
        shift: float | None = None
        count: int = 0
        leading = reading["front_x"]
        measured = leading if type(leading) is int else None
        method: str = "corners"
        if self.previous is not None:
            previous: np.ndarray = self.previous[50:190, 77:352]
            shift, count = translation(previous, roi)
            if shift is None and measured is not None and self.front is not None:
                shift, count = rail_translation(previous, roi, measured - self.front)
                method = "rail_and_tiles"
            if shift is None:
                shift, count = side_translation(self.previous, wide)
                method = "side_tiles"
        if measured is None:
            measured = narrow_step(registered, self.front, shift, count)
            if measured is not None:
                reading.update(
                    front_x=measured,
                    front_mm=self.view.panel_xyz(measured, 394)[0],
                    narrow_rail=True,
                )
        # During approach the narrow end search can follow an interior
        # handle leftward, away from the real rear entering on the right.
        # Reacquire in the entry band while the front rail still leads.
        if (
            measured is not None
            and 222 <= measured <= 380
            and self.right < 470
            and 35 <= self.right - measured < 300
        ):
            self.right = 520
        self.front = measured
        reading["side_flow"] = shift is not None and method == "side_tiles"
        reading["rail_flow"] = shift is not None and method == "rail_and_tiles"
        rear: int | None = locate(registered, self.right, verify_end=True)
        if rear is None and self.right != 520:
            rear = locate(registered, 520, verify_end=True)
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
        self.previous, self.stamp = wide, stamp
        return reading
