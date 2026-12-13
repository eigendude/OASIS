################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Align checkerboard observations to camera exposures, never to receipt time."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from oasis_perception.motion.boxcar import CORNERS


NS: int = 1_000_000_000
# Break the timeline after three nominal Station frame periods
MAX_GAP_NS: int = 200_000_000


@dataclass(frozen=True)
class Detection:
    """One source exposure. A miss and a processing error both have no points."""

    state: str
    pattern: tuple[int, int] = CORNERS
    points: np.ndarray | None = None


MISSING: Detection = Detection("missing")
FAILED: Detection = Detection("error")
LOST: Detection = Detection("hidden")


def decode(row: dict[str, Any], camera: dict[str, Any]) -> Detection:
    """Reject incomplete or inconsistent successes instead of drawing them."""
    width: int = camera["width"]
    height: int = camera["height"]
    if (row["image_width"], row["image_height"]) != (width, height):
        return FAILED
    if row["valid"] is not True:
        return FAILED
    if row["found"] is False:
        return FAILED if row["corners_xy"] else LOST
    cols: int = row["pattern_width"]
    rows: int = row["pattern_height"]
    xy: np.ndarray = np.asarray(row["corners_xy"], np.float32)
    if (
        row["found"] is not True
        or min(cols, rows) <= 0
        or xy.shape != (2 * cols * rows,)
        or not np.isfinite(xy).all()
    ):
        return FAILED
    points: np.ndarray = xy.reshape(-1, 2)
    if (points < 0).any() or (points >= (width, height)).any():
        return FAILED
    return Detection("visible", (cols, rows), points)


def read_results(path: Path, camera: dict[str, Any]) -> dict[int, Detection]:
    """Index exact header stamps. Never choose between duplicate observations."""
    records: dict[int, Detection] = {}
    if not path.exists():
        return records
    with path.open() as stream:
        for line in stream:
            row: dict[str, Any] = json.loads(line)
            if row["header"]["frame_id"] != camera["frame"]:
                continue
            stamp: dict[str, int] = row["header"]["stamp"]
            t: int = stamp["sec"] * NS + stamp["nanosec"]
            if t > 0 and 0 <= stamp["nanosec"] < NS:
                records[t] = FAILED if t in records else decode(row, camera)
    return records


def offline(raw: np.ndarray) -> Detection:
    """Explicit historical pass using the live grayscale SB defaults."""
    try:
        gray: np.ndarray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
        found: bool
        corners: np.ndarray
        found, corners = cv2.findChessboardCornersSB(
            gray, CORNERS, flags=cv2.CALIB_CB_NORMALIZE_IMAGE
        )
    except cv2.error:
        return FAILED
    if not found:
        return LOST
    return Detection("visible", CORNERS, corners.reshape(-1, 2))


def transitions(
    stamps: list[int], records: dict[int, Detection], seconds: float
) -> dict[int, str]:
    """Return event labels only for contiguous valid samples near an edge."""
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError("Expected a nonnegative duration")
    window: int = round(seconds * NS)
    events: dict[int, str] = {}
    start: int = 0
    previous: str = ""
    event: str = ""
    # Mark the tail of the visible run at loss, and the head of each new run
    for i, t in enumerate(stamps):
        state: str = records.get(t, MISSING).state
        if i and not 0 < t - stamps[i - 1] <= MAX_GAP_NS:
            previous = ""
        if previous != state:
            if previous == "visible" and state == "hidden":
                for j in range(i - 1, start - 1, -1):
                    if t - stamps[j] > window:
                        break
                    events[stamps[j]] = "corners"
                event = "lost"
            elif previous == "hidden" and state == "visible":
                event = "corners"
            else:
                event = ""
            start = i
        if event and t - stamps[start] < window:
            events[t] = event
        previous = state
    return events


class Rectifier:
    """Use the same camera matrices for images and sparse coordinates."""

    def __init__(self, camera: dict[str, Any]) -> None:
        if camera["model"] != "plumb_bob":
            raise ValueError("Expected plumb_bob intrinsics")
        self.k: np.ndarray = np.array(camera["k"], float).reshape(3, 3)
        self.d: np.ndarray = np.array(camera["d"], float)
        self.r: np.ndarray = np.array(camera["r"], float).reshape(3, 3)
        self.p: np.ndarray = np.array(camera["p"], float).reshape(3, 4)[:, :3]
        self.size: tuple[int, int] = (camera["width"], camera["height"])
        self.maps: tuple[np.ndarray, np.ndarray] = cv2.initUndistortRectifyMap(
            self.k, self.d, self.r, self.p, self.size, cv2.CV_32FC1
        )

    def project(
        self,
        points: np.ndarray,
        crop: tuple[int, int, int, int],
        output: tuple[int, int],
    ) -> np.ndarray:
        """Rectify, crop by x/y/width/height, then resize about pixel centers."""
        x, y, w, h = crop
        rectified: np.ndarray = cv2.undistortPoints(
            points, self.k, self.d, R=self.r, P=self.p
        ).reshape(-1, 2)
        # OpenCV resize maps pixel centers half a pixel in from each edge
        return (
            (rectified - (x, y) + 0.5) * (output[0] / w, output[1] / h) - 0.5
        ).astype(np.float32)
