################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Follow the same near-side panel edge through a partial exit."""

from __future__ import annotations

import zlib

import cv2
import numpy as np
from oasis_perception.motion.boxcar import EDGE_ROW
from oasis_perception.motion.boxcar import SideView


# At 15 fps the clearance reached 34 px/frame. A 50 px search allows
# moderate variation, but never jumps across the body to its other end
SEARCH: int = 50
# Sample higher up the side, above a reflection on the end face that
# can move the strongest gradient by eight pixels under cycling LEDs
PANEL_ROW: int = EDGE_ROW - 11


def _stripe_continues(patch: np.ndarray) -> bool:
    profile: np.ndarray = patch.mean(axis=1)
    level: float = min(profile[4:14].max(), profile[43:54].max())
    return bool(level - profile[17:36].min() >= 6)


def _dim_panel(image: np.ndarray, previous: int, radius: int) -> int | None:
    """Locate the end of both panels across a dark stripe under blue LEDs."""
    # Keep this fallback inside the unobstructed portion of the registered
    # departure path. Do not search an entry, a seam or an exterior handle.
    lo: int = max(60, previous - radius)
    hi: int = min(355, previous + radius + 1)
    if hi <= lo:
        return None
    red: np.ndarray = image[275:383, :400, 2]
    # Horizontal averaging alone can mistake a handle for the trailing
    # edge. Require agreement above and below it and beneath the stripe.
    profiles: list[np.ndarray] = []
    for segment in (red[:20], red[23:41], red[78:103]):
        line: np.ndarray = segment.mean(axis=0)
        line = cv2.GaussianBlur(line[None, :], (13, 1), 2.5)[0]
        profiles.append(line[:-12] - line[12:])
    upper, middle, lower = profiles
    score: np.ndarray = np.minimum(upper, middle)
    x: int = lo + int(score[lo - 6 : hi - 6].argmax())
    if score[x - 6] < 6 or lower[x - 14 : x + 7].max() < 4:
        return None
    # Average the two registered edge ridges across the same exposure.
    # This reduces quantization jitter without introducing temporal lag.
    offsets: np.ndarray = np.arange(-5, 6)
    weights: np.ndarray = np.maximum((upper + middle)[x - 11 : x] * 0.5, 0)
    x += round(float(offsets @ weights) / float(weights.sum()))
    if not lo <= x < hi:
        return None
    # The end face tilts at the crop. Require the stripe bracketed by
    # two real side panels, both ending against a darker background.
    inside: np.ndarray = red[:, x - 32 : x - 10].mean(axis=1)
    outside: np.ndarray = red[:, x + 17 : x + 31].mean(axis=1)
    dark: float = float(inside[46:64].mean())
    for band in (slice(0, 35), slice(78, 103)):
        if inside[band].mean() - max(dark, outside[band].mean()) < 4:
            return None
    return x


def locate(
    image: np.ndarray, previous: int, *, verify_end: bool = False, radius: int = SEARCH
) -> int | None:
    """Return rectified x in pixels or no evidence for a weak/cropped edge."""
    # Average red and green around the upper yellow side, under coloured LEDs
    band: np.ndarray = image[EDGE_ROW - 6 : EDGE_ROW + 52, :, 1:].mean(axis=2)
    line: np.ndarray = image[PANEL_ROW - 4 : PANEL_ROW + 5, :, 1:].mean(axis=(0, 2))
    # Smooth pixel noise at 1.4 px sigma before measuring a 6 px drop
    line = cv2.GaussianBlur(line[None, :], (7, 1), 1.4)[0]
    drop: np.ndarray = line[:-6] - line[6:]
    # Need at least 35 visible pixels to check both sides of the stripe
    indices: np.ndarray = np.arange(
        max(35, previous - radius), min(610, previous + radius + 1)
    )
    # A highlight inside the panel can be brighter than its trailing edge.
    # Prefer relative contrast for separate candidates, with a noise floor
    # of 64 levels, then localize each edge by its raw gradient peak.
    peaks: np.ndarray = cv2.dilate(drop[None, :], np.ones((1, 9), np.uint8))[0]
    valid: np.ndarray = (drop >= 6) & (drop == peaks)
    score: np.ndarray = drop / (line[:-6] + line[6:] + 64)
    # Interior handles reflect light in a short horizontal band. Prefer
    # a drop supported lower down the face as well, allowing for tilt.
    lower: np.ndarray = band[1:10].mean(axis=0)
    support: np.ndarray = cv2.dilate(
        (lower[:-6] - lower[6:])[None, :], np.ones((1, 9), np.uint8)
    )[0]
    score *= 1 + 0.5 * np.clip(support / np.maximum(drop, 6), 0, 1)
    # On a partial exit the end face can add a second bright peak.
    # Check five rows eight pixels higher. Allow three pixels of tilt
    # either way, preserving the original scanline for localization.
    upper: np.ndarray = image[PANEL_ROW - 10 : PANEL_ROW - 5, :, 1:].mean(axis=(0, 2))
    upper = cv2.GaussianBlur(upper[None, :], (7, 1), 1.4)[0]
    continuation: np.ndarray = cv2.dilate(
        (upper[:-6] - upper[6:])[None, :], np.ones((1, 7), np.uint8)
    )[0]
    # Weight the upper gradient with the same six-level noise floor
    score *= np.maximum(continuation, 6)
    indices = indices[valid[indices - 3]]
    shifted: int | None = None
    for raw in indices[np.argsort(-score[indices - 3])]:
        x: int = int(raw)
        if verify_end and 245 <= x <= 565:
            # A handle can present a strong vertical edge while the body
            # stripe continues to its right. Check beyond the end face
            # inside the calibrated launch and moving acquisition band.
            # The wall cable can cross one patch. Require horizontal
            # continuation through both before rejecting a true end.
            if all(
                _stripe_continues(band[:, start : start + 20])
                for start in (x + 14, x + 36)
            ):
                continue
        # Exclude the last ten pixels where the end face can reflect light
        stripe: np.ndarray = band[:, x - 33 : x - 10].mean(axis=1)
        dark: float = float(stripe[18:30].min())
        if min(stripe[3:10].mean(), stripe[44:51].mean()) - dark >= 6:
            return x
        # A small view shift can move the stripe down by five rows.
        # Preserve an unshifted match in preference to a fallback. Require
        # a continuing corner and a band of dark pixels, not a single line.
        if shifted is None and continuation[x - 3] >= 6:
            trough: float = float(
                np.min((stripe[29:34] + stripe[30:35] + stripe[31:36]) / 3)
            )
            if min(stripe[8:15].mean(), stripe[49:56].mean()) - trough >= 6:
                shifted = x
    if shifted is None and verify_end:
        return _dim_panel(image, previous, radius)
    return shifted


class Panel:
    """Publish observations only. Renew coordinates only on a positive match."""

    verify_end: bool = False

    def __init__(self, view: SideView, seed: int) -> None:
        self.view: SideView = view
        self.x: int = seed

    def sample(self, stamp: int, pixels: np.ndarray) -> dict[str, int | float | None]:
        """Expose source ns, x in px and mm, and a repeated-frame check."""
        return self._measure(stamp, pixels, self.view.rectify(pixels))

    def _measure(
        self, stamp: int, pixels: np.ndarray, registered: np.ndarray
    ) -> dict[str, int | float | None]:
        edge: int | None = locate(registered, self.x, verify_end=self.verify_end)
        if edge is not None:
            self.x = edge
        wall = self.view.panel_xyz(edge, PANEL_ROW) if edge is not None else None
        optical = self.view.optical_xyz(wall) if wall is not None else None
        return {
            "stamp_ns": stamp,
            "x": edge,
            "mm": wall[0] if wall is not None else None,
            "left_cell_overlap_mm": (
                wall[0] - self.view.left_cell_at_track() if wall is not None else None
            ),
            "wall_y_mm": wall[1] if wall is not None else None,
            "assumed_face_z_mm": wall[2] if wall is not None else None,
            "camera_x_mm": float(optical[0]) if optical is not None else None,
            "camera_y_mm": float(optical[1]) if optical is not None else None,
            "camera_z_mm": float(optical[2]) if optical is not None else None,
            "fingerprint": zlib.crc32(pixels.tobytes()),
        }
