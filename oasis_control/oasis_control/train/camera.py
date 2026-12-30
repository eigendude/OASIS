################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fast observations for a registered Station view with a stationary camera."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.edge import PANEL_ROW
from oasis_perception.motion.edge import locate
from oasis_perception.motion.geometry import CORNERS
from oasis_perception.motion.geometry import PITCH_MM

from oasis_control.measurement.station_print import centers as print_centers
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.observations import View

# Original validated tracker bounds converted to pixels per second.
# A forward partial exit moves 12 to 50 px in 66.67 ms. Expand the
# search by 8 px over that duration, below half a handle separation.
MIN_EXIT_PX_S: float = 180.0
MAX_EXIT_PX_S: float = 750.0
SEARCH_PX_S: float = 120.0


def edge_speed(previous: int, current: int, gap: float) -> float:
    """Leftward pixels per second between distinct, contiguous exposures."""
    if not 0 < gap <= FRAME_GAP:
        return 0.0
    return (previous - current) / gap


def panel_end(strip: np.ndarray, edge: int) -> int:
    """Disambiguate a handle from the end at the registered Station plane."""
    if not 320 <= edge <= 540:
        return edge
    # A handle ends about 37 px inside the right wall. Unlike the yellow
    # panel it interrupts only a narrow row. Across the upper face use
    # the red minus blue change, which survives red and green illumination
    patch: np.ndarray = strip[281:318, edge - 16 : edge + 52]
    color: np.ndarray = patch[:, :, 2].mean(axis=0) - patch[:, :, 0].mean(axis=0)
    smooth: np.ndarray = cv2.GaussianBlur(color[None, :], (7, 1), 1.4)[0]
    drop: np.ndarray = smooth[:-8] - smooth[8:]
    peak: int = int(drop.argmax())
    offset: int = peak + 4 - 16
    # Require the sustained colour boundary. Leave normal stripe locations
    # unchanged. The ridge midpoint sits two pixels beyond the scanline
    if drop[peak] >= 16 and (30 <= offset <= 45 or -10 <= offset <= -5):
        return edge + offset - 2
    return edge


def right_continues(strip: np.ndarray, edge: int) -> bool:
    """Reject a handle where the two stripe continuation probes do not fit."""
    if not 565 < edge <= strip.shape[1] - 34:
        return False
    face: np.ndarray = strip[281:318]
    inside: np.ndarray = face[:, edge - 20 : edge - 8]
    outside: np.ndarray = face[:, edge + 14 : edge + 34]
    left: float = float(inside[:, :, 2].mean() - inside[:, :, 0].mean())
    right: float = float(outside[:, :, 2].mean() - outside[:, :, 0].mean())
    return min(left, right) >= 16 and left - right < 16


def _match(strip: np.ndarray, template: np.ndarray, edge: int) -> float:
    face: np.ndarray = strip[275:383, edge - 30 : edge + 24]
    return float(cv2.matchTemplate(face, template, cv2.TM_CCOEFF_NORMED)[0, 0])


def follow_exit(
    strip: np.ndarray,
    previous: int,
    gap: float,
    speed_px_s: float,
    template: np.ndarray | None = None,
) -> int | None:
    """Use exposure spacing to bound a search, never to report a position."""
    # The extrapolated partial exit below is forward-only. On rightward
    # travel require the original local stripe and end checks instead
    if speed_px_s < 0 and gap > FRAME_GAP:
        return None
    if gap <= 0.08 or previous > 320 or speed_px_s < 0:
        return locate(strip, previous, verify_end=True)
    if (
        speed_px_s == 0
        and template is not None
        and 68 <= previous <= 320
        and gap <= FRAME_GAP
    ):
        # Re-measure after a gap at rest. Require a fresh full search,
        # the exact same pixel and an unambiguous side detail match.
        # The caller only retains a static patch after two direct fixes.
        hit: int | None = locate(strip, 320, radius=320, verify_end=True)
        if hit != previous or locate(strip, previous, radius=0) != previous:
            return None
        quality: float = _match(strip, template, previous)
        if not quality >= 0.95:
            return None
        # Like the exit check, distinguish a reflection on the end face
        # from a second plausible wall by comparing the entire patch.
        for offset in (-12, 12):
            alt: int | None = locate(strip, previous + offset, radius=8)
            if alt is not None and not quality - _match(strip, template, alt) >= 0.20:
                return None
        return hit
    if gap > FRAME_GAP or not MIN_EXIT_PX_S <= speed_px_s <= MAX_EXIT_PX_S:
        return None
    center: int = round(previous - gap * speed_px_s)
    radius: int = min(17, round(2 + SEARCH_PX_S * gap))
    if center < 35:
        return None
    hit = locate(strip, center, verify_end=True, radius=radius)
    if hit is None or not MIN_EXIT_PX_S <= (previous - hit) / gap <= MAX_EXIT_PX_S:
        return None
    # Reject a dim-only match. If two stripe peaks compete, require
    # the previous panel face to match the winner unambiguously
    if locate(strip, hit, radius=0) != hit:
        return None
    for lo, hi in ((center - radius, hit - 10), (hit + 10, center + radius)):
        if lo > hi:
            continue
        other = locate(strip, (lo + hi) // 2, radius=(hi - lo + 1) // 2)
        if other is None:
            continue
        if template is None:
            return None

        score: float = _match(strip, template, hit)
        if not (score >= 0.70 and score - _match(strip, template, other) >= 0.20):
            return None
    return hit


class ExitPatch:
    """Follow the lower rear detail for at most two cropped exposures."""

    def __init__(self) -> None:
        self.template: np.ndarray | None = None
        self.remaining: int = 0

    def observe(self, red: np.ndarray, edge: int | None) -> int | None:
        # Learn only from a measured left-side panel. The detail sits
        # behind the wall, outside the stripe and its interior handles
        if edge is not None:
            self.remaining = 0
            if 40 <= edge <= 225:
                x: int = edge + 31
                patch: np.ndarray = red[307:374, x : x + 40]
                if patch.std() >= 10:
                    self.template = patch.copy()
                    self.remaining = 2
                    return x
            return None
        if not self.remaining or self.template is None:
            return None
        self.remaining -= 1
        scores: np.ndarray = cv2.matchTemplate(
            red[301:380, :280], self.template, cv2.TM_CCOEFF_NORMED
        )
        _, peak, _, (column, row) = cv2.minMaxLoc(scores)
        # In 1797737382864433395 both matches exceed 0.86 with
        # 0.28 separation from other peaks. Reject clipped corners
        other = scores[:, abs(np.arange(scores.shape[1]) - column) > 10]
        if (
            peak >= 0.80
            and peak - other.max() >= 0.20
            and 0 < column < 120
            and abs(row - 6) <= 3
        ):
            return int(column)
        self.remaining = 0
        return None


class Camera:
    def __init__(
        self, root: Path, *, registration: dict[str, Any] | None = None
    ) -> None:
        self.info: dict[str, Any] = json.loads((root / "intrinsics.json").read_text())
        self.edge: int | None = None
        self.exit_patch = ExitPatch()
        self.last_ns: int = 0
        self.speed_px_s: float = 0
        self.face: np.ndarray | None = None
        self.registered_print: bool = registration is not None
        centers: np.ndarray = (
            print_centers(registration, self.info)
            if registration is not None
            else self._legacy(root)
        )
        # Nine samples per square avoid a single bad pixel or reflection
        offsets: np.ndarray = np.indices((3, 3)).reshape(2, -1).T - 1
        self.grid: np.ndarray = (centers + offsets * 3).astype(np.float32)

        # locate reads only rows 275 through 382, including the dim fallback.
        # Keep original row coordinates and reuse the scratch image
        self.strip: np.ndarray = np.empty((480, 640, 3), np.uint8)

    def _legacy(self, root: Path) -> np.ndarray:
        def image(name: str) -> np.ndarray:
            pixels: np.ndarray | None = cv2.imread(str(root / name))
            if pixels is None:
                raise ValueError("Unreadable Station calibration image")
            return pixels

        reg: dict[str, Any] = json.loads((root / "registration.json").read_text())
        # The saved inverse maps to one specific panel plane. Refit the
        # camera at that same depth even when the survey default changes.
        face_mm: float = reg["face_mm"]
        full: SideView = SideView.calibrate(self.info, image("full.jpg"), face_mm)
        reference: SideView = replace(
            full, inverse=np.array(reg["tracking_pixel_to_board_right_down"])
        )
        current: SideView
        self.view: SideView
        rows: int = reg.get("calibration_rows", 4)
        if rows == CORNERS[1]:
            # A complete print identifies its own origin. Map the panel
            # directly at its physical depth, retaining the scoring frame
            current = full
            self.view = reference.registered(current)
            self._check_strip()
        elif rows == 4 and reg.get("top_border") is True:
            # A separately pinned partial print with an observed origin.
            # Fit once at startup. Never adapt the scoring map in motion.
            current = SideView.calibrate(
                self.info,
                image("tilted.jpg"),
                face_mm,
                top_border=True,
            )
            self.view = reference.registered(current)
            self._check_strip()
        elif rows == 4:
            current = SideView.calibrate(
                self.info,
                image("tilted.jpg"),
                face_mm,
                tilted_from=full,
            )
            self.view = reference.registered_tilt(full, current)
        else:
            raise ValueError("Expected a full print or four-row tilt")
        # Project all cell centers through the actual optics into raw pixels
        w, h = CORNERS
        points: np.ndarray = np.array(
            [
                current.optical_xyz(((x - w / 2) * PITCH_MM, (h / 2 - y) * PITCH_MM, 0))
                for y in range(h + 1)
                for x in range(w + 1)
            ]
        )
        centers: np.ndarray = cv2.projectPoints(
            points,
            np.zeros(3),
            np.zeros(3),
            np.array(self.info["k"]).reshape(3, 3),
            np.array(self.info["d"]),
        )[0]
        return centers

    def _check_strip(self) -> None:
        # Require continuous raw coverage of the full edge search and both
        # stripe checks. Include the rightmost patch ending at 565 + 56
        for channel, limit in zip(self.view.maps, (640, 480)):
            roi: np.ndarray = channel[275:383, 35:621]
            if not np.all((roi >= 0) & (roi < limit - 1)):
                raise ValueError("Cropped panel strip")
            if any(np.max(np.abs(np.diff(roi, axis=i))) > 2 for i in (0, 1)):
                raise ValueError("Discontinuous panel strip")

    def observe(
        self, bgr: np.ndarray, *, native_rgb: bool = False, source_ns: int = 0
    ) -> View:
        """Use the native RGB buffer directly until a covered grid needs a strip."""
        if bgr.shape != (480, 640, 3) or bgr.dtype != np.uint8:
            raise ValueError("Expected a calibrated Station image")
        gap: float = (source_ns - self.last_ns) * 1e-9 if self.last_ns else 0
        self.last_ns = source_ns
        last_speed: float = self.speed_px_s
        last_edge: int | None = self.edge
        self.speed_px_s = 0
        cells: np.ndarray = (
            cv2.remap(bgr, self.grid, None, cv2.INTER_LINEAR).max(axis=2).mean(axis=1)
        )
        # Odd row width preserves alternation in flattened order. Use the
        # upper four rows as a lighting reference, never infer a car on a miss
        contrast: np.ndarray = cells[1::2] - cells[:-1:2]
        reference: float = float(np.median(contrast[: 2 * (CORNERS[0] + 1)]))
        if self.registered_print:
            # A partial obstruction is occupied without a local coordinate.
            # Only Panel supplies a direct physical edge in this revision.
            if reference < 6:
                return View(None, None)
            # The 63rd sample has no partner in the flattened pairs.
            # Check it against its white neighbour as well.
            visible: bool = bool(
                np.all(contrast > reference / 4)
                and cells[-2] - cells[-1] > reference / 4
            )
            return View(None, visible)
        if reference < 6:
            self.exit_patch.remaining = 0
            self.edge = None
            return View(None, None)
        clear: bool = bool(np.all(contrast > reference / 4))
        # The grid clears before the last 70–90 mm of visible departure.
        # Only continue an already tracked left-side edge past that point
        red: np.ndarray = bgr[:, :, 0 if native_rgb else 2]
        if clear and (self.edge is None or self.edge > 320):
            self.edge = None
            column = self.exit_patch.observe(red, None)
            return View(None, column is None, column)
        registered: np.ndarray
        if native_rgb:
            raw: np.ndarray = cv2.remap(
                bgr,
                self.view.maps[0][275:383],
                self.view.maps[1][275:383],
                cv2.INTER_LINEAR,
            )
            cv2.cvtColor(raw, cv2.COLOR_RGB2BGR, dst=self.strip[275:383])
            registered = self.strip
        else:
            registered = self.view.rectify(bgr)
        constrained: bool = self.edge is not None and self.edge <= 320 and gap > 0.08
        if self.edge is not None:
            previous: int = self.edge
            template: np.ndarray | None = (
                None if clear and last_speed == 0 else self.face
            )
            self.edge = follow_exit(registered, previous, gap, last_speed, template)
        if self.edge is None and not clear and not constrained:
            half: int = bgr.shape[1] // 2
            self.edge = locate(registered, half, radius=half, verify_end=True)
        if self.edge is not None and not clear:
            self.edge = (
                None
                if right_continues(registered, self.edge)
                else panel_end(registered, self.edge)
            )
        # The stripe sample starts 33 pixels left of the edge. A black
        # remap border cannot provide evidence for a partial departure
        if self.edge is not None and self.edge < 35 + 33:
            for channel in self.view.maps:
                if np.any(channel[275:383, self.edge - 33 : self.edge] < 0):
                    self.edge = None
                    break
        if self.edge is None and not clear:
            self.exit_patch.remaining = 0
        if self.edge is not None and last_edge is not None and 0 < gap <= FRAME_GAP:
            self.speed_px_s = edge_speed(last_edge, self.edge, gap)
        self.face = (
            registered[275:383, self.edge - 30 : self.edge + 24].copy()
            if self.edge is not None
            and self.edge <= 320
            and (
                self.speed_px_s > 0
                or (not clear and last_edge == self.edge and 0 < gap <= FRAME_GAP)
            )
            else None
        )
        column = self.exit_patch.observe(
            red,
            (
                round(float(self.view.maps[0][PANEL_ROW, self.edge]))
                if self.edge is not None
                else None
            ),
        )
        return View(
            (
                self.view.horizontal_mm(self.edge, PANEL_ROW)
                if self.edge is not None
                else None
            ),
            clear and self.edge is None and column is None,
            column,
        )
