################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optical measurements for an independent, passive observer."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from .flow import Fix
from .flow import Flow
from .panels import Panels
from .track import Track
from .track import View


# Bounds for association only, in mm/s and seconds
SEARCH_SPEED: float = 650.0
REACQUIRE: float = 0.85


@dataclass
class Continuity:
    """Reject physically disconnected panel matches without propagating poses."""

    track: Track
    last: int = 0
    s: float = 0
    sigma: float = 0

    def conflicts(
        self, ns: int, fix: Fix, reference: tuple[int, Fix], now: int
    ) -> bool:
        """Veto gross Hallway aliases before continuity and flow are seeded.

        Allow travel in either direction and the full 2 x 90 mm camera
        disagreement allowance. A reference never creates a detection.
        """
        t, other = reference
        dt: float = abs(ns - t) * 1e-9
        if dt > 0.25 or not 0 <= now - t <= 650_000_000:
            return False
        radius: float = SEARCH_SPEED * dt + max(180, 4 * (fix.sigma + other.sigma))
        return abs(self.track.delta(fix.s, other.s)) > radius

    def accept(self, ns: int, fix: Fix) -> bool:
        dt: float = (ns - self.last) * 1e-9
        if dt <= 0 or not np.isfinite([fix.s, fix.sigma]).all() or fix.sigma <= 0:
            return False
        if self.last and dt < REACQUIRE:
            radius: float = SEARCH_SPEED * dt + 2 * (fix.sigma + self.sigma)
            if abs(self.track.delta(fix.s, self.s)) > radius:
                return False
        self.last, self.s, self.sigma = ns, fix.s, fix.sigma
        return True


class Bridge:
    """Independent Falcon rear template. Use only exact image registrations."""

    def __init__(self, panels: Panels) -> None:
        self.panels: Panels = panels
        self.flow: Flow = Flow(panels.track)
        self.lock: Continuity = Continuity(panels.track)

    def update(
        self, ns: int, image: np.ndarray, view: View | None, trace: dict[str, Any]
    ) -> Fix | None:
        dt: float = (ns - self.lock.last) * 1e-9
        if dt <= 0 or view is None:
            trace["reason"] = "late or unregistered"
            return None
        track: Track = self.panels.track
        # Reacquire throughout the calibrated corridor after a long outage.
        # Bound short gaps by the elapsed exposure time, even after misses
        center: float = track.delta(self.lock.s, 0) if self.lock.last else 128.0
        radius: float = 20 + SEARCH_SPEED * dt if self.lock.last else 448.0
        if self.lock.last and dt >= REACQUIRE:
            center, radius = 640.0, 960.0
        grid: np.ndarray = np.arange(
            max(-320, 4 * np.ceil((center - radius) / 4)),
            min(1600, center + radius) + 0.01,
            4.0,
        )
        trace.update(center_mm=center, radius_mm=radius, reason="boundary")
        if len(grid) < 3:
            return None
        uv: np.ndarray = view.project(track.poses(grid), self.panels.rig.end_xyz)
        valid: np.ndarray = np.all(
            np.isfinite(uv) & (uv >= 3) & (uv < np.array(image.shape[1::-1]) - 4),
            axis=(1, 2),
        )
        if not valid.any():
            return None
        # Horizontal registration nuisance only. Never translate the image
        # along the vertical descent to force agreement with an old lock
        bank: np.ndarray = np.zeros((7, len(grid)))
        for u in range(-3, 4):
            bank[u + 3, valid] = self.panels.rig.end_score(
                image[:, :, 2], uv[valid] + [u, 0]
            )
        score: np.ndarray = bank.max(0)
        i: int = int(score.argmax())
        s: float = float(grid[i])
        rival: float = float(np.max(score[abs(grid - s) > 32], initial=0))
        trace.update(
            peak_mm=s,
            score=float(score[i]),
            other=rival,
            x_offset=int(bank[:, i].argmax()) - 3,
        )
        if score[i] < 0.65 or score[i] - rival < 0.07:
            trace["reason"] = "weak or ambiguous"
            return None
        if i == 0 or i == len(grid) - 1 or not valid[i - 1 : i + 2].all():
            return None
        a, b, c = map(float, score[i - 1 : i + 2])
        if 2 * b > a + c:
            s += 2 * (a - c) / (a - 2 * b + c)
        # Existing template model scale, conditional on valid registration
        raw: Fix = Fix(s % track.length, 6.0)
        if not self.lock.accept(ns, raw):
            trace["reason"] = "discontinuity"
            return None
        fix: Fix = self.flow.update(ns, image, view, raw)
        self.lock.s = fix.s
        trace.update(raw_mm=raw.s, reason="accepted")
        return fix
