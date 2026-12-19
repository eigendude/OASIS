################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fuse independent current detections at compatible exposure times."""

from __future__ import annotations

from collections import deque
from dataclasses import replace
from itertools import combinations

import numpy as np

from .flow import Fix
from .track import Track


VIEWS: dict[str, int] = {"station": 1, "hallway": 2, "falcon": 4}


class Consensus:
    """Short per-camera histories in nanoseconds. A miss clears that camera."""

    def __init__(self, track: Track) -> None:
        self.track: Track = track
        self.latest: dict[str, int] = {}
        self.history: dict[str, deque[tuple[int, Fix]]] = {}

    def update(self, name: str, t: int, fix: Fix | None) -> None:
        if t <= self.latest.get(name, 0):
            return
        self.latest[name] = t
        samples: deque[tuple[int, Fix]] = self.history.setdefault(
            name, deque(maxlen=12)
        )
        if fix is None or not np.isfinite([fix.s, fix.sigma]).all() or fix.sigma <= 0:
            samples.clear()
        else:
            samples.append((t, replace(fix, cameras=VIEWS[name])))

    def sample(self, name: str, exposure: int, now: int) -> tuple[int, Fix] | None:
        """Fresh nearest detection from one view, or no candidate."""
        samples = self.history.get(name)
        limit: int = 650_000_000 if name == "falcon" else 333_000_000
        if not samples or not 0 <= now - self.latest[name] <= limit:
            return None
        t, fix = min(samples, key=lambda item: abs(item[0] - exposure))
        if name == "falcon" and t != exposure:
            return None
        if abs(t - exposure) > 100_000_000 or not 0 <= now - t <= 650_000_000:
            return None
        return t, fix

    def match(self, exposure: int, now: int) -> Fix | None:
        # 600 ms for HD inference plus 50 ms to the nearest exposure
        if not 0 <= now - exposure <= 650_000_000:
            return None
        nearest: list[tuple[int, Fix]] = [
            pair
            for name in self.history
            if (pair := self.sample(name, exposure, now)) is not None
        ]
        # Prefer every agreeing view. If a third camera disagrees use
        # the most precise pair with matching time and wrapped distance.
        for count in range(len(nearest), 1, -1):
            best: Fix | None = None
            for group in combinations(nearest, count):
                if any(
                    abs(ta - tb) > 100_000_000
                    or abs(self.track.delta(a.s, b.s))
                    > min(90, 3 * np.hypot(a.sigma, b.sigma) + 18)
                    for (ta, a), (tb, b) in combinations(group, 2)
                ):
                    continue
                anchor: float = group[0][1].s
                weights: np.ndarray = np.array([1 / f.sigma**2 for _, f in group])
                delta: np.ndarray = np.array(
                    [self.track.delta(f.s, anchor) for _, f in group]
                )
                s: float = anchor + float(np.average(delta, weights=weights))
                # Fuse only flow from the same spatially consistent views
                valid: list[Fix] = [
                    f for _, f in group if f.speed_sigma > 0 and np.isfinite(f.speed)
                ]
                speed: float = 0.0
                spread: float = -1.0
                if valid:
                    precision: np.ndarray = np.array(
                        [1 / f.speed_sigma**2 for f in valid]
                    )
                    speed = float(
                        np.average([f.speed for f in valid], weights=precision)
                    )
                    spread = float(1 / np.sqrt(precision.sum()))
                fused: Fix = Fix(
                    s % self.track.length,
                    float(1 / np.sqrt(weights.sum())),
                    speed,
                    spread,
                    sum(f.cameras for _, f in group),
                )
                if best is None or fused.sigma < best.sigma:
                    best = fused
            if best is not None:
                return best
        return None
