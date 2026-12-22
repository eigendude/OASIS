################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Replay the original Station rear crossing definition on closed clips."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from oasis_control.train.observations import NOISE_MM


# Half a second spans at most 200 mm at the simulated 400 mm/s ceiling.
# Require a continuous, visible panel for interpolation across that gap
TRACK_GAP: float = 0.5
# Wider brackets are useful only for crossing interpolation. Thinning the
# archived approaches to 800 ms kept edge error under one 50 ms tick
CROSSING_GAP: float = 0.8
# Rest must span five nominal exposures, within the registered noise band
REST: float = 5 / 15


@dataclass(frozen=True)
class Exposure:
    ns: int
    callback: int
    rear: float | None
    clear: bool | None


@dataclass
class _Pose:
    """Retain the last local estimate through occlusion."""

    x: float | None = None
    time: float = -float("inf")
    anchor: float = 0
    since: float = 0
    advances: int = 0
    armed: bool = False
    approach: bool = False
    covered: bool = False
    clear_since: float | None = None

    def observe(self, t: float, frame: Exposure) -> float | None:
        """Return interpolated exposure of a leftward rear crossing, once."""
        x: float | None = frame.rear
        conflict: bool = x is not None and (not isfinite(x) or frame.clear is True)
        continuous: bool = self.covered
        self.covered = x is not None and frame.clear is False and not conflict
        if not self.covered or x is None:
            self.approach = False
            if frame.clear and not conflict:
                if self.clear_since is None:
                    self.clear_since = t
                elif 0 < t - self.clear_since <= TRACK_GAP:
                    self.armed = True
                else:
                    self.clear_since = t
            else:
                self.clear_since = None
            return None
        self.clear_since = None
        dt: float = t - self.time
        crossing: float | None = None
        if (
            self.armed
            and continuous
            and self.x is not None
            and 0 < dt <= CROSSING_GAP
            and self.x > 0 >= x
            and (
                (dt <= TRACK_GAP and self.approach)
                or (self.x > NOISE_MM and x < -NOISE_MM)
            )
        ):
            crossing = self.time + self.x * dt / (self.x - x)
            self.armed = False
        if self.x is None or not continuous or not 0 < dt <= TRACK_GAP:
            self.advances = 0
            self.anchor, self.since = x, t
            self.approach = False
        else:
            dx: float = x - self.x
            if abs(x - self.anchor) > NOISE_MM:
                self.advances = self.advances + 1 if x < self.anchor else 0
                self.anchor, self.since = x, t
            self.approach = dx < 0 and (dx < -NOISE_MM or self.advances >= 2) and x > 0
        self.time, self.x = t, x
        if t - self.since >= REST:
            self.advances = 0
        return crossing


def crossings(frames: list[Exposure]) -> list[int]:
    """Reconstruct registered rear edges in exposure order from a closed clip."""
    pose: _Pose = _Pose()
    last: float = -1.0
    edges: list[int] = []
    base: int = min((f.ns for f in frames), default=0)
    # In a closed clip receipt and completion both equal callback time.
    # Keep the original float clock for duplicate rejection and interpolation.
    for f in sorted(frames, key=lambda f: f.ns):
        source: float = (f.ns - base) / 1e9
        if last < source <= (f.callback - base) / 1e9:
            last = source
            edge: float | None = pose.observe(source, f)
            if edge is not None:
                edges.append(base + round(edge * 1e9))
    return edges
