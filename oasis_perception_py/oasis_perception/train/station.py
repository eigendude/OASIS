################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Match the Station side panel along the surveyed route, including both edges."""

from __future__ import annotations

import cv2 as cv
import numpy as np

from .flow import Fix
from .registration import Registration
from .track import Track
from .track import View


def _unit(image: np.ndarray, mask: np.ndarray, rows: bool) -> np.ndarray:
    """Center and normalize each candidate over just its visible pixels."""
    # Removing each row's mean suppresses the common horizontal stripes
    axes: tuple[int, ...] = (2,) if rows else (1, 2)
    count: np.ndarray = mask.sum(axes, keepdims=True)
    mean: np.ndarray = (image * mask).sum(axes, keepdims=True) / np.maximum(1, count)
    centered: np.ndarray = (image - mean) * mask
    norm: np.ndarray = np.sqrt(np.einsum("ijk,ijk->i", centered, centered))
    # A flat patch has no correlation, including a completely clipped row
    return centered / np.maximum(norm[:, None, None], 1)


class Station:
    """Match the full calibrated side first, then search the surveyed track."""

    def __init__(self, track: Track, rig: Registration) -> None:
        self.track: Track = track
        self.rig: Registration = rig
        self.view: View = View(rig.station, rig.station_k, rig.station_d)
        # Two track lengths either side of J1 cover the last visible end.
        # Search every 2 mm. On each side sample every 3 mm (six survey
        # pixels), fine enough to resolve the stripe and grab rails.
        travel: np.ndarray = np.arange(-256.0, 257.0, 2.0)
        s: np.ndarray = track.along[1] + travel
        side: np.ndarray = rig.side[::6, ::6]
        xyz: np.ndarray = rig.side_xyz[::6, ::6].reshape(-1, 3)
        uv: np.ndarray = self.view.project(track.poses(s), xyz)
        # Exclude samples whose bilinear footprint runs outside Station SD
        visible: np.ndarray = np.all((uv >= 0) & (uv < [639, 479]), axis=2)
        fraction: np.ndarray = visible.mean(1)
        # Require about 20 mm of the 156 mm panel for end detail
        keep: np.ndarray = fraction >= 0.125
        self.s: np.ndarray = s[keep] % track.length
        self.fraction: np.ndarray = fraction[keep]
        self.uv: np.ndarray = uv[keep].astype(np.float32)
        self.mask: np.ndarray = (
            visible[keep].reshape(-1, *side.shape).astype(np.float32)
        )
        self.count: np.ndarray = self.mask.sum((1, 2))
        self.width: np.ndarray = np.maximum(self.mask.sum(2), 1)
        self.panel: np.ndarray = _unit(side, self.mask, False)
        self.detail: np.ndarray = _unit(side, self.mask, True)

    def locate(self, red: np.ndarray) -> Fix | None:
        """Return rear contact and uncertainty in mm from one raw exposure."""
        if red.shape != (480, 640):
            return None
        travel: float | None = self.rig.locate(red)
        if travel is not None and abs(travel) < self.rig.margin:
            # The full template has a 0.5 mm sampling pitch
            return Fix(float(self.track.along[1]) + travel, 0.7)

        samples: np.ndarray = cv.remap(red, self.uv, None, cv.INTER_LINEAR).reshape(
            self.mask.shape
        )
        # Precomputed templates have zero mean on the same visible mask.
        # Only the sample energy needs a mean correction at frame time.
        pixels: np.ndarray = samples * self.mask
        rows: np.ndarray = pixels.sum(2)
        energy: np.ndarray = np.einsum("ijk,ijk->i", pixels, pixels)
        total: np.ndarray = energy - rows.sum(1) ** 2 / self.count
        residual: np.ndarray = energy - (rows**2 / self.width).sum(1)
        panel: np.ndarray = np.einsum("ijk,ijk->i", self.panel, pixels) / np.sqrt(
            np.maximum(total, 1)
        )
        detail: np.ndarray = np.einsum("ijk,ijk->i", self.detail, pixels) / np.sqrt(
            np.maximum(residual, 1)
        )
        # Keep the full panel contrast requirement and require stronger
        # agreement on the grab rails and doors when one end is missing.
        score: np.ndarray = (panel + detail) / 2
        i: int = int(score.argmax())
        if panel[i] < 0.70 or detail[i] < 0.50:
            return None
        # Reject another peak two studs away within 0.09 correlation
        delta: np.ndarray = np.abs(self.s - self.s[i])
        distant: np.ndarray = np.minimum(delta, self.track.length - delta) > 16
        if np.any(score[distant] >= score[i] - 0.09):
            return None
        # One search interval of error, inflated as visible area decreases
        return Fix(float(self.s[i]), float(2 / np.sqrt(self.fraction[i])))
