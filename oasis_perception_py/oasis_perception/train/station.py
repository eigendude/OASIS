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

from typing import Any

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

    # Two 128 mm straights in each direction from J1, including the J0 seam
    RANGE_MM: float = 256.0

    def __init__(self, track: Track, rig: Registration) -> None:
        self.track: Track = track
        self.rig: Registration = rig
        self.view: View = View(rig.station, rig.station_k, rig.station_d)
        # Two track lengths either side of J1 cover the last visible end.
        # Search every 2 mm. On each side sample every 3 mm (six survey
        # pixels), fine enough to resolve the stripe and grab rails.
        travel: np.ndarray = np.arange(-self.RANGE_MM, self.RANGE_MM + 1, 2.0)
        s: np.ndarray = track.along[1] + travel
        side: np.ndarray = rig.side[::6, ::6]
        xyz: np.ndarray = rig.side_xyz[::6, ::6].reshape(-1, 3)
        uv: np.ndarray = self.view.project(track.poses(s), xyz)
        # Reserve the vertical search range inside the bilinear footprint.
        # Station recordings span up to 20 pixels of vertical residual.
        limit: int = 20
        visible: np.ndarray = np.all(
            (uv >= [0, limit]) & (uv < [639, 479 - limit]), axis=2
        )
        fraction: np.ndarray = visible.mean(1)
        # Require about 20 mm of the 156 mm panel for end detail
        rows: np.ndarray = visible.reshape(-1, *side.shape).any(2)
        keep: np.ndarray = (fraction >= 0.125) & rows.all(1)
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

        # Station sees the horizontal stripe at different heights through
        # the curve. Sample five positions across each visible row, spanning
        # both ends, the midpoint and the two quarter points. Only this
        # sparse sample needs to be repeated for each vertical offset.
        first: np.ndarray = self.mask.argmax(2)
        last: np.ndarray = self.mask.shape[2] - 1 - self.mask[:, :, ::-1].argmax(2)
        x: np.ndarray = np.rint(np.linspace(first, last, 5, axis=2)).astype(int)
        i, y, _ = np.indices(x.shape)
        sample: np.ndarray = self.uv.reshape(*self.mask.shape, 2)[i, y, x]
        reference: np.ndarray = side[y, x].reshape(len(self.s), -1).astype(np.float32)
        self.profile: np.ndarray = reference - reference.mean(1, keepdims=True)
        # Try both directions through the largest observed offset (20 px).
        # Two-pixel spacing leaves at most 1 px of vertical sampling error.
        self.offsets: np.ndarray = np.arange(-limit, limit + 1, 2, dtype=np.float32)
        probes: np.ndarray = np.tile(
            sample.reshape(len(self.s), -1, 2), (len(self.offsets), 1, 1, 1)
        )
        probes[:, :, :, 1] += self.offsets[:, None, None]
        self.probes: np.ndarray = probes.reshape(-1, self.profile.shape[1], 2)

    def _aligned(self, gray: np.ndarray) -> np.ndarray:
        """Align each candidate in image Y without changing its track pose."""
        sparse: np.ndarray = cv.remap(gray, self.probes, None, cv.INTER_LINEAR)
        pixels: np.ndarray = sparse.reshape(
            len(self.offsets), *self.profile.shape
        ).astype(np.float32)
        pixels -= pixels.mean(2, keepdims=True)
        energy: np.ndarray = np.einsum("ijk,ijk->ij", pixels, pixels)
        # Reference norm is constant across offsets for a given position
        match: np.ndarray = np.einsum("jk,ijk->ij", self.profile, pixels) / np.sqrt(
            np.maximum(energy, 1)
        )
        uv: np.ndarray = self.uv.copy()
        uv[:, :, 1] += self.offsets[match.argmax(0), None]
        return uv

    def locate(
        self, image: np.ndarray, trace: dict[str, Any] | None = None
    ) -> Fix | None:
        """Return rear contact and uncertainty in mm from raw BGR or mono."""
        if image.shape not in ((480, 640), (480, 640, 3)):
            return None
        red: np.ndarray = image if image.ndim == 2 else image[:, :, 2]
        travel: float | None = self.rig.locate(red, trace)
        if travel is not None and abs(travel) < self.rig.margin:
            if trace is not None:
                trace.update(branch="central", fraction=1, offset_px=[0, 0])
            # The full template has a 0.5 mm sampling pitch
            return Fix(float(self.track.along[1]) + travel, 0.7)

        # Use luma to retain dim grab rails under colored lighting. Smooth
        # JPEG noise within one projected sample interval (about 5 px).
        gray: np.ndarray = (
            image if image.ndim == 2 else cv.cvtColor(image, cv.COLOR_BGR2GRAY)
        )
        gray = cv.GaussianBlur(gray, (5, 5), 1.2)
        aligned: np.ndarray = self._aligned(gray)
        samples: np.ndarray = cv.remap(gray, aligned, None, cv.INTER_LINEAR).reshape(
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
        # Reject another peak two studs away within 0.09 correlation
        delta: np.ndarray = np.abs(self.s - self.s[i])
        distant: np.ndarray = np.minimum(delta, self.track.length - delta) > 16
        if trace is not None:
            second: int = int(np.argmax(np.where(distant, score, -np.inf)))
            trace.update(
                branch="wide",
                candidate_mm=self.s[i],
                panel=panel[i],
                detail=detail[i],
                fraction=self.fraction[i],
                offset_px=[0, aligned[i, 0, 1] - self.uv[i, 0, 1]],
                competitor_mm=self.s[second],
                competitor_score=score[second],
                reason=(
                    "panel"
                    if panel[i] < 0.70
                    else "detail" if detail[i] < 0.50 else "ambiguity"
                ),
            )
        if panel[i] < 0.70 or detail[i] < 0.50:
            return None
        if np.any(score[distant] >= score[i] - 0.09):
            return None
        if trace is not None:
            trace["reason"] = "accepted"
        # One search interval of error, inflated as visible area decreases
        return Fix(float(self.s[i]), float(2 / np.sqrt(self.fraction[i])))
