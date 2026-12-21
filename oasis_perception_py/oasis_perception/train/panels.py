################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Search the closed track for the yellow body and paired dark stripes."""

from __future__ import annotations

from typing import Any

import cv2 as cv
import numpy as np

from .flow import BODY
from .flow import Fix
from .registration import Registration
from .track import Track
from .track import View


def sampling_grid(view: View, poses: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Sample the two visible walls in proportion to projected width."""
    uv: np.ndarray = view.project(poses, BODY).reshape(-1, 4, 2, 2)
    eye: np.ndarray = np.linalg.inv(view.camera)[:3, 3] - poses[:, :3, 3]
    # BODY indexes sides by bit 0, ends by bit 1. Mid-body is at X = 79
    side: np.ndarray = np.sum(eye * poses[:, :3, 1], 1) > 0
    end: np.ndarray = np.sum(eye * poses[:, :3, 0], 1) > 79
    corner: np.ndarray = side.astype(int) + 2 * end.astype(int)
    row: np.ndarray = np.arange(len(poses))
    near: np.ndarray = uv[row, corner]
    side_edge: np.ndarray = uv[row, corner ^ 2]
    end_edge: np.ndarray = uv[row, corner ^ 1]
    a: np.ndarray = np.linalg.norm((near - side_edge).mean(1), axis=1)
    b: np.ndarray = np.linalg.norm((near - end_edge).mean(1), axis=1)
    ratio: np.ndarray = np.clip(a / np.maximum(a + b, 1e-6), 0.001, 0.999)[:, None]
    # Twelve columns inset from both edges to allow for lens residuals
    x: np.ndarray = np.linspace(0.06, 0.94, 12)[None, :]
    along: np.ndarray = np.minimum(1, x / ratio)
    across: np.ndarray = np.maximum(0, (x - ratio) / (1 - ratio))
    walls: np.ndarray = (
        side_edge[:, None]
        + (near - side_edge)[:, None] * along[:, :, None, None]
        + (end_edge - near)[:, None] * across[:, :, None, None]
    )
    # Three heights each in lower yellow, stripe and upper yellow. Check
    # for yellow clutter above the roof and immediately below the body.
    heights: np.ndarray = np.array([52, 66, 74, 79, 83, 87, 92, 102, 112, 141, 152, 34])
    pixels: np.ndarray = (
        walls[:, :, 0, None, :]
        + (walls[:, :, 1, None, :] - walls[:, :, 0, None, :])
        * ((heights - 41) / 79)[None, None, :, None]
    )
    return pixels.astype(np.float32), np.ptp(uv.mean(2)[:, :, 0], axis=1)


def yellow_fraction(samples: np.ndarray) -> np.ndarray:
    """Score yellow panel chroma under variable TV and room illumination."""
    b, g, r = samples.transpose(3, 0, 1, 2)
    # Green cast can depress red to half of green. Blue stays low.
    return np.clip((np.minimum(r, g) - b - 6) / 27, 0, 1) * np.clip(
        (r - 0.43 * g + 9) / 18, 0, 1
    )


def evidence(
    image: np.ndarray, pixels: np.ndarray, span: np.ndarray, *, confirm: bool = False
) -> np.ndarray:
    """Illumination-tolerant color and stripe evidence for each candidate."""
    flat: np.ndarray = pixels.reshape(len(pixels), -1, 2)
    samples: np.ndarray = (
        cv.remap(image, flat, None, cv.INTER_LINEAR)
        .reshape(*pixels.shape[:3], 3)
        .astype(np.float32)
    )
    g: np.ndarray = samples[:, :, :, 1]
    if confirm:
        # The distant panel spans under 25 pixels. Its green channel
        # falls from 48 counts to about 30 in dim frames. Compensate by
        # up to 1.5x for chroma only, retaining the raw stripe contrast.
        level: np.ndarray = g[:, :, 6:9].mean((1, 2))
        gain: np.ndarray = np.where(
            span < 25, np.clip(48 / np.maximum(level, 1), 1, 1.5), 1
        )
        samples = samples * gain[:, None, None, None]
    yellow: np.ndarray = yellow_fraction(samples)
    upper: np.ndarray = yellow[:, :, 6:9].mean((1, 2))
    lower: np.ndarray = yellow[:, :, :3].mean((1, 2))
    above: np.ndarray = yellow[:, :, 9:11].mean((1, 2))
    below: np.ndarray = yellow[:, :, -1].mean(1)
    contrast: np.ndarray = (
        np.minimum(g[:, :, 2], g[:, :, 6]) - g[:, :, 3:6].min(2)
    ).mean(1)
    # Give the upper panel more weight as scenery obscures the lower
    # panel at Station. A 38-count stripe is strong in either exposure.
    score: np.ndarray = (
        0.6 * upper
        + 0.4 * lower
        - 0.34 * above
        - 0.12 * below
        + 0.24 * np.clip(contrast / 38, -0.30, 1)
    )
    valid: np.ndarray = (span >= 5) & (upper > 0.32) & (lower > 0.14) & (contrast > 4)
    valid &= np.all(
        (flat >= 0) & (flat < np.array(image.shape[1::-1]) - 1), axis=(1, 2)
    )
    return np.where(valid, score, 0.0)


def panel_edges(image: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Score simultaneous yellow-to-background transitions at both ends."""
    # Use the upper wall above the stripe. The outer columns span 88% of
    # the silhouette. Step horizontally from 6% inside to 6% outside.
    inside: np.ndarray = grid[:, [0, -1], 6:9]
    outside: np.ndarray = inside.copy()
    outside[..., 0] += (12 / 88) * (inside[..., 0] - inside[:, ::-1, :, 0])
    pixels: np.ndarray = np.concatenate((inside, outside), axis=1)
    samples: np.ndarray = (
        cv.remap(
            image,
            pixels.reshape(len(grid), -1, 2),
            None,
            cv.INTER_LINEAR,
            borderMode=cv.BORDER_REPLICATE,
        )
        .reshape(len(grid), 2, 2, 3, 3)
        .astype(np.float32)
    )
    # Compare yellow chroma in the three rows. A 38-count drop at the
    # weaker end earns at most the same weight as the dark stripe.
    b, g, r = samples.transpose(4, 0, 1, 2, 3)
    yellow: np.ndarray = ((g + r) * 0.5 - b).mean(axis=3)
    return 0.24 * np.clip((yellow[:, 0] - yellow[:, 1]).min(axis=1) / 38, 0, 1)


class Panels:
    """Search at one-stud spacing. Reuse the grid until Hallway moves."""

    def __init__(self, track: Track, rig: Registration) -> None:
        self.track: Track = track
        self.rig: Registration = rig
        self.steps: np.ndarray = np.arange(0, track.length, 8.0)
        self.poses: np.ndarray = track.poses(self.steps)
        self.hall: View = View(track.hallway, track.k, track.d)
        self.grid: tuple[np.ndarray, np.ndarray] = sampling_grid(self.hall, self.poses)

    def register_hallway(self, camera: np.ndarray) -> View:
        """Project every 3D candidate into the raw color frame for this exposure."""
        if not np.array_equal(camera, self.hall.camera):
            self.hall = View(camera, self.track.k, self.track.d)
            self.grid = sampling_grid(self.hall, self.poses)
        return self.hall

    def confirm(
        self,
        image: np.ndarray,
        view: View,
        hint: Fix,
        trace: dict[str, Any] | None = None,
    ) -> tuple[Fix, np.ndarray] | None:
        """Require both yellow panels and the stripe near another view's fix.

        The second camera only limits the search. A bounded pixel offset
        absorbs projection error without changing the surveyed world frame.
        """
        if abs(self.track.delta(hint.s, 0)) < 400:
            end = self.rear(image, view, hint.s, trace)
            if end is not None:
                return end, np.zeros(2)
        # Check +/-32 mm travel, with +/-20 px registration error at HD
        # resolution. The room survey showed up to 15 px at the far bend.
        travel: np.ndarray = np.arange(-32.0, 33.0, 16.0)
        poses: np.ndarray = self.track.poses(hint.s + travel)
        grid, span = sampling_grid(view, poses)
        offsets: np.ndarray = (
            np.mgrid[-20:21:2, -20:21:2].reshape(2, -1).T.astype(np.float32)
        )
        bank: np.ndarray = grid[:, None] + offsets[None, :, None, None, :]
        scores: np.ndarray = evidence(
            image,
            bank.reshape(-1, *grid.shape[1:]),
            np.repeat(span, len(offsets)),
            confirm=True,
        ).reshape(len(travel), -1)
        # Penalize large shifts and prefer the closest consistent panel
        ranks: np.ndarray = (
            scores
            - 0.004 * np.linalg.norm(offsets, axis=1)
            - 0.002 * np.abs(travel[:, None])
        )
        i, j = np.unravel_index(ranks.argmax(), scores.shape)
        if trace is not None:
            runner: int = int(
                np.argmax(np.where(np.arange(len(travel)) != i, ranks.max(1), -np.inf))
            )
            trace.update(
                branch="side",
                candidate_mm=(hint.s + travel[i]) % self.track.length,
                panel=scores[i, j],
                rank=ranks[i, j],
                offset_px=offsets[j],
                width_px=span[i],
                competitor_mm=(hint.s + travel[runner]) % self.track.length,
                competitor_score=ranks[runner].max(),
            )
        if scores[i, j] < 0.46 or ranks[i, j] < 0.35:
            return None
        # Narrow panels have much poorer along-track observability
        sigma: float = 42.0 if span[i] < 25 else 22.0
        return Fix(float(hint.s + travel[i]) % self.track.length, sigma), offsets[j]

    def locate(
        self, image: np.ndarray, trace: dict[str, Any] | None = None
    ) -> Fix | None:
        """Search the whole Hallway view. Reject competing distant peaks."""
        grid: tuple[np.ndarray, np.ndarray] = self.grid
        # Estimate the color cast on the white wall above J1. Dynamic room
        # lighting otherwise makes the yellow body pink or green. Only use
        # a bright, nearly neutral reference and bound the channel gains.
        j1: int = int(np.argmin(abs(self.steps - self.track.along[1])))
        patch: np.ndarray = cv.remap(
            image, grid[0][j1, :, 9:11].copy(), None, cv.INTER_LINEAR
        )
        wall: np.ndarray = np.median(patch, axis=(0, 1))
        if wall.min() > 150 and wall.max() / wall.min() < 1.55 and np.ptp(wall) > 14:
            gain: np.ndarray = np.clip(wall[1] / wall, 0.68, 1.35)
            image = cv.transform(image, np.diag(gain))
        score: np.ndarray = evidence(image, *grid)
        # A yellow cast can make a stripe match over most of the car.
        # Check both ends before picking a peak, but require the original
        # panel score and a 6% inset of at least 4 px for edge evidence.
        wide: np.ndarray = np.flatnonzero((score >= 0.43) & (grid[1] >= 67))
        if wide.size:
            score[wide] += panel_edges(image, grid[0][wide])
        i: int = int(score.argmax())
        s: float = float(self.steps[i])
        delta: np.ndarray = (
            self.steps - s + self.track.length / 2
        ) % self.track.length - self.track.length / 2
        if trace is not None:
            rival: int = int(np.argmax(np.where(abs(delta) > 180, score, -np.inf)))
            trace.update(
                branch="route",
                candidate_mm=s,
                panel=score[i],
                width_px=grid[1][i],
                competitor_mm=self.steps[rival],
                competitor_score=score[rival],
                reason="panel" if score[i] < 0.43 else "ambiguity",
            )
        if score[i] < 0.43:
            return None
        if score[abs(delta) > 180].max() > score[i] - 0.09:
            return None
        # On a bend the end can match on both sides of the tangent.
        # Check yellow immediately outside the model to resolve that case.
        near: np.ndarray = np.flatnonzero(abs(delta) <= 120)
        if grid[1][i] < 36 and np.ptp(grid[1][near]) > 9:
            return self.end_on(image, near, trace)
        if trace is not None:
            trace["reason"] = "accepted"
        # Weighted sub-grid centroid around one local maximum
        weights: np.ndarray = np.where(
            abs(delta) <= 48, np.maximum(0, score - score[i] + 0.12), 0
        )
        return Fix(
            s + float(np.average(delta, weights=weights)),
            13.0 if grid[1][i] > 65 else 32.0,
        )

    def end_on(
        self, image: np.ndarray, near: np.ndarray, trace: dict[str, Any] | None = None
    ) -> Fix | None:
        # Allow the fixed registration residual over a narrow end panel
        offsets: np.ndarray = (
            np.mgrid[-12:13:3, -8:9:2].reshape(2, -1).T.astype(np.float32)
        )
        grid, span = self.grid
        bank: np.ndarray = grid[near, None] + offsets[None, :, None, None, :]
        pixels: np.ndarray = bank.reshape(-1, *grid.shape[1:])
        score: np.ndarray = evidence(image, pixels, np.repeat(span[near], len(offsets)))
        # Extrapolate beyond the two end columns by 19% of panel width
        edges: np.ndarray = pixels[:, [0, -1]]
        outside: np.ndarray = edges + 0.19 * (edges - edges[:, ::-1])
        samples: np.ndarray = (
            cv.remap(image, outside.reshape(len(outside), -1, 2), None, cv.INTER_LINEAR)
            .reshape(*outside.shape[:3], 3)
            .astype(np.float32)
        )
        score -= 0.37 * yellow_fraction(samples)[:, :, :9].mean((1, 2))
        scores: np.ndarray = score.reshape(len(near), -1) - 0.007 * np.linalg.norm(
            offsets, axis=1
        )
        best: np.ndarray = scores.max(1)
        if trace is not None:
            i, j = np.unravel_index(scores.argmax(), scores.shape)
            trace.update(
                branch="end",
                end_score=best.max(),
                offset_px=offsets[j],
                reason="end score",
            )
        if best.max() < 0.43:
            return None
        if trace is not None:
            trace["reason"] = "accepted"
        s: float = float(self.steps[near[best.argmax()]])
        weights: np.ndarray = np.maximum(0, best - best.max() + 0.12)
        distance: np.ndarray = (
            self.steps[near] - s + self.track.length / 2
        ) % self.track.length - self.track.length / 2
        return Fix(
            (s + float(np.average(distance, weights=weights))) % self.track.length, 32.0
        )

    def rear(
        self,
        image: np.ndarray,
        view: View,
        hint_mm: float,
        trace: dict[str, Any] | None = None,
    ) -> Fix | None:
        """Use the calibrated end markings for finer localization near J1."""
        eye: np.ndarray = np.linalg.inv(view.camera)[:3, 3]
        if eye[0] >= 0 or abs(eye[1]) > -eye[0]:
            return None
        # The panel is resolvable at the surveyed scale along the bridge
        search: np.ndarray = np.arange(-384.0, 385.0, 4.0)
        # The consensus gate cannot use offsets over 90 mm. Restrict
        # the fixed 4 mm grid without moving it with the seed.
        search = search[np.abs(search - self.track.delta(hint_mm, 0)) <= 90]
        uv: np.ndarray = view.project(self.track.poses(search), self.rig.end_xyz)
        score: np.ndarray = self.rig.end_score(image[:, :, 2], uv)
        score[
            np.any((uv < 0) | (uv >= np.array(image.shape[1::-1]) - 1), axis=(1, 2))
        ] = 0
        i: int = int(score.argmax())
        if trace is not None:
            trace.update(
                branch="rear",
                rear_mm=search[i] % self.track.length,
                rear_score=score[i],
            )
        if score[i] < 0.65:
            return None
        return Fix(float(search[i]) % self.track.length, 6.0)
