################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Draw all layers directly on the uncropped, rectified camera grid."""

from __future__ import annotations

import cv2 as cv
import numpy as np

from .model import Color
from .model import Face
from .model import boxcar
from .registration import transform


# MediaPipe body and hand indices in landmark order
BODY: tuple[tuple[int, ...], ...] = (
    (8, 6, 5, 4, 0, 1, 2, 3, 7),
    (9, 10),
    (11, 12, 24, 23, 11),
    (11, 13, 15, 17, 19, 15, 21),
    (12, 14, 16, 18, 20, 16, 22),
    (23, 25, 27, 29, 31, 27),
    (24, 26, 28, 30, 32, 28),
)
HAND: tuple[tuple[int, ...], ...] = (
    (0, 1, 2, 3, 4),
    (0, 5, 6, 7, 8),
    (5, 9, 10, 11, 12),
    (9, 13, 14, 15, 16),
    (13, 17, 18, 19, 20),
    (17, 0),
)


def draw_person(image: np.ndarray, groups: list[np.ndarray]) -> None:
    """One body, face and both hands. Input XY values are normalized."""
    for group, lines, color in zip(
        groups,
        (BODY, (), HAND, HAND),
        ((85, 242, 159), (248, 212, 107), (255, 145, 228), (62, 212, 255)),
    ):
        if not group.size or not np.isfinite(group).all():
            continue
        xy: np.ndarray = np.rint(group * np.array(image.shape[1::-1])).astype(np.int32)
        for path in lines:
            if max(path) < len(xy):
                cv.polylines(image, [xy[list(path)]], False, color, 2, cv.LINE_AA)
        for pt in xy:
            cv.circle(image, tuple(pt), 2 if lines else 1, color, -1, cv.LINE_AA)


def draw_tags(image: np.ndarray, detections: dict[int, np.ndarray]) -> None:
    for tag, quad in detections.items():
        pts: np.ndarray = np.rint(quad).astype(np.int32)
        cv.polylines(image, [pts], True, (33, 242, 238), 2, cv.LINE_AA)
        origin: tuple[int, int] = (
            int(pts[:, 0].min()),
            max(24, int(pts[:, 1].min()) - 7),
        )
        label: str = str(tag) if tag else "0 WORLD"
        for color, thickness in (((15, 20, 18), 5), ((33, 242, 238), 2)):
            cv.putText(
                image,
                label,
                origin,
                cv.FONT_HERSHEY_SIMPLEX,
                0.65,
                color,
                thickness,
                cv.LINE_AA,
            )


class CarRenderer:
    """Project a translucent mesh so the real car remains visible underneath."""

    def __init__(self) -> None:
        faces: list[Face] = boxcar()
        self.points: np.ndarray = np.vstack([f[0] for f in faces])
        self.offset: np.ndarray = np.cumsum([0] + [len(f[0]) for f in faces])
        self.colors: list[Color] = [f[1] for f in faces]

    def draw(self, image: np.ndarray, optical: np.ndarray, k: np.ndarray) -> None:
        xyz: np.ndarray = transform(optical, self.points)
        if np.min(xyz[:, 2]) <= 0:
            return
        uvw: np.ndarray = xyz @ k.T
        uv: np.ndarray = uvw[:, :2] / uvw[:, 2:]
        # Shade only front faces, far to near. Blend only the projected ROI
        first: np.ndarray = self.offset[:-1]
        normal: np.ndarray = np.cross(
            xyz[first + 1] - xyz[first], xyz[first + 2] - xyz[first]
        )
        visible: np.ndarray = np.sum(normal * xyz[first], axis=1) < 0
        normal /= np.linalg.norm(normal, axis=1)[:, None]
        light: np.ndarray = 0.69 - 0.27 * normal[:, 1] - 0.15 * normal[:, 2]
        depth: np.ndarray = np.add.reduceat(xyz[:, 2], first) / np.diff(self.offset)
        low: np.ndarray = np.maximum(0, np.floor(uv.min(0)).astype(int) - 2)
        high: np.ndarray = np.minimum(
            image.shape[1::-1], np.ceil(uv.max(0)).astype(int) + 3
        )
        if (low >= high).any():
            return
        roi: np.ndarray = image[low[1] : high[1], low[0] : high[0]]
        layer: np.ndarray = roi.copy()
        pixels: np.ndarray = np.rint(uv - low).astype(np.int32)
        for i in np.argsort(-depth):
            if visible[i]:
                shade: tuple[float, ...] = tuple(
                    float(v * light[i]) for v in self.colors[i]
                )
                cv.fillConvexPoly(
                    layer, pixels[first[i] : self.offset[i + 1]], shade, cv.LINE_AA
                )
        cv.addWeighted(layer, 0.62, roi, 0.38, 0, roi)
        cv.polylines(roi, [cv.convexHull(pixels)], True, (255, 245, 90), 1, cv.LINE_AA)
