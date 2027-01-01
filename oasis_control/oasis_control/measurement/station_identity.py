# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Non-actuating Station print identification in the distorted sensor plane.

A full observation supplies the origin. A later partial observation may
confirm that origin within one stream, never initialize a pose or rail lock.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2 as cv
import numpy as np


@dataclass(frozen=True)
class PrintKey:
    """Source camera, lens and mapping IDs with the active stream generation.

    Crop uses sensor X, Y, width and height in pixels. Binning is the
    delivered CameraInfo X and Y ratio, with unspecified 0 normalized to 1.
    """

    camera: str
    lens: str
    mapping: str
    generation: int
    crop: tuple[int, int, int, int]
    binning: tuple[int, int]

    def check(self) -> None:
        if (
            not self.camera
            or not self.lens
            or not self.mapping
            or type(self.generation) is not int
            or self.generation <= 0
            or len(self.crop) != 4
            or not all(type(v) is int for v in (*self.crop, *self.binning))
            or min(self.crop[:2]) < 0
            or min(self.crop[2:]) <= 0
            or len(self.binning) != 2
            or min(self.binning) <= 0
        ):
            raise ValueError("missing optical identity")


@dataclass(frozen=True)
class PrintIndex:
    """The 48 internal intersections in sensor output pixels, with source time."""

    key: PrintKey
    exposure_ns: int
    points: tuple[tuple[float, float], ...]


def _validate(gray: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """Require physical ends and top edge in addition to the inner lattice."""
    if gray.shape != (480, 640) or gray.dtype != np.uint8:
        raise ValueError("sensor geometry")
    p: np.ndarray = np.array(uv, dtype=np.float32, copy=True)
    if p.shape not in ((24, 2), (48, 2)) or not np.isfinite(p).all():
        raise ValueError("incomplete print")
    grid: np.ndarray = p.reshape(-1, 8, 2)
    if not np.all((p >= [8, 8]) & (p < [631, 471])) or np.any(p[:24, 1] >= 172):
        raise ValueError("unsupported aperture")
    if np.any(np.diff(grid[:, :, 0], axis=1) <= 0) or np.any(
        np.diff(grid[:, :, 1], axis=0) <= 0
    ):
        raise ValueError("orientation")
    q: np.ndarray = cv.cornerSubPix(gray, p.copy(), (6, 6), (-1, -1), (3, 12, 0.01))
    err: np.ndarray = np.linalg.norm(p - q.reshape(-1, 2), axis=1)
    if not (np.median(err[:24]) <= 0.8 and err.max() <= 2):
        raise ValueError("corner residual")
    x, y = np.rint(p).astype(int).T
    k: np.ndarray = np.arange(len(p))
    sign: np.ndarray = np.where((k // 8 + k % 8) % 2, 1, -1)

    def sample(i: int, j: int) -> np.ndarray:
        return gray[y + j, x + i].astype(int) * sign

    contrast: np.ndarray = np.minimum(sample(-7, -7), sample(7, 7)) - np.maximum(
        sample(-7, 7), sample(7, -7)
    )
    if contrast.min() < 20:
        raise ValueError("saddle polarity or contrast")

    # The first and last top cells are black. Across both outer edges
    # the print must turn white. A periodic interior match alone is unsafe.
    def level(pt: np.ndarray) -> float:
        u, v = np.rint(pt).astype(int)
        if not (2 <= u < 638 and 2 <= v < 478):
            raise ValueError("cropped border")
        return float(np.median(gray[v - 2 : v + 3, u - 2 : u + 3]))

    for j, adj in ((0, 1), (7, 6)):
        origin: np.ndarray = grid[0, j]
        across: np.ndarray = origin - grid[0, adj]
        up: np.ndarray = origin - grid[1, j]
        dark: float = level(origin + 0.5 * (across + up))
        if (
            min(
                level(origin + 1.28 * across + 0.5 * up),
                level(origin + 0.5 * across + 1.28 * up),
            )
            - dark
            < 20
        ):
            raise ValueError("unconfirmed outer border")
    return q.reshape(-1, 2)


def identify(gray: np.ndarray, key: PrintKey, ns: int) -> PrintIndex:
    """Offline full-board proposal. Does not modify any calibration."""
    key.check()
    if (
        type(ns) is not int
        or ns <= 0
        or gray.shape != (480, 640)
        or gray.dtype != np.uint8
    ):
        raise ValueError("source")
    ok, found = cv.findChessboardCornersSB(gray, (8, 6), flags=cv.CALIB_CB_ACCURACY)
    if not ok:
        raise ValueError("full print required")
    raw: np.ndarray = found.reshape(6, 8, 2)
    if raw[0, 0, 0] > raw[0, -1, 0]:
        raw = raw[::-1, ::-1]
    refined: np.ndarray = _validate(gray, raw.reshape(-1, 2))
    return PrintIndex(key, ns, tuple((float(u), float(v)) for u, v in refined))


def confirm(
    index: PrintIndex, gray: np.ndarray, key: PrintKey, ns: int, anchors: np.ndarray
) -> np.ndarray:
    """Check independently supplied corner indices against a full witness."""
    key.check()
    if (
        key != index.key
        or type(ns) is not int
        or not 0 < index.exposure_ns < ns
        or len(index.points) != 48
    ):
        raise ValueError("unbound exposure")
    if anchors.shape != (24, 2):
        raise ValueError("indices")
    ref: np.ndarray = np.asarray(index.points[:24])
    difference: np.ndarray = np.linalg.norm(ref - anchors, axis=1)
    if not (np.median(difference) <= 0.8 and difference.max() <= 2):
        raise ValueError("print identity")
    return _validate(gray, anchors)
