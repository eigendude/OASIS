# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Experimental material geometry. Internal millimetres. No estimator prior."""

from __future__ import annotations

from collections.abc import Callable
from collections.abc import Sequence
from typing import Any

import cv2 as cv
import numpy as np


def lift(x: float | np.ndarray, q: np.ndarray) -> float | np.ndarray:
    return (
        np.maximum(0.0, 1.0 - abs(np.asarray(x)[..., None] - [0, 128, 256]) / 128)
        @ q[3:6]
    ) + q[7]


# Nominal centre pivot in mm, with yaw and pitch scaled at 208 mm
PIVOT = np.array([208.0, 168.0, 12.8])
X = np.arange(32.0, 385.0, 32.0)
U = np.arange(32.0, 613.0, 10.0)
TIES = np.array([[x, 168.0, 12.8] for x in X])
HEADS = np.array(
    [[x, y, 19.2] for y in (148.0, 188.0) for x in np.arange(-35.0, 500.0, 5.0)]
)
ZERO = np.zeros(9)
# SI factors for XY, yaw, three joint lifts, bank, heave and pitch
UNITS = np.array([0.001, 0.001, 1 / 208, 0.001, 0.001, 0.001, 1 / 20, 0.001, 1 / 208])
MODES = dict(
    xy=3, planar=7, j0=15, j1=23, j2=39, bank=71, heave=135, pitch=391, joints=63
)


def rigid(q: np.ndarray) -> np.ndarray:
    # Right handed bank about the longitudinal axis. Positive pitch raises +X.
    c, s = np.cos(q[2] / 208.0), np.sin(q[2] / 208.0)
    a, b = np.cos(q[6] / 20.0), np.sin(q[6] / 20.0)
    h, k = np.cos(q[8] / 208.0), np.sin(q[8] / 208.0)
    t = np.eye(4)
    r = (
        np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        @ np.array([[h, 0, -k], [0, 1.0, 0], [k, 0, h]])
        @ np.array([[1, 0, 0], [0, a, -b], [0, b, a]])
    )
    t[:3, :3] = r
    t[:3, 3] = PIVOT + np.array([q[0], q[1], 0]) - r @ PIVOT
    return t


def deform(points: np.ndarray, q: np.ndarray) -> np.ndarray:
    x = points.copy()
    x[:, 2] += lift(x[:, 0], q)
    d = rigid(q)
    return x @ d[:3, :3].T + d[:3, 3]


class Geometry:
    def __init__(
        self,
        base: dict[str, Any],
        lock: Any,
        project: Callable[[dict[str, Any], np.ndarray, np.ndarray], np.ndarray],
    ) -> None:
        self.t0 = np.asarray(base["camera_from_T0_mm"])
        self.t = np.asarray(lock.geometry(base)["camera_from_T0_mm"])
        self.nominal = np.linalg.solve(self.t0, self.t)
        self.k, self.d = np.array(base["K"]), np.array(base["D"])
        self.axis = np.array(base["legacy_axis"])
        self.line = 291.5 + base["panel_shift_px"]
        self.offset = base["edge_to_contact_mm"]
        self.uv0 = project(base, self.t0, TIES)
        self.project: Callable[[np.ndarray], np.ndarray] = lambda pts: project(
            base, self.t, pts
        )
        self.z0 = self.render(ZERO)
        self.offset_px = self.z0[:24].reshape(12, 2) - self.uv0
        self.pred = self.z0[24:].reshape(2, 59)

        def diff(f: Callable[[np.ndarray], np.ndarray], eye: np.ndarray) -> np.ndarray:
            return np.ascontiguousarray(
                np.column_stack([(f(x) - f(-x)) / 0.002 for x in 0.001 * eye])
            )

        self.H = diff(self.render, np.eye(9))
        self.A = diff(lambda a: self.render(ZERO, a), np.eye(2))

    def render(
        self, q: np.ndarray, shift: Sequence[float] | np.ndarray = (0.0, 0.0)
    ) -> np.ndarray:
        ties = self.project(deform(TIES, q)) + shift
        rails = (self.project(deform(HEADS, q)) + shift).reshape(2, -1, 2)
        return np.r_[
            ties.ravel(), *[np.interp(U, p[::-1, 0], p[::-1, 1]) for p in rails]
        ]

    def contact(
        self,
        pixel: Sequence[float] | np.ndarray,
        shift: Sequence[float] | np.ndarray,
        q: np.ndarray,
    ) -> np.ndarray:
        # Local parallel section at the edge. This approximation cannot recover
        # vehicle pitch, compliance or hidden wheel contacts from one panel.
        u, v = np.asarray(pixel) - shift
        # Second scan row is sensor-fixed even during camera image translation.
        if not (0 <= u - 46 < u < 640 and 0 <= v < 480):
            raise ValueError("edge")
        rays = cv.undistortPoints(
            np.array([[[u - 46.0, v], [u, self.line - shift[1]]]], "d"), self.k, self.d
        ).reshape(2, 2)
        delta = rigid(q)
        pose = self.t @ delta
        o = -pose[:3, :3].T @ pose[:3, 3]
        a, b = np.column_stack([rays, np.ones(2)]) @ pose[:3, :3]
        if abs(a[2]) < 1e-12 or abs(b[1]) < 1e-12:
            raise ValueError("parallel")
        height = 0.0
        for _ in range(6):
            z = 107.2 + height
            y = o[1] + a[1] * (z - o[2]) / a[2]
            x = o[0] + b[0] * (y - o[1]) / b[1]
            if (z - o[2]) / a[2] <= 0 or (y - o[1]) / b[1] <= 0:
                raise ValueError("ray")
            updated = float(lift(x, q))
            if abs(updated - height) < 1e-7:
                break
            height = updated
        else:
            raise ValueError("local model")
        fixed = (self.nominal @ delta @ np.array([x, y, z, 1]))[:3]
        rear = (fixed - self.axis[:3, 3]) @ self.axis[:3, 0]
        legacy = (np.array([x, y, 107.2]) - self.axis[:3, 3]) @ self.axis[:3, 0]
        out = np.array([x + self.offset, y, rear, legacy])
        if not np.isfinite(out).all():
            raise ValueError("ray")
        return out

    def endpoint(
        self,
        pixel: Sequence[float] | np.ndarray,
        shift: Sequence[float] | np.ndarray,
        q: np.ndarray,
    ) -> np.ndarray:
        raw = self.contact(pixel, (0.0, 0.0), ZERO)
        camera = self.contact(pixel, shift, ZERO)
        global_q = q.copy()
        global_q[3:] = 0.0
        glob = self.contact(pixel, shift, global_q)
        material = self.contact(pixel, shift, q)
        return (
            np.r_[
                raw[0],
                camera[0] - raw[0],
                glob[0] - camera[0],
                material[0] - glob[0],
                material,
            ]
            * 0.001
        )

    def sensitivity(
        self,
        pixel: Sequence[float] | np.ndarray,
        shift: Sequence[float] | np.ndarray,
        q: np.ndarray,
    ) -> np.ndarray:
        # SI output with respect to [panel px, print px, SI modes].
        def evaluate(row: np.ndarray) -> np.ndarray:
            return self.contact(row[:2], row[2:4], row[4:]) * 0.001

        v = np.r_[pixel, shift, q]
        return (
            np.column_stack(
                [
                    (evaluate(v + d) - evaluate(v - d)) / 0.002
                    for d in 0.001 * np.eye(13)
                ]
            )
            / np.r_[np.ones(4), UNITS]
        )
