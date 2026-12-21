################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Convex faces for rigid train parts, with dimensions in millimetres."""

from __future__ import annotations

import numpy as np


Point = tuple[float, float, float]
Color = tuple[int, int, int]  # BGR, as consumed by OpenCV
Face = tuple[np.ndarray, Color]


class Mesh:
    """Collect planar polygons wound counterclockwise from outside."""

    def __init__(self) -> None:
        self.faces: list[Face] = []

    def _join(self, base: np.ndarray, top: np.ndarray, color: Color) -> None:
        for i in range(len(base)):
            side: np.ndarray = np.array([base[i - 1], base[i], top[i], top[i - 1]])
            self.faces.append((side, color))

    def _solid(self, base: np.ndarray, top: np.ndarray, color: Color) -> None:
        self.faces.extend([(base[::-1], color), (top, color)])
        self._join(base, top, color)

    def box(self, center: Point, size: Point, color: Color) -> None:
        """Axis-aligned brick specified by center and full extents."""
        corners: np.ndarray = np.array(
            [[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1]]
        )
        base: np.ndarray = center + corners * (np.asarray(size) / 2)
        self._solid(base, base + [0, 0, size[2]], color)

    def beam(
        self,
        start: Point,
        end: Point,
        width: float,
        depth: float,
        color: Color,
        axis: int = 1,
    ) -> None:
        """Rectangular strut in a plane normal to the depth axis."""
        across: np.ndarray = np.eye(3)[axis] * (depth / 2)
        up: np.ndarray = np.cross(np.subtract(end, start), across)
        up *= width / (2 * np.linalg.norm(up))
        base: np.ndarray = np.array(
            [-across - up, across - up, across + up, -across + up]
        )
        self._solid(base + start, base + end, color)

    def tube(
        self,
        start: Point,
        end: Point,
        radius: float,
        color: Color,
        bore: float = 0,
        sides: int = 12,
    ) -> None:
        """Solid cylinder or open annulus along the given segment."""
        direction: np.ndarray = np.subtract(end, start)
        direction = direction / np.linalg.norm(direction)
        u: np.ndarray = np.cross(direction, np.eye(3)[np.argmin(abs(direction))])
        u /= np.linalg.norm(u)
        v: np.ndarray = np.cross(direction, u)
        angles: np.ndarray = np.arange(sides)[:, None] * (2 * np.pi / sides)
        ring: np.ndarray = np.cos(angles) * u + np.sin(angles) * v
        outer: np.ndarray = radius * ring
        if not bore:
            self._solid(start + outer, end + outer, color)
            return

        inner: np.ndarray = bore * ring
        self._join(start + outer, end + outer, color)
        self._join(end + inner, start + inner, color)
        self._join(end + outer, end + inner, color)
        self._join(start + inner, start + outer, color)
