################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Parametric model of the measured yellow boxcar, in millimeters."""

from __future__ import annotations

import numpy as np


# BGR palette for the projected mesh
Color = tuple[int, int, int]
Face = tuple[np.ndarray, Color]
YELLOW: Color = (22, 194, 251)
RED: Color = (42, 57, 228)
BLACK: Color = (42, 37, 31)
SILVER: Color = (192, 205, 211)


def boxcar() -> list[Face]:
    """Return outward-wound polygons around the rear axle ground projection.

    X follows the car toward the other platform, Y points to the Station
    camera, Z points up. Body length and width are 20 and 4 LEGO studs.
    """
    faces: list[Face] = []

    def prism(ring: np.ndarray, delta: np.ndarray, color: Color) -> None:
        top: np.ndarray = ring + delta
        faces.extend([(ring[::-1], color), (top, color)])
        for i in range(len(ring)):
            faces.append((np.array([ring[i - 1], ring[i], top[i], top[i - 1]]), color))

    def brick(
        x: float,
        y: float,
        z: float,
        length: float,
        width: float,
        height: float,
        color: Color,
    ) -> None:
        base: np.ndarray = np.array(
            [
                [x, y, z],
                [x + length, y, z],
                [x + length, y + width, z],
                [x, y + width, z],
            ],
            float,
        )
        prism(base, np.array([0, 0, height]), color)

    # Wheels on two bogies, estimated from the Station SD image
    angle: np.ndarray = np.arange(12) * np.pi / 6
    for x in (0, 48, 112, 160):
        brick(x - 2, -19, 8, 4, 38, 4, BLACK)
        for y in (-22, 18):
            ring: np.ndarray = np.column_stack(
                (
                    x + 10 * np.cos(angle),
                    np.full_like(angle, y),
                    10 - 10 * np.sin(angle),
                )
            )
            prism(ring, np.array([0, 4, 0]), BLACK)
    brick(-21, -22, 20, 202, 44, 8, BLACK)
    brick(-23, -24, 28, 206, 48, 4, YELLOW)
    for x in (-23, 180):
        for y in (-24, -2, 20):
            brick(x, y, 32, 3, 4, 13, RED)
        brick(x, -24, 45, 3, 48, 3, RED)
    # J1 side landmarks measured at the floor, stripe and roof
    for z, h, c in [
        (32, 9, BLACK),
        (41, 36, YELLOW),
        (77, 4, BLACK),
        (81, 3, YELLOW),
        (84, 4, BLACK),
        (88, 32, YELLOW),
    ]:
        brick(-1, -16, z, 160, 32, h, c)
    for x in (-2, 159):
        for z in (51, 98):
            brick(x, -8, z, 1, 16, 8, RED)
    for y in (-18, 16):
        for x in (17, 97):
            brick(x, y, 100, 42, 2, 3, BLACK)
            for u in (x, x + 38):
                brick(u, y, 99, 4, 2, 5, RED)
        for x in (54, 82):
            brick(x, y, 43, 24, 2, 32, YELLOW)
            brick(x + 3, y - 0.5, 49, 17, 3, 20, SILVER)
        brick(115, y, 54, 34, 2, 8, BLACK)
    for x in (15, 127):
        brick(x, -8, 120, 16, 16, 2, BLACK)
    brick(55, -16, 120, 48, 32, 5, BLACK)
    brick(63, -12, 125, 32, 24, 5, YELLOW)
    brick(75, -4, 130, 8, 8, 12, BLACK)
    return faces
