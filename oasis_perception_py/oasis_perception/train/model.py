################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exterior of the yellow motor car in the surveyed Boxcar frame, in mm."""

from __future__ import annotations

from math import cos
from math import pi
from math import sin

from .coordinates import PLATE_MM
from .mesh import Color as Color
from .mesh import Face as Face
from .mesh import Mesh
from .mesh import Point


# OpenCV BGR. Darker yellow is the recessed plastic behind moulded details.
YELLOW: Color = (22, 194, 251)
GOLD: Color = (14, 142, 202)
RED: Color = (42, 35, 205)
GREEN: Color = (62, 146, 19)
BLACK: Color = (34, 30, 27)
IRON: Color = (62, 55, 49)
SILVER: Color = (192, 187, 179)
GREY: Color = (152, 132, 119)
WHITE: Color = (211, 228, 232)

# The 20 x 4 stud body begins 1 mm behind the surveyed rear contact.
WHEELS_MM: tuple[int, ...] = (0, 48, 124, 148)
PITCH: float = 8.0
PLATE: float = PLATE_MM
REAR: float = -1.0
CENTER: float = REAR + 10 * PITCH
FRONT: float = REAR + 20 * PITCH
# Place the 5-plate sill under the observed lower wall at Z = 43.2 mm
DECK: float = 43.2 - 5 * PLATE
ROOF: float = DECK + 30 * PLATE


def _stud(m: Mesh, x: float, y: float, z: float, color: Color) -> None:
    m.tube((x, y, z), (x, y, z + 1.8), 2.4, color, sides=16)


def _course(
    m: Mesh, level: int, height: int, lengths: tuple[int, ...], color: Color
) -> None:
    """Lay one course in studs, counting plates up from the deck."""
    z: float = DECK + (level + height / 2) * PLATE
    x: float = REAR
    # Narrow joints expose a darker core without openings through the car
    m.box(
        (CENTER, 0, z),
        (159.6, 31.6, height * PLATE),
        GOLD if color == YELLOW else BLACK,
    )
    for length in lengths:
        span: float = PITCH * length
        m.box((x + span / 2, 0, z), (span - 0.12, 32, height * PLATE - 0.10), color)
        x += span


def _shell(m: Mesh) -> None:
    # Each repeating stripe has one black plate below and two above
    _course(m, 0, 1, (2, 2, 12, 4), YELLOW)
    for level in (1, 15):
        _course(m, level, 1, (10, 10), BLACK)
        _course(m, level + 1, 1, (2, 10, 4, 2, 2), YELLOW)
        _course(m, level + 2, 2, (10, 10), BLACK)

    _course(m, 5, 3, (2, 4, 1, 4, 4, 2, 2, 1), YELLOW)
    for level in (8, 11):
        _course(m, level, 3, (1, 2, 2, 2, 4, 4, 4, 1), YELLOW)
    _course(m, 14, 1, (6, 1, 12, 1), YELLOW)
    _course(m, 19, 1, (1, 6, 4, 4, 4, 1), YELLOW)
    _course(m, 20, 3, (1, 2, 3, 4, 4, 3, 3), YELLOW)
    _course(m, 23, 3, (2, 6, 4, 6, 2), YELLOW)
    _course(m, 26, 3, (8, 1, 2, 1, 6, 2), YELLOW)
    _course(m, 29, 1, (6, 8, 6), YELLOW)
    # The last stud of the lower storey is a black end column
    m.box((155, 0, 59.2), (8.1, 32.1, 32), BLACK)
    # Raised central band and vertical brick joints on the emblem end
    m.box((FRONT + 0.5, 0, 58), (1.2, 32, 5.6), IRON)
    for z in (50.0, 66.0):
        for y in (-8, 8):
            m.box((FRONT + 0.12, y, z), (0.16, 0.18, 10), IRON)
    for z in (96, 115.2):
        for y in (-8, 8):
            m.box((FRONT, y, z), (0.18, 0.15, 9.5), GOLD)
    m.box((REAR, 0, 96), (0.18, 0.15, 9.5), GOLD)


def _emblem(m: Mesh, side: int) -> None:
    """Black railway arrows with an open circular hub on each yellow wall."""
    # Side badges are 9 mm across. The large end badge spans 3.4 studs.
    scale: float = 1.0 if side else 3.0
    axis: int = 1 if side else 0

    def point(u: float, v: float, offset: float = 0.12) -> tuple[float, float, float]:
        if side:
            return (CENTER + u, side * (16 + offset), 115.2 + v)
        return (FRONT + offset, u * scale, 105.6 + v * scale)

    m.tube(point(0, 0, 0.03), point(0, 0, 0.2), 1.62 * scale, BLACK, 0.96 * scale, 24)
    m.tube(point(0, 0, 0.03), point(0, 0, 0.2), 0.32 * scale, BLACK)
    for sign in (-1, 1):
        m.beam(
            point(1.4 * sign, 0), point(4.2 * sign, 0), 0.7 * scale, 0.15, BLACK, axis
        )
        for tip in (-1, 1):
            m.beam(
                point(2.8 * sign, tip * 1.4),
                point(4.4 * sign, 0),
                0.72 * scale,
                0.15,
                BLACK,
                axis,
            )


def _cabinet(m: Mesh, x: float, s: int) -> None:
    # Two recessed leaves in each four-stud frame, with paired latch handles
    z: float = 57.6
    m.box((x, s * 16.2, z), (31.8, 0.5, 28.6), GOLD)
    for k in (-1, 1):
        m.box((x, s * 17, z + k * 13.35), (31.8, 2, 1.9), YELLOW)
        m.box((x + k * 15.15, s * 17, z), (1.5, 2, 25), YELLOW)
        u: float = x + k * 7.1
        m.box((u, s * 16.55, z + 0.4), (13.8, 0.5, 23.6), YELLOW)
        for v in (-1, 1):
            m.box((u, s * 17.1, z + 0.4 + v * 11.3), (13.8, 0.7, 1), YELLOW)
            m.box((u + v * 6.4, s * 17.1, z + 0.4), (1, 0.7, 22), YELLOW)
        m.tube((x + k * 13, s * 17.4, 45.1), (x + k * 13, s * 17.4, 70), 1.0, YELLOW)
        latch: float = x + k * 2.5
        m.tube((latch, s * 16.7, 61), (latch, s * 18.6, 61), 0.97, IRON)
        m.box((latch, s * 18.7, 58.4), (1.8, 1.7, 5.5), YELLOW)


def _vents(m: Mesh, s: int) -> None:
    # The checker pattern reverses on the other side of the same four studs
    for x in (15, 31):
        for z in (57.6, 67.2):
            m.box((x, s * 16.1, z), (15.9, 0.3, 9.5), GOLD)
            left: bool = x == (15 if s < 0 else 31)
            vertical: bool = left == (z > 60)
            for i in range(10 if vertical else 6):
                if vertical:
                    u: float = x + (i - 4.5) * 1.6
                    ends: tuple[Point, Point] = (u, s * 16.2, z - 4.7), (
                        u,
                        s * 16.2,
                        z + 4.7,
                    )
                else:
                    v: float = z + (i - 2.5) * 1.6
                    ends = (x - 7.9, s * 16.2, v), (x + 7.9, s * 16.2, v)
                m.tube(*ends, 0.73, YELLOW, sides=8)


def _louvres(m: Mesh) -> None:
    # Four hinged yellow covers on the instrument side alone
    for x in (31, 63, 95, 127):
        m.box((x, -17, 100.8), (31.8, 2, 19), GOLD)
        for k in (-1, 1):
            m.box((x + k * 15.2, -18, 100.8), (1.4, 3.2, 19), YELLOW)
            m.box((x, -18, 101.8 + k * 7.8), (31.8, 3.2, 1.4), YELLOW)
        for i in range(4):
            m.box((x, -18.6, 97.1 + i * 3.1), (27.6, 1.8, 1.9), YELLOW)
        for u in (-12, -4, 4, 12):
            m.tube((x + u - 3.2, -18.4, 92.7), (x + u + 3.2, -18.4, 92.7), 1.3, YELLOW)


def _handles(m: Mesh) -> None:
    for x in (39, 119):
        m.tube((x - 24, 19.2, 102), (x + 24, 19.2, 102), 1.6, GREY)
        for k in (-1, 1):
            u: float = x + k * 20
            m.box((u, 17.3, 102), (4, 3, 4), YELLOW)
            m.tube((u - 3.2, 19.2, 102), (u + 3.2, 19.2, 102), 2.5, YELLOW)
            m.tube((u - 1.6, 19.2, 102), (u + 1.6, 19.2, 102), 3.2, YELLOW)
        d: int = 1 if x < CENTER else -1
        m.tube((x + d * 13.6, 19.2, 102), (x + d * 16.8, 19.2, 102), 2.2, GREY)


def _grille(m: Mesh, x: float, y: float, z: float, end: bool) -> None:
    """Slotted 1 x 2 tile on a vertical wall."""
    color: Color = RED if end else BLACK
    for dz in (-3.3, 0, 3.3):
        size: Point = (2, 15.9, 1.45) if end else (15.9, 2, 1.45)
        m.box((x, y, z + dz), size, color)
    for k in (-7.3, 0, 7.3):
        if end:
            m.box((x + 0.4, y + k, z), (1.2, 1.2, 7.9), color)
        else:
            m.box((x + k, y - 0.4, z), (1.2, 1.2, 7.9), color)


def _instruments(m: Mesh) -> None:
    # Red and green square lenses flank a printed two-stud meter
    for x, color in ((123, RED), (147, GREEN)):
        m.box((x, -17.2, 57.6), (7.9, 2.5, 8), color)
        m.tube((x, -18.4, 57.6), (x, -18.9, 57.6), 2.45, color)
    m.box((135, -17.25, 57.6), (15.9, 2.5, 8), WHITE)
    for i, lamp in enumerate((BLACK, GREEN, RED, GREEN, RED, YELLOW)):
        u: float = 128.6 + i * 2.5
        m.tube((u, -18.5, 60.3), (u, -18.7, 60.3), 0.86, BLACK)
        m.tube((u, -18.7, 60.3), (u, -18.8, 60.3), 0.51, lamp)
    # Face of the semicircular gauge and its needle
    for i in range(12):
        a: float = i * pi / 12
        b: float = (i + 1) * pi / 12
        m.beam(
            (134.5 + 4 * cos(a), -18.65, 54 + 4 * sin(a)),
            (134.5 + 4 * cos(b), -18.65, 54 + 4 * sin(b)),
            0.52,
            0.2,
            BLACK,
        )
    m.beam((134.5, -18.65, 54), (134, -18.65, 57.8), 0.35, 0.2, BLACK)
    m.box((134.5, -18.65, 54), (8.3, 0.2, 0.5), BLACK)
    for tick in (128.5, 141):
        m.box((tick, -18.65, 55.9), (1.1, 0.2, 3.8), BLACK)


def _roof(m: Mesh) -> None:
    # Leave the 2 x 2 grille studs visible through the slots
    for i in range(20):
        for y in (-12, -4, 4, 12):
            x: float = REAR + (i + 0.5) * PITCH
            if x not in (59, 99):
                _stud(m, x, y, ROOF, YELLOW)
    for x in (23, 135):
        for k in (-1, 1):
            for u in (-3.3, 0, 3.3):
                m.box((x + 4 * k + u, 0, ROOF + 2), (1.4, 15.9, 2.4), BLACK)
            for v in (-7.35, 7.35):
                m.box((x + 4 * k, v, ROOF + 1.1), (7.9, 1.2, 2.2), BLACK)

    # Four parallel black pipes carry a raised 4 x 4 plate
    for y in (-12, -4, 4, 12):
        for x, sign in ((59, 1), (99, -1)):
            m.tube((x, y, ROOF), (x, y, ROOF + PLATE), 3.1, BLACK)
            # Quarter bend from each socket to the horizontal run
            for i in range(4):
                a: float = i * pi / 8
                b: float = (i + 1) * pi / 8
                m.tube(
                    (x + sign * 4 * (1 - cos(a)), y, ROOF + PLATE + 4 * sin(a)),
                    (x + sign * 4 * (1 - cos(b)), y, ROOF + PLATE + 4 * sin(b)),
                    1.6,
                    BLACK,
                )
        m.tube((63, y, ROOF + 7.2), (95, y, ROOF + 7.2), 1.6, BLACK)
        for x in (67, 75, 83, 91):
            m.tube((x, y, ROOF + 5.6), (x, y, ROOF + 8.8), 2.45, BLACK)
            if abs(y) == 12 or abs(x - CENTER) == 12:
                _stud(m, x, y, ROOF + 12, YELLOW)
    m.box((CENTER, 0, ROOF + 10.4), (32, 32, PLATE), YELLOW)
    m.tube((CENTER, 0, ROOF + 12), (CENTER, 0, ROOF + 15.2), 8, BLACK, sides=32)
    m.box((CENTER, 0, ROOF + 16.8), (8, 3.2, 3.2), BLACK)
    for x in (CENTER - 3.4, CENTER + 3.4):
        m.box((x, 0, ROOF + 19.7), (1.2, 3.2, 2.6), BLACK)
    m.tube((CENTER, -1.6, ROOF + 21), (CENTER, 1.6, ROOF + 21), 4, BLACK, 2.75, 24)


def _platforms(m: Mesh) -> None:
    # Black 6 x 24 train base with one exposed row along each side
    m.box((CENTER, 0, DECK - 1.6), (192, 48, PLATE), BLACK)
    m.box((CENTER, 0, DECK - 5.6), (184, 40, 4.8), BLACK)
    for s in (-1, 1):
        for i in range(22):
            x: float = REAR + PITCH * (i - 0.5)
            if x < 55 or x > 119:
                _stud(m, x, s * 20, DECK, BLACK)
        # Two low lattice fences below the doors, three crosses per panel
        for x in (71, 103):
            m.box((x, s * 20, DECK + 1.6), (31.8, 8, PLATE), YELLOW)
            m.box((x, s * 22.9, DECK + 8.7), (31.8, 2.2, 1.8), YELLOW)
            for k in (-1, 1):
                m.box((x + k * 15, s * 22.9, DECK + 5.5), (1.7, 2.2, 5.4), YELLOW)
            for u in (-8, 0, 8):
                m.beam(
                    (x + u - 3.4, s * 22.9, DECK + 3),
                    (x + u + 3.4, s * 22.9, DECK + 7.8),
                    0.86,
                    1.5,
                    YELLOW,
                )
                m.beam(
                    (x + u - 3.4, s * 22.9, DECK + 7.8),
                    (x + u + 3.4, s * 22.9, DECK + 3),
                    0.86,
                    1.5,
                    YELLOW,
                )

        # End railings have clipped corners and four uprights
        foot: float = CENTER + s * 92
        fence: float = foot + s * 5.6
        m.box((foot + s * 1.6, 0, DECK + 1.6), (11.2, 48, PLATE), YELLOW)
        for y in (-20, -12, -4, 4, 12, 20):
            _stud(m, foot, y, DECK + PLATE, YELLOW)
        m.box((fence, 0, DECK + 18.5), (3.2, 32, 1.8), YELLOW)
        for k in (-1, 1):
            m.box((fence, k * 23.2, DECK + 6), (3.2, 1.6, 12), YELLOW)
            m.box((fence, k * 7.5, DECK + 9), (3.2, 1.6, 18), YELLOW)
            m.beam(
                (fence, k * 23.2, DECK + 11.6),
                (fence, k * 15.6, DECK + 18.5),
                1.8,
                3.2,
                YELLOW,
                axis=0,
            )


def _running_gear(m: Mesh) -> None:
    # Long motor block under the red end, short sprung bogie at the logo end.
    # Only the rear wheel contact is surveyed. Spacings follow the side views.
    m.box((24, 0, 14.6), (79, 35, 13), BLACK)
    m.box((136, 0, 15), (48, 35, 12), BLACK)
    for x in WHEELS_MM:
        m.tube((x, -20, 10), (x, 20, 10), 2, IRON)
        for s in (-1, 1):
            m.tube((x, s * 16.6, 10), (x, s * 18, 10), 11.6, IRON, sides=28)
            m.tube((x, s * 18, 10), (x, s * 22, 10), 10, SILVER, sides=28)
            m.tube((x, s * 22, 10), (x, s * 22.6, 10), 8.4, BLACK, sides=28)
            if x < CENTER:
                m.tube((x, s * 22.6, 10), (x, s * 23, 10), 6.7, IRON, sides=24)
            else:
                m.box((x, s * 23, 15), (19, 2.6, 8), BLACK)
                for k in (-1, 1):
                    m.beam(
                        (x, s * 23, 7.8), (x + k * 10, s * 23, 13.4), 3.5, 2.8, BLACK
                    )
                    u: float = x + k * 4.6
                    m.tube((u, s * 24, 10), (u, s * 24, 15), 1.35, BLACK)
                    for z in (10.6, 11.9, 13.2, 14.5):
                        m.tube(
                            (u, s * 24, z), (u, s * 24, z + 0.55), 1.7, IRON, sides=8
                        )
            m.tube((x, s * 22.6, 10), (x, s * 24.8, 10), 2.6, BLACK)
    for s in (-1, 1):
        end: float = CENTER + s * 96
        m.box((end - s * 2, 0, 13), (6, 43, 11), BLACK)
        for y in (-19, 19):
            m.tube((end, y, 13), (end + s * 7, y, 13), 3.1, BLACK)
            m.tube((end + s * 7, y, 13), (end + s * 9, y, 13), 5.3, BLACK, sides=20)
        m.box((end + s * 6, 0, 12.5), (12, 12, 7), BLACK)
        m.tube((end + s * 8, 0, 12.5), (end + s * 16, 0, 12.5), 6.5, BLACK, sides=24)
        m.tube((end + s * 13, 0, 12.5), (end + s * 17, 0, 12.5), 5.3, SILVER, sides=24)


def boxcar() -> list[Face]:
    """Return outward-wound faces relative to the rear axle ground projection.

    +X points toward J2 (railway emblem), +Y toward Station (grab bars)
    and +Z up. The track pose uses a separate surveyed 160 mm chord.
    """
    m: Mesh = Mesh()
    _shell(m)
    _roof(m)
    _platforms(m)
    _running_gear(m)
    _emblem(m, 0)
    _handles(m)
    _louvres(m)
    _instruments(m)
    for z in (57.6, 105.6):
        _grille(m, REAR - 1, 0, z, True)
    for x in (127, 143):
        _grille(m, x, 17, 57.6, False)
    for s in (-1, 1):
        _emblem(m, s)
        _vents(m, s)
        for x in (71, 103):
            _cabinet(m, x, s)
        for z in (51, 65):
            m.box((155, s * 17, z), (2.6, 3.5, 2.6), BLACK)
            m.tube((155, s * 19, z - 5), (155, s * 19, z + 5), 1.4, BLACK)
    return m.faces
