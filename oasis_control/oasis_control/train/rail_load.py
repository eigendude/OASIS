################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Mechanical load along nominal unwrapped rear chainage, in SI units."""

from __future__ import annotations

from bisect import bisect_right
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from oasis_control.train import station_grade as rail


@dataclass(frozen=True)
class Section:
    """Axle-weighted sine of grade, absolute curvature in 1/m and seam load in N."""

    slope: float
    curvature: float
    seam_n: float


@dataclass(frozen=True)
class Road:
    """Periodic samples starting at J0, excluding the duplicate closing seam."""

    length_m: float
    sections: tuple[Section, ...]
    # Exact starts in m for piecewise loads. Empty for legacy uniform tables
    knots: tuple[float, ...] = ()

    def __post_init__(self) -> None:
        """Validate track length, sampled loads and section geometry."""
        if not (
            self.sections
            and (
                not self.knots
                or (
                    len(self.knots) == len(self.sections)
                    and self.knots[0] == 0
                    and self.knots[-1] < self.length_m
                    and all(a < b for a, b in zip(self.knots, self.knots[1:]))
                )
            )
            and np.isfinite(self.length_m)
            and self.length_m > 0
            and all(
                abs(r.slope) <= 1
                and 0 <= r.curvature < float("inf")
                and 0 <= r.seam_n < float("inf")
                for r in self.sections
            )
        ):
            raise ValueError("invalid load table")

    def at(self, rear_m: float) -> Section:
        """Piecewise constant quadrature cells with periodic winding."""
        if self.knots:
            u: float = rear_m % self.length_m
            return self.sections[
                (
                    0
                    if u >= self.length_m - 1e-12
                    else bisect_right(self.knots, u + 1e-12) - 1
                )
            ]
        count: int = len(self.sections)
        return self.sections[
            int((rear_m % self.length_m) * count / self.length_m) % count
        ]


def four_contact(shares: tuple[float, ...] = rail.EQUAL) -> Road:
    """Exact piecewise Motor 01 gravity and bend table, including J0.

    Nominal wheel offsets follow the side view. Neither load distribution
    nor a seam force was measured. No tracking chord enters the force law.
    """
    rail.geometry(0.0, shares)
    length: float = rail.S[-1]
    knots: tuple[float, ...] = tuple(
        sorted({(s - o) % length for s in rail.S[:-1] for o in rail.CONTACTS})
    )
    rows: list[Section] = []
    for s in knots:
        slope: float = 0.0
        bend: float = 0.0
        for o, w in zip(rail.CONTACTS, shares):
            i: int = rail.piece(s + o)
            g: float = rail.grade(i)
            slope += w * g / np.hypot(1.0, g)
            bend += w * abs(rail.TURN[i]) / (rail.S[i + 1] - rail.S[i])
        rows.append(Section(float(slope), bend, 0.0))
    return Road(length, tuple(rows), knots)


def axle_load(
    along_mm: np.ndarray,
    turn_rad: np.ndarray,
    contacts_mm: Callable[[np.ndarray], np.ndarray],
    *,
    spacing_mm: float,
    chord_mm: float = 160.0,
    front_share: float = 0.5,
    seam_n: np.ndarray | None = None,
    half_width_mm: float = 0.0,
) -> Road:
    """Build from Track.along, turn and contacts. Optional triangular seam loads.

    The spline locates the forward contact only. Use registered height changes
    and nominal arc spans on each physical piece. Height is linear per span.
    Front share approximates the static weight distribution. A seam amplitude
    is its peak resistance in N, indexed once per distinct joint.
    """
    if not (
        along_mm.ndim == 1
        and len(along_mm) >= 3
        and along_mm[0] == 0
        and np.isfinite(along_mm).all()
        and np.all(np.diff(along_mm) > 0)
        and turn_rad.shape == along_mm.shape
        and np.isfinite(turn_rad).all()
        and 0 < spacing_mm <= np.min(np.diff(along_mm))
        and 0 < chord_mm < along_mm[-1] / 2
        and 0 <= front_share <= 1
    ):
        raise ValueError("invalid circuit or axle geometry")
    span: np.ndarray = np.diff(along_mm)
    length: float = float(along_mm[-1])
    rear: np.ndarray = np.linspace(
        0, length, int(np.ceil(length / spacing_mm)), endpoint=False
    )
    contact: np.ndarray = contacts_mm(rear)
    gap: np.ndarray = np.full_like(rear, chord_mm)
    # Fixed point correction for the difference between nominal arc and chord
    for _ in range(16):
        distance: np.ndarray = np.linalg.norm(contacts_mm(rear + gap) - contact, axis=1)
        if np.max(abs(distance - chord_mm)) < 1e-6:
            break
        if not np.all(distance > 0):
            raise ValueError("invalid wheel contacts")
        gap *= chord_mm / distance
    else:
        raise ValueError("axle chord did not converge")
    z: np.ndarray = contacts_mm(along_mm)[:, 2]
    rise: np.ndarray = np.diff(z)
    # mm/mm tangent to grade sine and radians/mm to radians/m
    slope: np.ndarray = rise / np.hypot(span, rise)
    curvature: np.ndarray = abs(turn_rad[:-1]) * 1000 / span
    fields: np.ndarray = np.zeros((3, len(rear)))
    for position, weight in (
        (rear, 1 - front_share),
        ((rear + gap) % length, front_share),
    ):
        index: np.ndarray = np.searchsorted(along_mm, position, side="right") - 1
        fields[0] += weight * slope[index]
        fields[1] += weight * curvature[index]
        if seam_n is not None:
            if not (
                seam_n.shape == span.shape
                and 0 < half_width_mm <= min(span) / 2
                and np.all(seam_n >= 0)
            ):
                raise ValueError("invalid joint resistance")
            for joint in (index, index + 1):
                offset: np.ndarray = abs(position - along_mm[joint])
                fields[2] += (
                    weight
                    * seam_n[joint % len(span)]
                    * np.maximum(0, 1 - offset / half_width_mm)
                )
    return Road(
        length / 1000,
        tuple(Section(float(a), float(b), float(c)) for a, b, c in fields.T),
    )
