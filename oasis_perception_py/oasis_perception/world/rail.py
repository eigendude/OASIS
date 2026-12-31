################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""First-order propagation along the periodic OASIS contact curve in SI."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from oasis_perception.spatial import skew

from .factors import Estimate
from .factors import propagate
from .optics import project


def difference(a: Estimate, b: Estimate) -> Estimate:
    i: np.ndarray = np.eye(a.size)
    return propagate(a.mean - b.mean, (a, i), (b, -i))


def _unit(v: Estimate) -> Estimate:
    length: float = float(np.linalg.norm(v.mean))
    if not length:
        raise ValueError("Undefined direction")
    u: np.ndarray = v.mean / length
    return propagate(u, (v, (np.eye(3) - np.outer(u, u)) / length))


def _cross(a: Estimate, b: Estimate) -> Estimate:
    return propagate(np.cross(a.mean, b.mean), (a, -skew(b.mean)), (b, skew(a.mean)))


def along(origin: Estimate, chord: Estimate, bank: Estimate) -> Estimate:
    """Body X along chord, bank about X. Return fixed-axis pose errors."""
    x: Estimate = _unit(chord)
    left: Estimate = _unit(_cross(Estimate(np.array([0.0, 0.0, 1.0])), x))
    up: Estimate = _cross(x, left)
    c: float = float(np.cos(bank.mean[0]))
    s: float = float(np.sin(bank.mean[0]))
    y: Estimate = propagate(
        c * left.mean + s * up.mean,
        (left, c * np.eye(3)),
        (up, s * np.eye(3)),
        (bank, (c * up.mean - s * left.mean)[:, None]),
    )
    axes: list[Estimate] = [x, y, _cross(x, y)]
    pose: np.ndarray = np.eye(4)
    pose[:3, :3] = np.column_stack([a.mean for a in axes])
    pose[:3, 3] = origin.mean
    # sum e_i cross d(e_i) = 2 d(theta) for an orthonormal triad
    return propagate(
        pose,
        (origin, np.eye(6)[:, :3]),
        *((a, np.eye(6)[:, 3:] @ skew(a.mean) / 2) for a in axes),
    )


@dataclass
class Track:
    """Fixed nominal chainages, running centres, XY slopes and bank in rad.

    Last row repeats the first with identical evidence. Distances are
    coordinates, not a claim about the as-built length.
    """

    distances: np.ndarray
    contacts: list[Estimate]
    slopes: list[Estimate]
    banks: list[Estimate]

    def __post_init__(self) -> None:
        if (
            len(self.distances) < 3
            or self.distances[0] != 0
            or not np.all(np.diff(self.distances) > 0)
            or not np.isfinite(self.distances).all()
        ):
            raise ValueError("Invalid chainage")
        for rows, size in [(self.contacts, 3), (self.slopes, 2), (self.banks, 1)]:
            if (
                len(rows) != len(self.distances)
                or any(v.mean.shape != (size,) for v in rows)
                or rows[0].record() != rows[-1].record()
            ):
                raise ValueError("Expected a closed survey with shared seam")

    def grade(self, piece: int) -> Estimate:
        """Outgoing running rise per nominal arc length, a dimensionless ratio."""
        if not 0 <= piece < len(self.distances) - 1:
            raise IndexError(piece)
        start, end = self.contacts[piece : piece + 2]
        dz: Estimate = difference(end.select([2]), start.select([2]))
        length: float = float(self.distances[piece + 1] - self.distances[piece])
        return propagate(dz.mean / length, (dz, np.array([[1.0 / length]])))

    def at(self, s: Estimate) -> tuple[Estimate, Estimate]:
        """Periodic cubic Hermite plan and linear grade and bank."""
        d: float = float(s.mean[0] % self.distances[-1])
        i: int = int(np.searchsorted(self.distances, d, side="right")) - 1
        h: float = float(self.distances[i + 1] - self.distances[i])
        t: float = (d - self.distances[i]) / h
        a, b = self.contacts[i : i + 2]
        p, q = self.slopes[i : i + 2]
        u, v = self.banks[i : i + 2]
        w: float = t * t * (3 - 2 * t)
        j: np.ndarray = np.diag([w, w, t])
        k: np.ndarray = h * t * (1 - t) * np.eye(3)[:, :2]
        slope: np.ndarray = (b.mean - a.mean) / h
        slope[:2] = (
            6 * t * (1 - t) * slope[:2]
            + (1 - t) * (1 - 3 * t) * p.mean
            + t * (3 * t - 2) * q.mean
        )
        point: Estimate = propagate(
            a.mean + j @ (b.mean - a.mean) + k @ ((1 - t) * p.mean - t * q.mean),
            (a, np.eye(3) - j),
            (b, j),
            (p, (1 - t) * k),
            (q, -t * k),
            (s, slope[:, None]),
        )
        bank: Estimate = propagate(
            (1 - t) * u.mean + t * v.mean,
            (u, np.array([[1 - t]])),
            (v, np.array([[t]])),
            (s, ((v.mean - u.mean) / h)[:, None]),
        )
        return point, bank

    def body(self, s: Estimate, wheelbase: Estimate) -> Estimate:
        """Match Scene::Pose's three chord evaluations, retaining both axles."""
        rear, bank = self.at(s)
        span: Estimate = wheelbase
        if wheelbase.mean[0] <= 0:
            raise ValueError("Expected positive wheelbase")
        one: np.ndarray = np.ones((1, 1))
        for _ in range(3):
            front: Estimate = propagate(s.mean + span.mean, (s, one), (span, one))
            chord: Estimate = difference(self.at(front)[0], rear)
            length: float = float(np.linalg.norm(chord.mean))
            if not length:
                raise ValueError("Zero chord")
            new: np.ndarray = span.mean * wheelbase.mean / length
            span = propagate(
                new,
                (span, one * wheelbase.mean / length),
                (wheelbase, one * span.mean / length),
                (chord, -new * chord.mean[None, :] / length**2),
            )
        return along(rear, chord, bank)

    def constrain(
        self,
        s_m: float,
        wheelbase: Estimate,
        feature: Estimate,
        camera: Estimate,
        lens: Estimate,
        pixel: Estimate,
    ) -> Estimate:
        """One linearized pixel-to-chainage correction at a unique local fit."""
        key: str = "__chainage_derivative__"
        if any(
            key in value.factors
            for value in [
                wheelbase,
                feature,
                camera,
                lens,
                pixel,
                *self.contacts,
                *self.slopes,
                *self.banks,
            ]
        ):
            raise ValueError("Reserved derivative name")
        s: Estimate = Estimate(np.array([s_m]), {key: np.ones((1, 1))})
        image: Estimate = project(camera, self.body(s, wheelbase).apply(feature), lens)
        j: np.ndarray = image.factors.pop(key)
        if not np.any(j):
            raise ValueError("Unobservable chainage")
        gain: np.ndarray = j.T / (j.T @ j)
        error: Estimate = difference(pixel, image)
        return propagate(s.mean + gain @ error.mean, (error, gain))


def speed(a: Estimate, b: Estimate, dt: Estimate) -> Estimate:
    """Unwrapped positions and elapsed seconds from integer clock differences."""
    t: float = float(dt.mean[0])
    if t <= 0:
        raise ValueError("Time order")
    v: np.ndarray = (b.mean - a.mean) / t
    j: np.ndarray = np.eye(a.size) / t
    return propagate(v, (a, -j), (b, j), (dt, -v[:, None] / t))


def crossing(a: Estimate, b: Estimate, dt: Estimate, target: Estimate) -> Estimate:
    """Linearly bracketed crossing in seconds relative to first exposure."""
    v: Estimate = speed(a, b, dt)
    if not v.mean[0] or (a.mean[0] - target.mean[0]) * (b.mean[0] - target.mean[0]) > 0:
        raise ValueError("Unbracketed crossing")
    offset: Estimate = difference(target, a)
    t: np.ndarray = offset.mean / v.mean
    return propagate(t, (offset, np.eye(1) / v.mean), (v, -t[:, None] / v.mean))


def stop(s: Estimate, v: Estimate, delay: Estimate, deceleration: Estimate) -> Estimate:
    """Conditional constant-deceleration endpoint, no protective authority."""
    u, t, a = (float(x.mean[0]) for x in (v, delay, deceleration))
    if t < 0 or a <= 0:
        raise ValueError("Invalid delay or deceleration")
    d: float = u * abs(u) / (2 * a)
    return propagate(
        s.mean + u * t + d,
        (s, np.eye(1)),
        (v, np.array([[t + abs(u) / a]])),
        (delay, np.array([[u]])),
        (deceleration, np.array([[-d / a]])),
    )
