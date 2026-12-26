################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Immutable powered dynamics with joint conditional uncertainty."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from oasis_control.train.longitudinal import Motor
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.rail_load import Road


KEYS: tuple[str, ...] = (
    "traction_m_s2_V",
    "powered_s_inv",
    "rolling_m_s2",
    "linear_s_inv",
    "bend_m2_s2",
    "drag_m_inv",
    "gravity_ratio",
)


@dataclass(frozen=True)
class Profile:
    """Effective SI coefficients per kg of inertia, with ordered square root.

    A single normalized motor represents the identified consist. Controllers
    also accept directly constructed multi-motor plants. No off prediction
    follows from a powered-only fit.
    """

    revision: str
    motor: str
    consist: str
    powered_only: bool
    full_v: float
    mean: tuple[float, ...]
    factors: tuple[tuple[float, ...], ...]

    @classmethod
    def parse(cls, row: dict[str, Any]) -> Profile:
        """Validate the version, damping convention and joint covariance."""
        if (
            row["schema"] != "oasis.offline.longitudinal/1"
            or row["effective_mass_normalization_kg"] != 1
        ):
            raise ValueError("unsupported profile")
        if (
            not all(
                isinstance(row[k], str) and row[k]
                for k in ("motor", "consist", "revision")
            )
            or type(row["powered_only"]) is not bool
        ):
            raise ValueError("missing identity or damping convention")
        order: list[str] = row["covariance_order"]
        n: int = len(order)
        cov: np.ndarray = np.asarray(row["conditional_covariance"], dtype=float)
        if (
            not n
            or n != len(set(order))
            or not set(order) <= set(KEYS)
            or cov.shape != (n, n)
            or not np.isfinite(cov).all()
            or not np.allclose(cov, cov.T, rtol=1e-9, atol=1e-14)
        ):
            raise ValueError("invalid covariance or ordering")
        eigen: np.ndarray
        axes: np.ndarray
        eigen, axes = np.linalg.eigh(cov)
        if min(eigen) < -1e-12:
            raise ValueError("indefinite covariance")
        # Map independent unit normals to shifts in canonical parameter order
        root: np.ndarray = np.zeros((len(KEYS), n))
        root[[KEYS.index(k) for k in order]] = axes * np.sqrt(np.maximum(eigen, 0))
        mean: tuple[float, ...] = tuple(float(row["parameters"][k]) for k in KEYS)
        voltage: float = float(row["full_v"])
        if not (
            0 < voltage < math.inf
            and all(0 <= x < math.inf for x in mean)
            and mean[0] > 0
            and 0 < mean[-1] <= 1
        ):
            raise ValueError("nonphysical effective parameters")
        if row["powered_only"] and (mean[3] or "linear_s_inv" in order):
            raise ValueError("passive damping unidentified")
        return cls(
            row["revision"],
            row["motor"],
            row["consist"],
            row["powered_only"],
            voltage,
            mean,
            tuple(tuple(map(float, r)) for r in root.T),
        )

    def plant(
        self, road: Road, step_s: float, draw: tuple[float, ...] | None = None
    ) -> Plant:
        """Take one correlated draw for the whole episode. Reject invalid draws."""
        values: list[float] = list(self.mean)
        if draw is not None:
            if len(draw) != len(self.factors):
                raise ValueError("incorrect draw dimension")
            for z, column in zip(draw, self.factors):
                for i, delta in enumerate(column):
                    values[i] += z * delta
        gain, emf, rolling, linear, bend, drag, ratio = values
        return Plant(
            (Motor(gain, emf),),
            Vehicle(ratio, 1 - ratio, rolling, 0, linear, drag, bend),
            road,
            self.full_v,
            step_s,
        )

    def acceleration_sd(
        self, volts: float, v: float, slope: float, curvature: float
    ) -> float:
        """One conditional acceleration scale in m/s² at fixed state and input."""
        # Gradient of the powered force law per unit effective mass
        return math.sqrt(
            sum(
                (
                    a * volts
                    - (b + d) * v
                    - c
                    - e * curvature
                    - f * v * v
                    - g * 9.80665 * slope
                )
                ** 2
                for a, b, c, d, e, f, g in self.factors
            )
        )
