################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Crossing evidence from a bracket of measured Station rear positions."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from oasis_control.train.observations import NOISE_MM


# Validated interpolation horizon, in seconds
SPAN: float = 1.0
# Round the 53.3 mm/s² equivalent residual on the fit set up to 80.
# This is a curvature allowance, not a physical acceleration guarantee
CURVATURE: float = 80.0


@dataclass(frozen=True)
class Plane:
    """Fixed registration of the measurement plane.

    Position and last usable entry coordinate are mm right of print
    center. Curvature is the empirical interpolation allowance in mm/s².
    """

    position: float = 0
    entry: float = float("inf")
    curvature: float = CURVATURE

    def __post_init__(self) -> None:
        """Require space for a resolved approach before the plane."""
        if not (
            isfinite(self.position)
            and self.entry > self.position + NOISE_MM
            and isfinite(self.curvature)
            and self.curvature > 0
        ):
            raise ValueError("Invalid measurement plane")


def uncertainty(seconds: float, travel: float, curvature: float) -> float:
    """Empirical timestamp radius in seconds for a resolved rear bracket."""
    if not 0 < seconds <= SPAN or not isfinite(travel) or travel <= 0:
        return float("inf")
    # Linear interpolation of a curve with bounded second derivative has
    # peak deviation A dt² / 8. Convert the total mm allowance at secant speed
    return (NOISE_MM + curvature * seconds**2 / 8) * seconds / travel


@dataclass(frozen=True)
class Crossing:
    """Interpolated exposure time and empirical timing allowance in seconds."""

    stamp: float
    radius: float
    # Source exposure seconds and rear offsets from the plane in mm
    before: tuple[float, float]
    after: tuple[float, float]


def crossing(
    before: tuple[float, float],
    after: tuple[float, float],
    curvature: float = CURVATURE,
    *,
    reverse: bool = False,
) -> Crossing | None:
    """Interpolate a directional crossing between two direct, signed fixes.

    Supply source seconds on one clock and offsets in mm from the same
    plane. A partial feature without a rear fix cannot form a bracket.
    """
    u, y = before
    t, x = after
    if not all(map(isfinite, (u, y, t, x, curvature))) or curvature <= 0:
        return None
    if reverse:
        x, y = -x, -y
    if y <= NOISE_MM or x >= -NOISE_MM or not 0 < t - u <= SPAN:
        return None
    radius: float = uncertainty(t - u, y - x, curvature)
    return Crossing(u + (t - u) * y / (y - x), radius, before, after)
