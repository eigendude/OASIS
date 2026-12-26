################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Local linearization of a resolved shared-rail consist."""

from __future__ import annotations

from dataclasses import dataclass

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.velocity.observer import Unsupported


@dataclass(frozen=True)
class Response:
    """Acceleration = gain * count − damping * speed − load, in SI units."""

    gain: float
    damping: float
    load: float

    def gains(self, rate: float, integral_rate: float) -> tuple[float, float]:
        """Convert requested correction rates to counts per m/s and metre."""
        if self.gain <= 0 or min(rate, integral_rate) < 0:
            raise Unsupported("no forward sensitivity or negative gain")
        return rate / self.gain, integral_rate / self.gain


def linearize(plant: Plant, x: State, low: int, high: int) -> Response:
    """Approximate the complete assembly, retaining supply and axle effects.

    Take a secant across the allowed duty range and a forward speed
    difference at mid-duty. The latter uses a 1 mm/s or 0.1 percent
    perturbation, whichever is larger, to clear bus solver rounding.
    """
    if not 0 < low < high <= 255:
        raise Unsupported("empty powered span")
    a: float = plant.acceleration(x, Input(low))
    gain: float = (plant.acceleration(x, Input(high)) - a) / (high - low)
    u: Input = Input((low + high) // 2)
    step: float = max(0.001, 0.001 * x.v)
    damping: float = (
        plant.acceleration(x, u) - plant.acceleration(State(x.s, x.v + step), u)
    ) / step
    return Response(gain, damping, gain * low - a - damping * x.v)
