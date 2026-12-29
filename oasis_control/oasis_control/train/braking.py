# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline terminal predictions from a signed electrical withdrawal ensemble."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal


@dataclass(frozen=True)
class Withdrawal:
    """One joint draw at the transition, after accounting for execution delay.

    Carry the incoming signed acceleration, last signed rail level,
    powered seconds and previous sign for history-conditioned comparisons.
    They act through the supplied state and resistance parameters. The
    simple law assumes no additional memory after this transition.
    """

    position_m: float
    velocity_m_s: float
    acceleration_m_s2: float
    voltage_v: float
    duration_s: float
    previous_sign: int
    rolling_m_s2: float
    damping_s_inv: float
    mode: Literal["brake", "open", "gap"] = "brake"

    def stop(self) -> tuple[float, float]:
        """Signed travel in m and time to first zero in s on a level tangent.

        Solve dv/dt = -sign(v) c - k v. Damping is the effective total
        for this mode, including electrical braking only for D5 zero.
        A pickup gap with unknown subsequent drive has no terminal law.
        """
        speed: float = abs(self.velocity_m_s)
        c: float = self.rolling_m_s2
        k: float = self.damping_s_inv
        if (
            self.mode not in ("brake", "open")
            or type(self.previous_sign) is not int
            or self.previous_sign not in (-1, 0, 1)
            or not all(
                map(
                    math.isfinite,
                    (
                        self.position_m,
                        speed,
                        self.acceleration_m_s2,
                        self.voltage_v,
                        self.duration_s,
                        c,
                        k,
                    ),
                )
            )
            or c <= 0
            or k < 0
            or self.duration_s <= 0
            or self.voltage_v == 0
            or self.velocity_m_s * self.voltage_v < 0
        ):
            raise ValueError("Unsupported withdrawal or unresolved pickup")
        u: float = speed / c
        ratio: float = k * u
        # Avoid cancellation of nearly equal speeds in the zero-drag limit.
        if ratio < 1e-4:
            time_s: float = u * (1 - ratio * (0.5 - ratio * (1 / 3 - ratio / 4)))
            distance_m: float = (
                speed * u * (0.5 - ratio * (1 / 3 - ratio * (0.25 - ratio / 5)))
            )
        else:
            time_s = math.log1p(ratio) / k
            distance_m = (speed - c * time_s) / k
        if not (0 <= time_s < math.inf and 0 <= distance_m < math.inf):
            raise ValueError("Unresolved stopping prediction")
        return math.copysign(distance_m, self.velocity_m_s), time_s


@dataclass(frozen=True)
class Terminal:
    """Paired, equal-weight draws. A model envelope gives no motion authority."""

    travel_m: tuple[float, ...]
    duration_s: tuple[float, ...]
    rest_m: tuple[float, ...]
    supported: tuple[bool, ...]


def predict(
    draws: tuple[Withdrawal, ...], span_m: tuple[float, float], max_speed_m_s: float
) -> Terminal:
    """Retain out-of-domain draws and mark them, without survivor filtering.

    Use one topology, direction and fitted consist per comparison. Supply
    the applicable rear-coordinate interval after whole-vehicle clearance
    and observation limits, and the model's upper speed. Each row uses
    its own correlated total resistance and damping.
    """
    lo, hi = span_m
    if (
        not draws
        or not -math.inf < lo < hi < math.inf
        or not 0 < max_speed_m_s < math.inf
    ):
        raise ValueError("Invalid terminal support")
    ds: list[float] = []
    times: list[float] = []
    rest: list[float] = []
    inside: list[bool] = []
    row: Withdrawal
    for row in draws:
        if row.mode != draws[0].mode or (row.voltage_v < 0) != (draws[0].voltage_v < 0):
            raise ValueError("Mixed electrical mode or direction")
        travel, seconds = row.stop()
        end: float = row.position_m + travel
        if not math.isfinite(end):
            raise ValueError("Nonfinite rest position")
        ds.append(travel)
        times.append(seconds)
        rest.append(end)
        inside.append(
            lo <= row.position_m <= hi
            and lo <= end <= hi
            and abs(row.velocity_m_s) <= max_speed_m_s
        )
    return Terminal(tuple(ds), tuple(times), tuple(rest), tuple(inside))
