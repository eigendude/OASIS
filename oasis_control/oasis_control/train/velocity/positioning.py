################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Unwrapped start windows and conditional reachability. No actuation."""

from __future__ import annotations

import math
from dataclasses import dataclass
from dataclasses import replace

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.velocity.observer import Forecast


@dataclass(frozen=True)
class Window:
    """One occurrence of an SI rear-contact window about a lifted target.

    For a seam crossing, supply e.g. [9.8, 10.1] on a 10 m circuit.
    The rear target, lower and upper bounds share one winding.
    """

    mode: str
    rear_m: float
    interval_m: tuple[float, float]
    tolerance_m: float
    speed_m_s: float
    tolerance_m_s: float
    settle_s: float = 0
    acceleration_m_s2: float | None = None
    accel_tolerance_m_s2: float = 0
    history_pwm: int | None = None
    history_s: float = 0

    def __post_init__(self) -> None:
        """Reject inconsistent units, modes and intervals."""
        left, right = self.interval_m
        if not (
            self.mode in ("standing", "flying", "opportunistic")
            and -math.inf < left <= self.rear_m <= right < math.inf
            and all(
                0 <= x < math.inf
                for x in (
                    self.tolerance_m,
                    self.speed_m_s,
                    self.tolerance_m_s,
                    self.settle_s,
                    self.accel_tolerance_m_s2,
                    self.history_s,
                )
            )
            and (
                self.acceleration_m_s2 is None or math.isfinite(self.acceleration_m_s2)
            )
            and (
                self.history_pwm is None
                or (type(self.history_pwm) is int and 0 <= self.history_pwm <= 255)
            )
            and (self.mode != "standing" or self.speed_m_s == 0)
            and (self.mode != "flying" or self.speed_m_s > 0)
        ):
            raise ValueError("invalid onset window")

    def bounds(self) -> tuple[float, float]:
        return max(self.rear_m - self.tolerance_m, self.interval_m[0]), min(
            self.rear_m + self.tolerance_m, self.interval_m[1]
        )

    def ahead(self, rear_m: float, length_m: float) -> Window:
        """First occurrence whose upper target bound has not passed."""
        if not (
            math.isfinite(rear_m)
            and 0 < length_m < math.inf
            and self.interval_m[1] - self.interval_m[0] < length_m
        ):
            raise ValueError("ambiguous winding")
        delta: float = math.ceil((rear_m - self.bounds()[1]) / length_m) * length_m
        a, b = self.interval_m
        return replace(
            self, rear_m=self.rear_m + delta, interval_m=(a + delta, b + delta)
        )

    def errors(
        self, x: State, acceleration: float, *, pad_m: float = 0, pad_m_s: float = 0
    ) -> tuple[str, ...]:
        """Return all failed kinematic tests with caller-selected margins."""
        lo, hi = self.bounds()
        reasons: list[str] = []
        if not (
            0 <= pad_m < math.inf
            and 0 <= pad_m_s < math.inf
            and math.isfinite(acceleration)
        ):
            raise ValueError("invalid allowance")
        if not lo + pad_m <= x.s <= hi - pad_m:
            reasons.append("position")
        if abs(x.v - self.speed_m_s) + pad_m_s > self.tolerance_m_s:
            reasons.append("velocity")
        if (
            self.acceleration_m_s2 is not None
            and abs(acceleration - self.acceleration_m_s2) > self.accel_tolerance_m_s2
        ):
            reasons.append("acceleration")
        return tuple(reasons)


@dataclass(frozen=True)
class Support:
    """Evidence for an onset check at a single decision, in SI units.

    Settled duration and history refer only to verified intervals.
    The caller separately checks equipment, geometry and optical support.
    """

    confirmed: Input
    history_s: float
    settled_s: float
    rest_verified: bool
    zero_verified: bool
    optical_valid: bool
    interrupted: bool = False

    def reasons(self, w: Window) -> tuple[str, ...]:
        failures: list[str] = []
        if self.interrupted:
            failures.append("interrupted")
        if not self.optical_valid:
            failures.append("optical support")
        if w.speed_m_s == 0:
            if not (
                self.rest_verified and self.zero_verified and self.confirmed.pwm == 0
            ):
                failures.append("unverified rest")
        elif self.confirmed.pwm == 0:
            failures.append("missing powered history")
        if w.history_pwm is not None and w.history_pwm != self.confirmed.pwm:
            failures.append("preceding count")
        if not w.history_s <= self.history_s < math.inf:
            failures.append("preceding duration")
        if not w.settle_s <= self.settled_s < math.inf:
            failures.append("settling")
        return tuple(failures)


@dataclass(frozen=True)
class Onset:
    """Kinematic screen only. A sampled interval cannot certify a bound."""

    states: tuple[State, ...]
    reasons: tuple[str, ...]


def onset(
    plant: Plant,
    window: Window,
    support: Support,
    now: Forecast,
    delay_s: tuple[float, float],
    *,
    pad_m: float = 0,
    pad_m_s: float = 0,
) -> Onset:
    """Use a decision-epoch posterior, already propagated through history.

    Check earliest, midpoint and latest prospective application while
    holding the confirmed input. No transport is added to known edges.
    """
    lo, hi = delay_s
    if not (0 <= lo <= hi <= 1 and now.delay_s == 0):
        raise ValueError("expected decision epoch and future delay bracket")
    failures: list[str] = list(support.reasons(window))
    if failures:
        return Onset((), tuple(failures))
    states: list[State] = []
    for dt in (lo, (lo + hi) / 2, hi):
        y: State = plant.advance(now.state, support.confirmed, dt)
        states.append(y)
        failures.extend(
            window.errors(
                y,
                plant.acceleration(y, support.confirmed),
                pad_m=pad_m,
                pad_m_s=pad_m_s,
            )
        )
    return Onset(tuple(states), tuple(dict.fromkeys(failures)))


def allocate_damping(plant: Plant, share: float) -> Plant:
    """Stress a single effective drive, conserving full-pickup powered loss.

    Only use on a normalized powered-only fit. The split is a hypothesis.
    """
    if not (
        type(plant) is Plant
        and len(plant.motors) == 1
        and plant.motors[0].pickup == 1
        and plant.car.linear == 0
        and 0 <= share <= 1
    ):
        raise ValueError("requires a single unsplit effective drive")
    m = plant.motors[0]
    passive: float = share * m.damping_ns_m
    return replace(
        plant,
        motors=(replace(m, damping_ns_m=m.damping_ns_m - passive),),
        car=replace(plant.car, linear=passive),
    )
