################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Forward longitudinal plant for replay and prediction. No hardware I/O."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section


@dataclass(frozen=True)
class Motor:
    """Wheel force per effective volt, powered damping and pickup fraction."""

    gain_n_v: float
    damping_ns_m: float
    pickup: float = 1.0

    def __post_init__(self) -> None:
        """Validate motor gain, damping and pickup fraction."""
        if not (
            0 < self.gain_n_v < math.inf
            and 0 <= self.damping_ns_m < math.inf
            and 0 <= self.pickup <= 1
        ):
            raise ValueError("invalid motor")


@dataclass(frozen=True)
class Vehicle:
    """Translating mass and reflected inertia in kg with nonnegative losses.

    Rolling and excess static resistance in N, linear loss in N s/m,
    quadratic loss in N s²/m² and bend coefficient in N m.
    """

    mass: float
    reflected: float
    rolling: float
    static_extra: float
    linear: float
    drag: float
    curve: float

    def __post_init__(self) -> None:
        """Require positive mass and nonnegative resistance and inertia."""
        if not (
            0 < self.mass < math.inf
            and all(
                0 <= v < math.inf
                for v in (
                    self.reflected,
                    self.rolling,
                    self.static_extra,
                    self.linear,
                    self.drag,
                    self.curve,
                )
            )
        ):
            raise ValueError("invalid vehicle")


@dataclass(frozen=True)
class Input:
    """8-bit forward count, measured mean rail V if available, contact [0,1]."""

    pwm: int
    volts: float | None = None
    pickup: float = 1.0

    def __post_init__(self) -> None:
        """Check the unsigned timer count, pickup fraction and rail voltage."""
        if not (
            type(self.pwm) is int
            and 0 <= self.pwm <= 255
            and 0 <= self.pickup <= 1
            and (self.volts is None or 0 <= self.volts < math.inf)
        ):
            raise ValueError("invalid electrical input")


OFF: Input = Input(0)


@dataclass(frozen=True)
class State:
    """Unwrapped nominal rear position in m and forward speed in m/s."""

    s: float
    v: float

    def __post_init__(self) -> None:
        """Require finite chainage and nonnegative forward speed."""
        if not (math.isfinite(self.s) and 0 <= self.v < math.inf):
            raise ValueError("invalid forward state")


@dataclass(frozen=True)
class Plant:
    """Separate motors, consist, route and environment.

    full_v is the effective mean rail voltage extrapolated to count 255.
    Gain scale allows externally characterized temperature or history effects.
    step_s bounds numerical integration, independently of observation cadence.
    """

    motors: tuple[Motor, ...]
    car: Vehicle
    road: Road
    full_v: float
    step_s: float
    gain_scale: float = 1.0
    gravity: float = 9.80665

    def __post_init__(self) -> None:
        """Check the motor set, supply scale, time step and gravity."""
        if not self.motors or not all(
            0 < x < math.inf
            for x in (self.full_v, self.gain_scale, self.step_s, self.gravity)
        ):
            raise ValueError("invalid plant")

    def acceleration(self, x: State, u: Input) -> float:
        """Forward m/s² with static hold and powered back-EMF surrogate."""
        c: Vehicle = self.car
        r: Section = self.road.at(x.s)
        loss: float = (
            c.rolling
            + c.curve * r.curvature
            + r.seam_n
            + c.mass * self.gravity * r.slope
        )
        force: float = -loss - x.v * (c.linear + c.drag * x.v)
        if u.pwm:
            voltage: float = (
                u.volts if u.volts is not None else self.full_v * u.pwm / 255
            )
            for motor in self.motors:
                force += (
                    u.pickup
                    * motor.pickup
                    * (
                        motor.gain_n_v * voltage * self.gain_scale
                        - motor.damping_ns_m * x.v
                    )
                )
        if x.v == 0 and force <= c.static_extra:
            return 0.0
        return force / (c.mass + c.reflected)

    def advance(self, x: State, u: Input, seconds: float) -> State:
        """Constant input between edges. Integrate to rest without reversing."""
        if not 0 <= seconds < math.inf:
            raise ValueError("invalid duration")
        if seconds == 0:
            return x
        n: int = math.ceil(seconds / self.step_s)
        dt: float = seconds / n
        for _ in range(n):
            a: float = self.acceleration(x, u)
            if x.v == 0 and a == 0:
                return x
            # Midpoint force and exact constant-acceleration zero crossing
            half: float = min(dt / 2, -x.v / (2 * a)) if a < 0 else dt / 2
            mid: State = State(
                x.s + half * (x.v + half * a / 2), max(0, x.v + half * a)
            )
            a = self.acceleration(mid, u)
            if x.v + a * dt <= 0 and a < 0:
                x = State(x.s - x.v * x.v / (2 * a), 0.0)
            else:
                x = State(x.s + dt * (x.v + dt * a / 2), x.v + dt * a)
        return x

    def coast(self, x: State, timeout_s: float) -> float | None:
        """Unwrapped rest position, or None when the horizon is insufficient."""
        if not 0 < timeout_s < math.inf:
            raise ValueError("invalid horizon")
        while timeout_s > 0:
            if x.v == 0 and self.acceleration(x, OFF) == 0:
                return x.s
            h: float = min(timeout_s, self.step_s)
            x = self.advance(x, OFF, h)
            timeout_s -= h
        return x.s if x.v == 0 and self.acceleration(x, OFF) == 0 else None
