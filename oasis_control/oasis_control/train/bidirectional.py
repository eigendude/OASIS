################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Signed, offline motion predictions. All inputs start at their applied epoch."""

from __future__ import annotations

import hashlib
import json
import math
from collections.abc import Iterable
from dataclasses import dataclass
from typing import Literal

from oasis_control.train.consist import Consist
from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section
from oasis_control.train.registry import Row
from oasis_control.train.velocity.model import Profile


Mode = Literal["drive", "brake", "open", "gap"]
SCHEMA: str = "oasis.train.bidirectional/1"


@dataclass(frozen=True)
class State:
    """Unwrapped rear m from J0 and signed m/s, increasing forward."""

    s: float
    v: float

    def __post_init__(self) -> None:
        """Reject nonfinite states."""
        if not math.isfinite(self.s) or not math.isfinite(self.v):
            raise ValueError("invalid state")


@dataclass(frozen=True)
class Segment:
    """Actual interval in seconds, indicated signed rail V and bridge state.

    Set count only for confirmed signed PWM with unknown rail voltage.
    Gap records a dead pickup even if voltage exists upstream.
    """

    seconds: float
    volts: float
    mode: Mode
    count: int = 0

    def __post_init__(self) -> None:
        """Require one unambiguous drive source."""
        if (
            not 0 <= self.seconds < math.inf
            or not math.isfinite(self.volts)
            or type(self.count) is not int
            or abs(self.count) > 255
            or self.mode not in ("drive", "brake", "open", "gap")
            or (self.count and self.volts)
            or (self.mode == "drive" and not (self.volts or self.count))
            or (self.mode in ("open", "brake") and (self.volts or self.count))
        ):
            raise ValueError("invalid applied segment")


@dataclass(frozen=True)
class Edge:
    """Station wall ns. Last old scan, issue and first confirming scan."""

    previous_ns: int
    issue_ns: int
    applied_ns: int

    def __post_init__(self) -> None:
        """Check that confirmation supports the application interval."""
        if (
            not all(
                type(t) is int and t >= 0
                for t in (self.previous_ns, self.issue_ns, self.applied_ns)
            )
            or self.lower > self.applied_ns
        ):
            raise ValueError("invalid firmware bracket")

    @property
    def lower(self) -> int:
        """Earliest supported firmware transition in ns."""
        return max(self.issue_ns, self.previous_ns)


def duration(start: Edge, stop: Edge) -> tuple[float, float]:
    """Applied duration hull in s, cancelling a common host offset."""
    if stop.previous_ns < start.applied_ns or stop.issue_ns < start.issue_ns:
        raise ValueError("unpaired transition")
    return (
        (stop.lower - start.applied_ns) * 1e-9,
        (stop.applied_ns - start.lower) * 1e-9,
    )


@dataclass(frozen=True)
class Dynamics:
    """Extend a forward plant without changing its commissioned semantics.

    Brake damping is incremental in 1/s, independent of powered damping.
    Reverse scale changes traction only. Optional additional low-speed
    resistance in N tapers linearly to zero by transition_m_s.
    """

    plant: Plant
    brake_s_inv: float
    reverse_scale: float = 1.0
    low_n: float = 0.0
    transition_m_s: float = 1.0

    def __post_init__(self) -> None:
        """Check loss and directional hypotheses."""
        if not (
            0 <= self.brake_s_inv < math.inf
            and 0 < self.reverse_scale < math.inf
            and 0 <= self.low_n < math.inf
            and 0 < self.transition_m_s < math.inf
        ):
            raise ValueError("nonphysical hypothesis")

    def acceleration(self, x: State, u: Segment) -> float:
        """Signed m/s². Gravity stays in the surveyed frame through reversal."""
        p: Plant = self.plant
        c: Vehicle = p.car
        inertia: float = c.mass + c.reflected
        resistance: float = c.rolling + self.low_n * max(
            0.0, 1 - abs(x.v) / self.transition_m_s
        )
        drive: float = 0.0
        linear: float = c.linear + c.drag * abs(x.v)
        sign: float = math.copysign(1, u.volts or u.count)
        scale: float = self.reverse_scale if sign < 0 else 1.0
        r: Section
        if isinstance(p, Consist):
            for body in p.bodies:
                r = body.road.at(x.s + body.offset)
                drive -= body.vehicle.mass * p.gravity * r.slope
                resistance += body.vehicle.curve * r.curvature + r.seam_n
            linear += sum(d.drag for d in p.drives)
            if u.mode == "drive":
                supply: Input = Input(
                    abs(u.count) or 1, None if u.count else abs(u.volts)
                )
                balance = p.rail(x.s, sign * x.v, supply)
                drive += sign * sum(balance.traction_n)
                if scale != 1.0:
                    drive += (
                        sign
                        * (scale - 1)
                        * sum(
                            d.sign
                            * d.speed_factor
                            * d.motor.gain_n_v
                            * v
                            * p.gain_scale
                            for d, v in zip(p.drives, balance.local_v)
                        )
                    )
        else:
            r = p.road.at(x.s)
            drive -= c.mass * p.gravity * r.slope
            resistance += c.curve * r.curvature + r.seam_n
            if u.mode == "drive":
                volts: float = u.volts or u.count * p.full_v / 255
                for motor in p.motors:
                    drive += (
                        motor.pickup * motor.gain_n_v * volts * p.gain_scale * scale
                    )
                    linear += motor.pickup * motor.damping_ns_m
        if u.mode == "brake":
            linear += inertia * self.brake_s_inv
        if x.v == 0 and abs(drive) <= resistance + c.static_extra:
            return 0.0
        return (
            drive - linear * x.v - math.copysign(resistance, x.v or drive)
        ) / inertia

    def advance(self, x: State, u: Segment) -> tuple[State, float | None]:
        """Midpoint steps with a split at each zero. Return settled time in s."""
        steps: int = max(1, math.ceil(u.seconds / self.plant.step_s))
        dt: float = u.seconds / steps
        for i in range(steps):
            left: float = dt
            while left > 0:
                a: float = self.acceleration(x, u)
                if not x.v and not a:
                    return x, (i + 1) * dt - left
                # Evaluate on the incoming side of the friction discontinuity
                half: float = min(left, -x.v / a) / 2 if x.v * a < 0 else left / 2
                mid: State = State(x.s + half * (x.v + a * half / 2), x.v + a * half)
                b: float = self.acceleration(mid, u)
                if x.v * b < 0 and abs(b) * left >= abs(x.v):
                    hit: float = -x.v / b
                    x = State(x.s + x.v * hit / 2, 0.0)
                    left = max(0.0, left - hit)
                else:
                    # From rest the step cannot jump against applied force
                    if not x.v and a * b <= 0:
                        b = a
                    x = State(x.s + left * (x.v + b * left / 2), x.v + b * left)
                    left = 0.0
        return x, u.seconds if not x.v and not self.acceleration(x, u) else None


@dataclass(frozen=True)
class Result:
    """State at power removal, rest and elapsed seconds from withdrawal."""

    withdrawal: State
    rest: State | None
    stopping_s: float | None

    @property
    def residual_m(self) -> float | None:
        """Signed post-withdrawal travel, censored when still in motion."""
        return self.rest.s - self.withdrawal.s if self.rest else None


def propagate(model: Dynamics, state: State, segments: Iterable[Segment]) -> State:
    """Integrate in order from the supplied state epoch without added delays."""
    for segment in segments:
        state = model.advance(state, segment)[0]
    return state


def pulse(
    model: Dynamics,
    state: State,
    volts: float,
    duration_s: float,
    *,
    timeout_s: float = 5.0,
    off: Mode = "brake",
    count: int = 0,
) -> Result:
    """Predict a single applied pulse including an explicit withdrawal mode."""
    if off == "drive":
        raise ValueError("withdrawal required")
    end: State = propagate(model, state, [Segment(duration_s, volts, "drive", count)])
    last: State
    elapsed: float | None
    last, elapsed = model.advance(end, Segment(timeout_s, 0.0, off))
    return Result(end, last if elapsed is not None else None, elapsed)


def candidates(
    model: Dynamics,
    state: State,
    delta_m: float,
    options: Iterable[tuple[float, float]],
) -> list[tuple[float, float, Result]]:
    """Rank caller-provided voltage and time scenarios by settled position."""
    if not math.isfinite(delta_m):
        raise ValueError("invalid displacement")
    rows: list[tuple[float, float, Result]] = []
    for volts, seconds in options:
        result: Result = pulse(model, state, volts, seconds)
        if result.rest is not None:
            rows.append((volts, seconds, result))
    return sorted(
        rows,
        key=lambda r: abs(r[2].rest.s - state.s - delta_m) if r[2].rest else math.inf,
    )


def load_model(
    raw: bytes,
    sha256: str,
    road: Road,
    *,
    brake_s_inv: float,
    step_s: float = 0.005,
    draw: tuple[float, ...] | None = None,
) -> Dynamics:
    """Load hashed research bytes or an original longitudinal profile.

    One draw spans the whole episode. Brake and reverse transfer assumptions
    are outside the powered covariance. A caller supplies the matching road.
    """
    if hashlib.sha256(raw).hexdigest() != sha256:
        raise ValueError("model digest mismatch")
    row: Row = json.loads(raw)
    if not isinstance(row, dict):
        raise ValueError("expected JSON object")
    reverse: float = 1.0
    if row.get("schema") == SCHEMA:
        if row.get("commissioned") is not False or row.get("units") != "SI":
            raise ValueError("unsupported applicability")
        reverse = float(row["reverse_gain_scenario"])
        row = row["profile"]
    return Dynamics(Profile.parse(row).plant(road, step_s, draw), brake_s_inv, reverse)
