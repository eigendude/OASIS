################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Rigid forward consists, common rails and externally timed applied inputs."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Motor
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.longitudinal import Vehicle
from oasis_control.train.rail_load import Road
from oasis_control.train.rail_load import Section
from oasis_control.train.registry import Row
from oasis_control.train.registry import resolve


@dataclass(frozen=True)
class Drive:
    """One physical motor. Offset in m from the reference, sign ±1.

    Wheel speed factor maps shared speed to rim speed. Conductance in
    A/V and open-circuit back EMF in V per m/s model a non-regenerative
    load. Passive axle drag in N s/m persists even when disconnected.
    """

    identity: str
    motor: Motor
    offset: float
    sign: int
    speed_factor: float
    conductance: float
    emf: float
    drag: float
    reflected: float
    connected: bool
    gaps: tuple[tuple[float, float], ...]

    def __post_init__(self) -> None:
        """Reject unsupported wiring and negative magnitudes."""
        if (
            not math.isfinite(self.offset)
            or self.sign not in (-1, 1)
            or not 0 < self.speed_factor < math.inf
            or any(
                not 0 <= a < math.inf
                for a in (self.conductance, self.emf, self.drag, self.reflected)
            )
            or any(not 0 <= a < b < math.inf for a, b in self.gaps)
        ):
            raise ValueError("invalid drive")


@dataclass(frozen=True)
class Body:
    """Per-vehicle axle-weighted road, rear offset in m and loaded body."""

    identity: str
    offset: float
    road: Road
    vehicle: Vehicle


@dataclass(frozen=True)
class Balance:
    """Input voltage V, local volts, amperes, motor forces and road load N."""

    rail_v: float
    local_v: tuple[float, ...]
    current_a: tuple[float, ...]
    traction_n: tuple[float, ...]
    resistance_n: float


@dataclass(frozen=True)
class Consist(Plant):
    """One speed, independent axle loads and drive sites.

    Bodies own all translating mass and payload. Reflected inertia in kg
    enters the denominator once. Supply resistance in ohms couples loads.
    Drops are fractions keyed by half-open track intervals in m.
    """

    bodies: tuple[Body, ...] = ()
    drives: tuple[Drive, ...] = ()
    ohm: float = 0.0
    drops: tuple[tuple[float, float, float], ...] = ()

    def __post_init__(self) -> None:
        """Permit passive stock and require a common winding."""
        if (
            not self.bodies
            or not 0 <= self.ohm < math.inf
            or any(c.road.length_m != self.road.length_m for c in self.bodies)
            or any(
                not 0 <= a < b <= self.road.length_m or not 0 <= f <= 1
                for a, b, f in self.drops
            )
        ):
            raise ValueError("incompatible track or supply")
        if self.drives:
            super().__post_init__()
        elif not all(
            0 < x < math.inf
            for x in (self.full_v, self.gravity, self.step_s, self.gain_scale)
        ):
            raise ValueError("invalid passive consist")

    def breakdown(self, x: State, u: Input) -> Balance:
        """Solve a common resistive supply with local pickup and voltage loss."""
        loss: float = self.car.rolling + x.v * (self.car.linear + x.v * self.car.drag)
        for body in self.bodies:
            r: Section = body.road.at(x.s + body.offset)
            loss += (
                body.vehicle.mass * self.gravity * r.slope
                + body.vehicle.curve * r.curvature
                + r.seam_n
            )
        loss += sum(d.drag * x.v for d in self.drives)
        return self.rail(x.s, x.v, u, loss)

    def rail(self, s: float, speed: float, u: Input, loss: float = 0.0) -> Balance:
        """Solve in the applied polarity frame, retaining physical offsets.

        s is fixed-orientation rear chainage in m. Signed speed in m/s can
        oppose the input. The caller supplies any resistance in N separately.
        """
        factors: list[float] = []
        speeds: list[float] = []
        for d in self.drives:
            pos: float = (s + d.offset) % self.road.length_m
            contact: bool = (
                d.connected and bool(u.pwm) and not any(a <= pos < b for a, b in d.gaps)
            )
            ratio: float = math.prod(f for a, b, f in self.drops if a <= pos < b)
            factors.append(ratio * u.pickup * d.motor.pickup if contact else 0.0)
            speeds.append(speed * d.speed_factor * d.sign)

        def loads(v: float) -> tuple[float, ...]:
            return tuple(
                d.conductance * f * max(0.0, v - d.emf * w)
                for d, f, w in zip(self.drives, factors, speeds)
            )

        voltage: float = self.full_v * u.pwm / 255 if u.volts is None else u.volts
        if self.ohm and u.volts is None and u.pwm:
            # Monotone bus equation. 32 halvings leave < 1 part in 2^32
            lo: float = 0.0
            hi: float = voltage
            for _ in range(32):
                mid: float = (lo + hi) / 2
                if mid + self.ohm * sum(loads(mid)) > voltage:
                    hi = mid
                else:
                    lo = mid
            voltage = (lo + hi) / 2
        local: tuple[float, ...] = tuple(voltage * f for f in factors)
        force: tuple[float, ...] = tuple(
            d.sign
            * d.speed_factor
            * f
            * (d.motor.gain_n_v * voltage * self.gain_scale - d.motor.damping_ns_m * w)
            for d, f, w in zip(self.drives, factors, speeds)
        )
        return Balance(voltage, local, loads(voltage), force, loss)

    def acceleration(self, x: State, u: Input) -> float:
        """Shared forward acceleration in m/s² with a static hold threshold."""
        result: Balance = self.breakdown(x, u)
        force: float = sum(result.traction_n) - result.resistance_n
        if not x.v and force <= self.car.static_extra:
            return 0.0
        return force / (self.car.mass + self.car.reflected)


def assemble(document: Row, roads: dict[str, Road], step_s: float = 0.01) -> Plant:
    """Resolve one axle-weighted Road per vehicle design, keyed by component ID.

    Use an indivisible normalized effective profile when supplied. Otherwise
    require independent SI parameters and a common rail model.
    """
    parts: dict[str, Row] = resolve(document)
    config: dict[str, Row] = {p["kind"]: p["data"] for p in parts.values()}
    units: list[Row] = config["consist"]["units"]
    ref: Row = next(c for c in units if c["id"] == config["consist"]["tracked"])
    road: Road = roads[ref["vehicle"]]
    if "effective" in config:
        from oasis_control.train.velocity.model import Profile

        return Profile.parse(config["effective"]["profile"]).plant(road, step_s)
    drives: list[Drive] = []
    cars: list[Body] = []
    for unit in units:
        offset: float = unit["rear_offset_m"]
        spec: Row = parts[unit["vehicle"]]["data"]
        body: Vehicle = Vehicle(
            spec["mass_kg"] + unit["payload_kg"],
            spec["reflected_kg"],
            spec["rolling_n"],
            spec["breakaway_n"],
            spec["linear_ns_m"],
            spec["quadratic_ns2_m2"],
            spec["curve_nm"],
        )
        cars.append(Body(unit["id"], offset, roads[unit["vehicle"]], body))
        for mount in unit["mounts"]:
            key: str = mount["motor"]
            m: Row = parts[key]["data"]
            if not m.get("parameters"):
                raise ValueError("unidentified physical motor")
            p: Row = m["parameters"]
            motor: Motor = Motor(p["gain_n_v"], p["powered_ns_m"], p["pickup"])
            drives.append(
                Drive(
                    key,
                    motor,
                    offset + mount["offset_m"],
                    mount["orientation"],
                    mount.get("speed_factor", 1.0),
                    p["conductance_a_v"],
                    p["emf_vs_m"],
                    p["passive_ns_m"],
                    p["reflected_kg"],
                    mount["connected"],
                    tuple((a, b) for a, b in mount.get("gaps_m", [])),
                )
            )
    total: Vehicle = Vehicle(
        sum(c.vehicle.mass for c in cars),
        sum(c.vehicle.reflected for c in cars) + sum(d.reflected for d in drives),
        sum(c.vehicle.rolling for c in cars),
        sum(c.vehicle.static_extra for c in cars),
        sum(c.vehicle.linear for c in cars),
        sum(c.vehicle.drag for c in cars),
        sum(c.vehicle.curve for c in cars),
    )
    bus: Row = config["electrical"]
    return Consist(
        tuple(d.motor for d in drives),
        total,
        road,
        bus["supply_v"] - bus["driver_drop_v"],
        step_s,
        bodies=tuple(cars),
        drives=tuple(drives),
        ohm=bus["source_ohm"],
        drops=tuple((a, b, f) for a, b, f in bus.get("rail_fractions", [])),
    )
