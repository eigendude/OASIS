# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0


"""Stateless longitudinal replay for research and shadow consumers.

All clocks use integer ns on one physical timeline. Resolve uncertain
application instants once per hypothesis, before calling replay. Dispatch
latency and RC tap dynamics are outside the mechanical transition.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple


Pair = tuple[float, float]
Matrix = tuple[Pair, Pair]
History = tuple["Edge", ...]


def duty(pwm: int) -> float:
    """Signed Timer0 Fast PWM fraction. Zero and full duty are digital."""
    if type(pwm) is not int or abs(pwm) > 255:
        raise ValueError("signed PWM")
    if not pwm:
        return 0.0
    return math.copysign((abs(pwm) + 1) / 256, pwm)


@dataclass(frozen=True, slots=True)
class Model:
    """Effective drive at the reference voltage, rates and friction in SI.

    The four persistent parameters in order are net drive (m/s²), powered
    damping (1/s), dry resistance (m/s²) and brake damping (1/s). Slope
    (m/s²/V) is a fixed sensitivity. Process densities are in m²/s³.
    """

    drive: float
    power_rate: float
    dry: float
    brake_rate: float
    reference_v: float
    slope: float
    power_density: float
    brake_density: float

    def __post_init__(self) -> None:
        """Validate forcing, rates and noise densities."""
        if not all(
            0 < x < math.inf
            for x in (
                self.drive,
                self.power_rate,
                self.dry,
                self.brake_rate,
                self.reference_v,
            )
        ) or not all(
            0 <= x < math.inf
            for x in (self.slope, self.power_density, self.brake_density)
        ):
            raise ValueError("invalid coefficients")


@dataclass(frozen=True, slots=True)
class State:
    """Physical epoch, signed track position and signed velocity."""

    ns: int
    position_m: float
    velocity_m_s: float

    def __post_init__(self) -> None:
        """Require a physical timestamp and finite state."""
        if (
            type(self.ns) is not int
            or self.ns < 0
            or not math.isfinite(self.position_m)
            or not math.isfinite(self.velocity_m_s)
        ):
            raise ValueError("invalid state")


@dataclass(frozen=True, slots=True)
class Edge:
    """Absolute resolved transition. Retain this edge across partial steps.

    Use signed pre-sensor rail_v when available. Traction is the fraction
    of gross effort remaining after contact loss. A delay after pickup
    describes mechanical take-up. During either delay any residual speed
    follows the brake convention. A later edge supersedes pending delays.
    """

    ns: int
    pwm: int
    supply_v: float
    rail_v: float | None = None
    traction: float = 1.0
    pickup_ns: int = 0
    breakaway_ns: int = 0

    def __post_init__(self) -> None:
        """Check polarity, timing and effort."""
        duty(self.pwm)
        if (
            not all(
                type(x) is int and x >= 0
                for x in (self.ns, self.pickup_ns, self.breakaway_ns)
            )
            or not 0 < self.supply_v < math.inf
            or not 0 <= self.traction <= 1
        ):
            raise ValueError("invalid drive edge")
        if self.rail_v is not None and (
            not math.isfinite(self.rail_v)
            or self.rail_v * self.pwm < 0
            or (not self.pwm and self.rail_v != 0)
        ):
            raise ValueError("inconsistent signed voltage")

    def voltage(self) -> float:
        """Applied mean in volts, before either sensor pole."""
        return duty(self.pwm) * self.supply_v if self.rail_v is None else self.rail_v


class Transition(NamedTuple):
    state: State
    F: Matrix
    sensitivity: tuple[tuple[float, ...], tuple[float, ...]]
    Q: Matrix


def _active(edge: Edge, ns: int) -> bool:
    return bool(
        edge.pwm
        and edge.traction
        and ns >= edge.ns + edge.pickup_ns + edge.breakaway_ns
        and edge.voltage()
    )


def _gross(m: Model, edge: Edge) -> float:
    return edge.traction * max(
        0, m.drive + m.dry + m.slope * (abs(edge.voltage()) - m.reference_v)
    )


def regime(m: Model, state: State, edge: Edge) -> tuple[str, float]:
    """Return the conditional regime and right acceleration in m/s²."""
    if state.ns < edge.ns:
        raise ValueError("future edge")
    v = state.velocity_m_s
    if not _active(edge, state.ns):
        if v:
            return "coast", -math.copysign(m.dry, v) - m.brake_rate * v
        if not edge.pwm:
            return "rest", 0.0
        if not edge.traction or not edge.voltage():
            return "no_pickup", 0.0
        if state.ns < edge.ns + edge.pickup_ns:
            return "pickup_pending", 0.0
        return "breakaway_pending", 0.0
    gross = _gross(m, edge)
    if not v and gross <= m.dry:
        return "stuck", 0.0
    return ("opposed" if edge.pwm * v < 0 else "powered"), math.copysign(
        gross, edge.pwm
    ) - math.copysign(m.dry, v or edge.pwm) - m.power_rate * v


class _Derivative:
    """Compose conditional F, persistent sensitivities and independent Q."""

    def __init__(self) -> None:
        self.x = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.v = [1.0, 0.0, 0.0, 0.0, 0.0]
        self.xx = self.xv = self.vv = 0.0

    def crossing(self, factor: float) -> None:
        self.v = [a * factor for a in self.v]
        self.xv *= factor
        self.vv *= factor**2

    def leg(
        self,
        h: float,
        k: float,
        f: float,
        v: float,
        p: float,
        e: float,
        psi: float,
        traction: float,
        sign: float,
        live: bool,
        q: float,
    ) -> None:
        # Columns are initial velocity, net drive, power rate, dry, brake rate.
        z = k * h
        if z < 0.001:
            dp = h * h * (-0.5 + z * (1 / 3 + z * (-1 / 8 + z / 30)))
            ds = h**3 * (-1 / 6 + z * (1 / 12 + z * (-1 / 40 + z / 180)))
            xx = h**3 * (1 / 3 + z * (-1 / 4 + z * (7 / 60 - z / 24)))
        else:
            dp = (h * e - p) / k
            ds = (-dp - psi) / k
            xx = (h - 2 * p - math.expm1(-2 * z) / (2 * k)) / (k * k)
        self.x = [a + p * b for a, b in zip(self.x, self.v)]
        self.v = [e * a for a in self.v]
        self.x[1] += psi * traction
        self.v[1] += p * traction
        self.x[3] += psi * (traction - sign)
        self.v[3] += p * (traction - sign)
        i = 2 if live else 4
        self.x[i] += v * dp + f * ds
        self.v[i] += -h * e * v + f * dp
        self.xx += 2 * p * self.xv + p * p * self.vv + q * xx
        self.xv = e * (self.xv + p * self.vv) + q * p * p / 2
        self.vv = e * e * self.vv - q * math.expm1(-2 * z) / (2 * k)

    def result(self, state: State) -> Transition:
        return Transition(
            state,
            ((1.0, self.x[0]), (0.0, self.v[0])),
            (tuple(self.x[1:]), tuple(self.v[1:])),
            ((self.xx, self.xv), (self.xv, self.vv)),
        )


def _part(
    m: Model,
    x: float,
    v: float,
    h: float,
    edge: Edge,
    live: bool,
    j: _Derivative | None,
) -> Pair:
    k = m.power_rate if live else m.brake_rate
    gross = math.copysign(_gross(m, edge), edge.pwm) if live else 0.0
    while h > 0:
        if not v and abs(gross) <= m.dry:
            if j is not None:
                j.crossing(0.0)
            return x, 0.0
        sign = math.copysign(1.0, v or gross)
        f = gross - sign * m.dry
        stop = math.log1p(-k * v / f) / k if v * f < 0 else math.inf
        d = min(h, stop)
        z = k * d
        p = -math.expm1(-z) / k
        psi = (
            (d - p) / k
            if z >= 0.001
            else d * d * (0.5 + z * (-1 / 6 + z * (1 / 24 - z / 120)))
        )
        e = math.exp(-z)
        if j is not None:
            traction = math.copysign(edge.traction, gross) if gross else 0.0
            j.leg(
                d,
                k,
                f,
                v,
                p,
                e,
                psi,
                traction,
                sign,
                live,
                m.power_density if live else m.brake_density,
            )
        x += v * p + f * psi
        if h < stop:
            return x, v * e + f * p
        # Speed is continuous at the crossing. Perturbations in the
        # event time scale the outgoing velocity derivative.
        if j is not None:
            j.crossing(max(0.0, abs(gross) - m.dry) / abs(f))
        h -= stop
        v = 0.0
    return x, v


def _run(
    m: Model, initial: State, edges: History, until_ns: int, j: _Derivative | None
) -> State:
    if (
        type(until_ns) is not int
        or until_ns < initial.ns
        or not edges
        or edges[0].ns > initial.ns
    ):
        raise ValueError("missing active edge or reversed time")
    x, v, t = initial.position_m, initial.velocity_m_s, initial.ns
    for i, u in enumerate(edges):
        if i and u.ns <= edges[i - 1].ns:
            raise ValueError("edge order")
        end = min(edges[i + 1].ns, until_ns) if i + 1 < len(edges) else until_ns
        if end <= t:
            continue
        start = min(end, u.ns + u.pickup_ns + u.breakaway_ns)
        if t < start:
            x, v = _part(m, x, v, (start - t) * 1e-9, u, False, j)
            t = start
        if t < end:
            x, v = _part(m, x, v, (end - t) * 1e-9, u, _active(u, t), j)
            t = end
    return State(until_ns, x, v)


def replay(model: Model, initial: State, edges: History, until_ns: int) -> State:
    """Exact state at an arbitrary epoch, with no cached cursor."""
    return _run(model, initial, edges, until_ns, None)


def linearize(
    model: Model, initial: State, edges: History, until_ns: int
) -> Transition:
    """One-sided derivatives on the selected modal path and integrated noise.

    Propagate [position, velocity, four persistent parameters] with block
    rows [F, sensitivity] and [0, I]. Add Q only in the state block. At
    stops the velocity row resets. Mix separate timing, contact and
    switching paths outside this conditional calculation.
    """
    j = _Derivative()
    return j.result(_run(model, initial, edges, until_ns, j))
