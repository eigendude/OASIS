################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Deterministic forward speed recommendations. No dispatch or parking."""

from __future__ import annotations

import math
from bisect import bisect_left
from collections.abc import Callable
from dataclasses import dataclass

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.prediction import Plan
from oasis_control.train.velocity.observer import Forecast
from oasis_control.train.velocity.observer import Unsupported
from oasis_control.train.velocity.response import Response
from oasis_control.train.velocity.response import linearize


Reference = Callable[[float, float], float]
Scale = Callable[[float, float, float, float], float]
MODES: tuple[str, ...] = ("fixed", "lookup", "pi", "force", "mpc", "robust")


@dataclass(frozen=True)
class Policy:
    """Positive counts, minimum seconds per move, calibrated speed knots.

    kp and ki convert m/s and accumulated metres to PWM counts. Penalty
    is squared speed error per squared count change. Risk is a multiplier
    on conditional scenario scales, not a probability of safe operation.
    """

    actions: tuple[int, ...]
    dwell: float
    speeds: tuple[float, ...]
    counts: tuple[int, ...]
    fixed: int
    kp: float
    ki: float
    penalty: float
    risk: float

    def __post_init__(self) -> None:
        """Check action ordering, gains and speed calibration."""
        if not (
            1 < len(self.actions) <= 255
            and tuple(sorted(set(self.actions))) == self.actions
            and all(type(u) is int and 0 < u <= 255 for u in self.actions)
            and self.fixed in self.actions
            and 0 < self.dwell < math.inf
            and all(
                0 <= x < math.inf for x in (self.kp, self.ki, self.penalty, self.risk)
            )
        ):
            raise ValueError("invalid controller limits")
        if not (
            2 <= len(self.speeds) == len(self.counts) <= 255
            and all(0 < x < math.inf for x in self.speeds)
            and tuple(sorted(set(self.speeds))) == self.speeds
            and tuple(sorted(self.counts)) == self.counts
            and all(u in self.actions for u in self.counts)
        ):
            raise ValueError("invalid calibration")

    def lookup(self, speed: float) -> float:
        """Interpolate inside the empirical table. Clamp outside support."""
        i: int = bisect_left(self.speeds, speed)
        if i == 0 or i == len(self.speeds):
            return float(self.counts[0 if i == 0 else -1])
        w: float = (speed - self.speeds[i - 1]) / (self.speeds[i] - self.speeds[i - 1])
        return self.counts[i - 1] + w * (self.counts[i] - self.counts[i - 1])

    def nearest(self, value: float) -> int:
        i: int = bisect_left(self.actions, value)
        if i == len(self.actions) or (
            i and 2 * value <= self.actions[i] + self.actions[i - 1]
        ):
            return self.actions[i - 1]
        return self.actions[i]


@dataclass(frozen=True)
class Advice:
    """Integer PWM, equivalent count contributions and predicted speeds."""

    pwm: int
    feedforward: float
    feedback: float
    integral: float
    horizon: tuple[float, ...]
    extrapolated: bool


def speed(reference: Reference, t: float, s: float) -> float:
    value: float = reference(t, s)
    if not 0 < value < math.inf:
        raise Unsupported("requires positive speed")
    return value


class Controller:
    """Call at eligible changes with an independently confirmed current input."""

    def __init__(
        self, mode: str, plant: Plant, policy: Policy, scale: Scale | None = None
    ) -> None:
        if mode not in MODES or (mode == "robust" and scale is None):
            raise ValueError("unknown strategy or missing uncertainty")
        self.mode: str = mode
        self.plant: Plant = plant
        self.policy: Policy = policy
        self.scale: Scale | None = scale
        self.integral: float = 0
        self.last: int | None = None
        self.generation: int | None = None

    def reset(self) -> None:
        self.integral = 0
        self.last = None
        self.generation = None

    def update(
        self, f: Forecast, current: int, reference: Reference, *, origin_ns: int = 0
    ) -> Advice:
        """Reference takes elapsed seconds and unwrapped rear metres.

        The caller enforces change dwell, confirmation and all independent
        limits. A skipped decision never accrues unlimited integral action.
        """
        p: Policy = self.policy
        if current not in p.actions or (
            self.last is not None and f.application <= self.last
        ):
            raise Unsupported("unknown count or nonmonotonic decision")
        x: State = f.state
        if not self.plant.motors:
            raise Unsupported("passive assembly")
        if type(self.plant) is not Plant and self.plant.acceleration(
            x, Input(p.actions[-1])
        ) <= self.plant.acceleration(x, Input(p.actions[0])):
            raise Unsupported("no local forward authority")
        t: float = (f.application - origin_ns) * 1e-9
        v: float = speed(reference, t, x.s)
        err: float = v - x.v
        base: float = p.lookup(v)
        request: float = base
        horizon: tuple[float, ...] = ()
        integral: float = self.integral if f.fix.generation == self.generation else 0
        if self.mode == "fixed":
            request = base = float(p.fixed)
        elif self.mode in ("pi", "force"):
            if self.mode == "force":
                # Existing forward inverse at mid-visit, with no stop goal
                plan: Plan = Plan(
                    lambda _: v,
                    p.actions,
                    p.dwell,
                    max(v, x.v) / p.dwell,
                    max(v, x.v) / p.dwell,
                    0,
                    p.dwell,
                )
                base = plan.feedforward(self.plant, x)
            request = base + p.kp * err + integral
        elif self.mode in ("mpc", "robust"):
            request, base, horizon = self._moves(f, current, t, reference, integral)
        pwm: int = p.nearest(request)
        if self.mode not in ("fixed", "lookup"):
            dt: float = (
                0
                if self.last is None
                else min(p.dwell, (f.application - self.last) * 1e-9)
            )
            # Freeze outward integration at saturation and on provisional
            # estimates. Bound stored compensation by available control span.
            limit: int = p.actions[-1] - p.actions[0]
            if not f.fix.provisional and not (
                (pwm == p.actions[0] and err < 0) or (pwm == p.actions[-1] and err > 0)
            ):
                integral = max(-limit, min(limit, integral + p.ki * err * dt))
        self.last = f.application
        self.generation = f.fix.generation
        self.integral = integral
        return Advice(
            pwm,
            base,
            pwm - base,
            integral,
            horizon,
            not p.speeds[0] <= v <= p.speeds[-1],
        )

    def _moves(
        self, f: Forecast, current: int, t: float, reference: Reference, bias: float
    ) -> tuple[int, float, tuple[float, ...]]:
        """Two-move receding horizon with an affine speed rollout.

        Freeze load on a reference path. At each substep solve linear
        damping exactly, linearizing quadratic drag at the entry speed.
        Each row is residual + first*u + second*w with a coherent radius.
        Enumerate the first count. Continue with a quantized conditional
        least-squares second move, scoring both uncertainty extremes.
        """
        p: Policy = self.policy
        plant: Plant = self.plant
        x: State = f.state
        c = plant.car
        mass: float = c.mass + c.reflected
        gain: float = (
            sum(m.pickup * m.gain_n_v for m in plant.motors)
            * plant.gain_scale
            * plant.full_v
            / (255 * mass)
        )
        if gain <= 0:
            raise Unsupported("no powered authority")
        damping: float = (
            c.linear
            + 2 * c.drag * x.v
            + sum(m.pickup * m.damping_ns_m for m in plant.motors)
        ) / mass
        # Four cells per visit resolve entry, mid-visit and exit loads
        cells: int = 4
        h: float = p.dwell / cells
        decay: float = math.exp(-damping * h)
        area: float = -math.expm1(-damping * h) / damping if damping else h
        robust: bool = self.mode == "robust"
        radius: float = math.sqrt(f.covariance[2]) if robust else 0
        intercept: float = x.v
        first_decay: float = decay
        first: float = 0
        second: float = 0
        s: float = x.s
        path_v: float = x.v
        rows: list[tuple[float, float, float, float, float]] = []
        for i in range(2 * cells):
            mid: float = s + h * path_v / 2
            r = plant.road.at(mid)
            load: float = (
                c.rolling
                + c.curve * r.curvature
                + r.seam_n
                + c.mass * plant.gravity * r.slope
                - c.drag * x.v * x.v
            ) / mass
            if type(plant) is not Plant:
                # Resolve all body positions, pickup, mounts and bus sag
                local: Response = linearize(
                    plant, State(mid, path_v), p.actions[0], p.actions[-1]
                )
                load, gain, damping = local.load, local.gain, local.damping
                decay = math.exp(-damping * h)
                area = -math.expm1(-damping * h) / damping if damping else h
            if i == 0:
                first_decay = decay
            s += path_v * h
            goal: float = speed(reference, t + (i + 1) * h, s)
            # Preview around a smoothed path to avoid a position jump on steps
            path_v = decay * path_v + (1 - decay) * goal
            intercept = decay * intercept - area * (load + gain * bias)
            first = decay * first + (area * gain if i < cells else 0)
            second = decay * second + (area * gain if i >= cells else 0)
            if robust and self.scale is not None:
                volts: float = plant.full_v * p.lookup(goal) / 255
                scale: float = self.scale(volts, path_v, r.slope, r.curvature)
                # Add the worst nearby change in axle load for a shared shift
                offset: float = f.fix.shared_m + math.sqrt(f.covariance[0])
                shift: float = 0
                for delta in (-offset, offset):
                    if type(plant) is not Plant:
                        control: Input = Input(p.nearest(p.lookup(goal)))
                        shift = max(
                            shift,
                            abs(
                                plant.acceleration(State(mid + delta, path_v), control)
                                - plant.acceleration(State(mid, path_v), control)
                            ),
                        )
                        continue
                    edge = plant.road.at(s - h * path_v / 2 + delta)
                    shift = max(
                        shift,
                        abs(
                            c.curve * (edge.curvature - r.curvature)
                            + c.mass * plant.gravity * (edge.slope - r.slope)
                            + edge.seam_n
                            - r.seam_n
                        )
                        / mass,
                    )
                radius = decay * radius + area * (scale + shift)
            rows.append((intercept - goal, first, second, p.risk * radius, goal))
        a: float = p.penalty + sum(b * b for _, _, b, _, _ in rows)
        b0: float = -sum(e * b for e, _, b, _, _ in rows)
        b1: float = p.penalty - sum(a1 * b for _, a1, b, _, _ in rows)
        best: float = math.inf
        u: int = current
        w: int = current
        for candidate in p.actions:
            tail: int = p.nearest((b0 + b1 * candidate) / a)
            cost: float = p.penalty * (
                (candidate - current) ** 2 + (tail - candidate) ** 2
            )
            signed: float = 0
            for e, one, two, unc, _ in rows:
                residual: float = e + one * candidate + two * tail
                cost += residual * residual
                signed += residual * unc
            # max ||e ± radius||², dropping the constant radius norm
            cost += 2 * abs(signed)
            if cost < best:
                u, w, best = candidate, tail, cost
        # Equilibrium count from the first cell, before error or bias trim
        e0, a0, _, _, goal0 = rows[0]
        if a0 <= 0:
            raise Unsupported("no powered preview")
        base: float = (first_decay * (x.v - goal0) - e0) / a0 - bias
        return (
            u,
            base,
            tuple(e + one * u + two * w + goal for e, one, two, _, goal in rows),
        )
