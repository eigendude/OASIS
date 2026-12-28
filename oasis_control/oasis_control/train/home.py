# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Signed T0 return routes and stopping predictions. No I/O or authority."""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass

from oasis_control.measurement.support import Row
from oasis_control.train import departure
from oasis_control.train import feasibility as geo
from oasis_control.train import jog
from oasis_control.train import regulation
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.experiment import LEASE
from oasis_control.train.track import JOINTS
from oasis_control.train.track import PIECES


POLICY: Row = PROFILE["policy"]
# The parking objective is the centre of the accepted stripe interval.
# Keep it independent of the similarly numbered crossing plane.
TARGET: float = sum(POLICY["park_mm"]) / 2000
HALF: float = TARGET - POLICY["park_mm"][0] / 1000
LENGTH: float = regulation.CIRCUIT
DIRECTIONS: tuple[str, str] = ("forward", "reverse")
NS: int = 10**9
# Surveyed changes in running surface, metres. All other pieces are level
RISE: dict[int, float] = {
    0: 0.0064,
    2: -0.0064,
    3: -0.0032,
    51: 0.0032,
    55: -0.0032,
    67: 0.0032,
}


def axle(stripe_m: float) -> float:
    """Legacy stripe branch only, never the independent print projection."""
    if not geo.BAND[0] <= stripe_m * 1000 <= geo.BAND[1]:
        raise ValueError("Outside calibrated Station stripe")
    return geo.INTERCEPT / 1000 - geo.SCALE * stripe_m


DEST: float = axle(TARGET)


def joint(s: float) -> int:
    return min(len(PIECES) - 1, bisect_right(JOINTS, (s % LENGTH) * 1000) - 1)


def grade(j: int) -> float:
    return RISE.get(j, 0.0) * 1000 / (JOINTS[j + 1] - JOINTS[j])


def range_of_pieces(lo: float, hi: float) -> tuple[int, ...]:
    """Closed interval on the unwrapped line, including the closing seam."""
    if hi - lo >= LENGTH:
        return tuple(range(len(PIECES)))
    start: int = joint(lo)
    count: int = (
        joint(hi)
        - start
        + (math.floor(hi / LENGTH) - math.floor(lo / LENGTH)) * len(PIECES)
    )
    return tuple((start + i) % len(PIECES) for i in range(1 + count))


@dataclass(frozen=True)
class Envelope:
    """One reviewed installation, direction and complete movement primitive.

    Revision pins measured electrical, timing, motion and geometry support.
    Pieces and visible are approved swept and direct observation corridors.
    Counts are unsigned. SI bounds include startup, handoff and coast.
    Speeds are magnitudes. Delay spans future decision to effective zero.
    Deceleration is minimum coast magnitude over the approved terrain.
    """

    revision: str
    direction: str
    pieces: tuple[int, ...]
    visible: tuple[int, ...]
    minimum_m: float
    maximum_m: float
    run_pwm: int
    dock_pwm: int
    run_m_s: float
    dock_m_s: float
    ceiling_m_s: float
    delay_s: float
    delay_bound_s: float
    coast_m_s2: float
    slowdown_m_s2: float
    acceleration_m_s2: float
    error_m: float
    registration_m: float
    observation_s: float
    budget_s: int
    correction_m: float = 0.0

    def __post_init__(self) -> None:
        """Reject incomplete, out-of-range or incoherent movement limits."""
        values: tuple[float, ...] = (
            self.minimum_m,
            self.maximum_m,
            self.run_m_s,
            self.dock_m_s,
            self.ceiling_m_s,
            self.delay_s,
            self.delay_bound_s,
            self.coast_m_s2,
            self.slowdown_m_s2,
            self.acceleration_m_s2,
            self.error_m,
            self.registration_m,
            self.observation_s,
        )
        if not (
            len(self.revision) == 64
            and set(self.revision) <= set("0123456789abcdef")
            and self.direction in DIRECTIONS
            and all(math.isfinite(x) and x > 0 for x in values)
            and self.pieces
            and self.visible
            and set(self.pieces + self.visible) <= set(range(len(PIECES)))
            and type(self.run_pwm) is type(self.dock_pwm) is int
            and 0 < self.dock_pwm < self.run_pwm < 255
            and self.dock_m_s < self.run_m_s <= self.ceiling_m_s
            and self.delay_s <= self.delay_bound_s
            and self.minimum_m <= self.maximum_m < LENGTH
            and 0 <= self.correction_m <= self.maximum_m
            and self.observation_s <= POLICY["gap_s"]
            and type(self.budget_s) is int
            and self.budget_s > 0
        ):
            raise ValueError("Invalid return envelope")

    @property
    def sign(self) -> int:
        return geo.Movement(self.direction).sign

    def braking(self, v: float, delay: float) -> float:
        """Travel to electrical zero then coast. Do not add exposure age."""
        return v * delay + v * v / (2 * self.coast_m_s2)

    def approach(self, v: float) -> float:
        """Reduce before stripe entry even if the next exposure is missed."""
        decel: float = max(0.0, v * v - self.dock_m_s**2) / (2 * self.slowdown_m_s2)
        entry: float = geo.SCALE * (
            geo.BAND[1] / 1000 - TARGET
            if self.sign > 0
            else TARGET - geo.BAND[0] / 1000
        )
        return (
            entry + decel + v * (self.delay_bound_s + self.observation_s) + self.error_m
        )


# Reviewed production entries only. No distributed stop corridor or loaded
# docking point is currently commissioned. Research files are never read.
REVIEWED: tuple[Envelope, ...] = ()


def profile(direction: str, profiles: tuple[Envelope, ...]) -> Envelope:
    matches: list[Envelope] = [e for e in profiles if e.direction == direction]
    if len(matches) != 1:
        raise ValueError(f"No unique commissioned {direction} return")
    return matches[0]


def stripe(view: Row, now: int) -> tuple[float, float]:
    """Position and conditional screen in panel metres, separate systematic."""
    x: float = jog.position(view) / 1000
    if (
        type(view.get("ns")) is not int
        or not 0 < view["ns"] <= now <= view["ns"] + POLICY["gap_s"] * NS
    ):
        raise ValueError("Stale Station stripe")
    cov: list[float] = view.get("cov") or []
    # Unresolved conditional fit retains the policy sensitivity floor.
    # The original missing covariance remains explicit on the wire.
    if not cov:
        return x, POLICY["spread_mm"] / 1000
    if not 0 <= cov[0] < math.inf:
        raise ValueError("Missing Station fit uncertainty")
    return x, max(POLICY["spread_mm"] / 1000, 3 * math.sqrt(cov[0]))


def pose(state: Row, now: int) -> Row:
    """Require a physical reference. The filtered estimate alone cannot start."""
    view: Row = state.get("view", {})
    if view.get("rear_m") is None:
        return dict(
            departure.origin(state, now, attended=True),
            source="exact color",
            stripe_m=None,
        )
    x, r = stripe(view, now)
    rear: float = axle(x)
    alt: float = geo.PRINT / 1000 - x
    fused: Row = state.get("fused", {})
    if regulation.supported(fused, now) and (
        abs(math.remainder(fused["position_m"] - rear, LENGTH)) > departure.AGREEMENT
        or abs(fused["velocity_mps"]) > 0.06
    ):
        raise ValueError("Conflicting Station and T0 rest")
    return {
        "source": "Station",
        "rear_m": rear,
        "stripe_m": x,
        "projection_m": alt,
        "allowance_m": geo.SCALE * r + abs(alt - rear),
        "stripe_radius_m": r,
        "systematic_m": None,
        "exposure_ns": view["ns"],
        "covariance": view.get("cov"),
        "joint": joint(rear),
    }


def candidate(
    pose: Row, direction: str, e: Envelope | None, *, correction: bool = False
) -> Row:
    move: geo.Movement = geo.Movement(direction)
    start: float = pose["rear_m"]
    radius: float = pose["allowance_m"]
    if not math.isfinite(start) or not 0 <= radius < LENGTH:
        raise ValueError("Invalid rear position or allowance")
    distance: float = (move.sign * (DEST - start)) % LENGTH
    end: float = start + move.sign * distance
    # Cover both local constructions at the target and the whole accepted
    # interval. Reserve watchdog travel even if withdrawal is requested now.
    terminal: float = abs(geo.PRINT / 1000 - TARGET - DEST) + HALF * geo.SCALE
    reserve: float = terminal
    if e:
        reserve += (
            e.braking(e.ceiling_m_s, max(LEASE + 0.003, e.delay_bound_s)) + e.error_m
        )
    lo, hi = move.footprint(start * 1000, 1000 * (distance + reserve), 1000 * radius)
    pieces: tuple[int, ...] = range_of_pieces(lo / 1000, hi / 1000)
    rear_pieces: tuple[int, ...] = range_of_pieces(
        min(start, end) - radius - reserve, max(start, end) + radius + reserve
    )
    reasons: list[str] = []
    if set(pieces).intersection(range(50, 56)):
        reasons.append("J50–55 intersects vehicle or stopping sweep")
    if distance > LENGTH / 2 and abs(math.remainder(DEST - start, LENGTH)) <= max(
        terminal, radius
    ):
        reasons.append("No search lap")
    geometric: bool = not reasons
    result: Row = {
        "direction": direction,
        "distance_m": distance,
        "end_m": end,
        "swept_m": [lo / 1000, hi / 1000],
        "axle_origins_m": [start + a / 1000 for a in geo.AXLES],
        "pieces": pieces,
        "geometric": geometric,
        "grade_range": [
            min((grade(j) for j in pieces)),
            max((grade(j) for j in pieces)),
        ],
        "curved": sum((PIECES[j] != "S" for j in pieces)),
        "reasons": reasons,
        "primitives": [
            "zero and direction",
            "verified departure",
            "direct tracking",
            "slow approach",
            "coast",
            "stripe rest",
        ],
        "approach_m": None,
        "stop_m": None,
        "seconds": None,
        "score_s": None,
        "eligible": False,
    }
    if not e:
        # Diagnostic only. Same historical point as the 2J.11 screen.
        # The reverse proxy starts at zero, the forward one at dispatch.
        sensitivity: Row = move.station(TARGET * 1000, 59, 150)
        speed: float = sensitivity["powered_mm"] * geo.SCALE / 150
        result["historical"] = {
            "at_pwm": 59,
            "approach_m": min(distance, geo.SCALE * 0.065),
            "stop_m": sensitivity["stopping_mm"] * geo.SCALE / 1000,
            "interval": "dispatch to rest" if move.sign > 0 else "zero to rest",
            "travel_s": distance / speed,
        }
        reasons.append(
            f"{direction} loaded approach, coast and visibility corridor uncommissioned"
        )
        return result
    if e.direction != direction:
        raise ValueError("Mismatched direction")
    if not set(pieces) <= set(e.pieces):
        reasons.append("Outside commissioned swept corridor")
    if not set(rear_pieces) <= set(e.visible):
        reasons.append("Gap in commissioned optical coverage")
    local: bool = pose.get("stripe_m") is not None
    uncertainty: float = pose["stripe_radius_m"] * geo.SCALE if local else radius
    if uncertainty > e.error_m or (local and radius - uncertainty > e.registration_m):
        reasons.append("Origin or registration uncertainty")
    if distance - uncertainty < e.minimum_m or distance + uncertainty > e.maximum_m:
        reasons.append("Unsupported travel or breakaway distance")
    if correction and (not local or distance + uncertainty > e.correction_m):
        reasons.append("Unsupported correction")
    approach: float = e.approach(e.ceiling_m_s)
    stop: float = e.braking(e.dock_m_s, e.delay_bound_s)
    if stop + e.error_m + e.dock_m_s * e.observation_s >= HALF * geo.SCALE + distance:
        reasons.append("Insufficient stopping margin")
    slow: bool = correction or distance <= approach + e.minimum_m
    approach = min(distance, approach) if not slow else distance
    # Two zero qualifications, travel, and terminal rest. Risk is charged
    # in seconds of low-speed travel, never as a probability of success.
    seconds: float = (
        2
        + (distance - approach) / e.run_m_s
        + approach / e.dock_m_s
        + e.delay_s
        + e.dock_m_s / e.coast_m_s2
    )
    if seconds >= e.budget_s:
        reasons.append("Insufficient time budget")
    result.update(
        approach_m=approach,
        stop_m=stop,
        seconds=seconds,
        slow=slow,
        revision=e.revision,
        score_s=seconds
        + (uncertainty + stop) / e.dock_m_s
        + e.observation_s * result["curved"],
        eligible=not reasons,
        stop_reserve_m=reserve,
    )
    return result


def plan(
    origin: Row, profiles: tuple[Envelope, ...], *, correction: bool = False
) -> Row:
    options: list[Row] = [
        candidate(
            origin,
            d,
            next((e for e in profiles if e.direction == d), None),
            correction=correction,
        )
        for d in DIRECTIONS
    ]
    viable: list[Row] = [q for q in options if q["eligible"]]
    best: Row | None = (
        min(viable, key=lambda q: (q["score_s"], q["distance_m"])) if viable else None
    )
    return {
        "origin": origin,
        "target_m": TARGET,
        "window_mm": POLICY["park_mm"],
        "target_axle_model_m": DEST,
        "candidates": options,
        "selected": best,
        "shortest": min(options, key=lambda q: q["distance_m"])["direction"],
        "rationale": (
            "Lowest supported travel time plus stopping and observation reserve"
            if best
            else "No supported route"
        ),
    }


def predict(
    e: Envelope,
    remaining: float,
    speed: float,
    age: float,
    radius: float,
    spread: float,
    previous: float,
) -> Row:
    """State age is decision minus query (or local exposure), exactly once."""
    if not all(
        math.isfinite(x) for x in (remaining, speed, age, radius, spread, previous)
    ) or not (
        0 <= age <= e.observation_s
        and 0 <= radius <= e.error_m
        and spread >= 0
        and 0 <= speed <= e.ceiling_m_s
    ):
        raise ValueError("Outside prediction support")
    # The previous confirmed command can still contribute during a change.
    # Bound acceleration until effective zero and use the reviewed minimum
    # deceleration over the full grade and curvature corridor.
    horizon: float = age + e.delay_bound_s
    upper: float = min(
        e.ceiling_m_s, max(previous, speed + spread) + e.acceleration_m_s2 * horizon
    )
    limit: float = radius + e.braking(upper, horizon)
    nominal: float = e.braking(speed, age + e.delay_s)
    margin: float = remaining + HALF * geo.SCALE - limit
    return {
        "remaining_m": remaining,
        "stop_m": nominal,
        "upper_m": limit,
        "margin_m": margin,
        "predicted_error_m": e.sign * (remaining - nominal) / geo.SCALE,
        "age_s": age,
        "slow": remaining <= e.approach(upper) + radius + upper * age,
        "cut": remaining <= nominal + speed * POLICY["half_frame_s"]
        or margin <= upper * e.observation_s,
    }
