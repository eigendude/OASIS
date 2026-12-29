# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Signed T0 return routes and stopping predictions. No I/O or authority."""

from __future__ import annotations

import hashlib
import json
import math
from bisect import bisect_right
from dataclasses import asdict
from dataclasses import dataclass

from oasis_control.measurement.support import Row
from oasis_control.train import departure
from oasis_control.train import feasibility as geo
from oasis_control.train import jog
from oasis_control.train import production
from oasis_control.train import regulation
from oasis_control.train.docking import Outcome
from oasis_control.train.docking import Registration
from oasis_control.train.drive_profile import PROFILE
from oasis_control.train.experiment import LEASE
from oasis_control.train.reachability import Interval
from oasis_control.train.station_grade import grade
from oasis_control.train.terminal import Comparison
from oasis_control.train.terminal import compare
from oasis_control.train.track import JOINTS
from oasis_control.train.track import PIECES


POLICY: Row = PROFILE["policy"]
# Historical diagnostic only when the new registration is unavailable
TARGET: float = sum(POLICY["park_mm"]) / 2000
DOCK: Registration | None = None


def registration() -> Registration:
    if DOCK is None:
        raise ValueError("Station return registration withheld")
    return DOCK


LENGTH: float = regulation.CIRCUIT
DIRECTIONS: tuple[str, str] = ("forward", "reverse")
NS: int = 10**9


def axle(stripe_m: float) -> float:
    """Legacy stripe branch only, never the independent print projection."""
    if not geo.BAND[0] <= stripe_m * 1000 <= geo.BAND[1]:
        raise ValueError("Outside calibrated Station stripe")
    return geo.INTERCEPT / 1000 - geo.SCALE * stripe_m


DEST: float = axle(TARGET)


def joint(s: float) -> int:
    return min(len(PIECES) - 1, bisect_right(JOINTS, (s % LENGTH) * 1000) - 1)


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
    correction_m: float
    # Approved electrical pickup pieces, paired whole-run scenarios and
    # separate review for a distributed origin and camera handoff
    pickup: tuple[int, ...]
    outcomes: tuple[Outcome, ...]
    distributed: bool
    # Distance to establish direct signed progress before a cut is needed
    proof_m: float
    # Digest of the reviewed installation, registration and timing
    installation: str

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
            and type(self.distributed) is bool
            and self.pickup
            and self.outcomes
            and all(o.valid(self.delay_bound_s, self.coast_m_s2) for o in self.outcomes)
            and 0 < self.proof_m <= self.maximum_m
            and len(self.installation) == 64
            and set(self.installation) <= set("0123456789abcdef")
            and self.pieces
            and self.visible
            and set(self.pieces + self.visible + self.pickup) <= set(range(len(PIECES)))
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
        dock: Registration = registration()
        entry: float = dock.scale * (
            dock.high - dock.target if self.sign > 0 else dock.target - dock.low
        )
        # Need three new direct exposures to cut. Reserve a full gap
        # before each, even when the first useful fix is late
        acquisition: float = 3 * self.dock_m_s * self.observation_s
        stop: float = self.braking(self.dock_m_s, self.delay_bound_s)
        handoff: float = (
            max(entry, acquisition + stop)
            + decel
            + v * (self.delay_bound_s + self.observation_s)
        )
        # Deceleration must begin before the fast command can exhaust
        # next-step stopping authority. Reserve one age, one missed
        # observation and one more tick to change the command, at ceiling.
        fast: float = self.braking(
            self.ceiling_m_s, self.delay_bound_s + 3 * self.observation_s
        )
        return max(handoff, fast) + self.error_m + dock.shared


# Reviewed production entries only. No distributed stop corridor or loaded
# docking point is currently commissioned. Research files are never read.
REVIEWED: tuple[Envelope, ...] = ()


def installation() -> str:
    pins: Row = {
        "registration": asdict(registration()),
        "equipment": PROFILE["equipment_sha256"],
        "calibration": PROFILE["calibration"],
        "assembly": production.ASSEMBLY,
        "timing": production.TIMING_REVISION,
        "track": regulation.GEOMETRY,
    }
    return hashlib.sha256(
        json.dumps(pins, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()


def profile(direction: str, profiles: tuple[Envelope, ...]) -> Envelope:
    matches: list[Envelope] = [e for e in profiles if e.direction == direction]
    if len(matches) != 1:
        raise ValueError(f"No unique commissioned {direction} return")
    if matches[0].installation != installation():
        raise ValueError("Changed Station return installation")
    return matches[0]


def stripe(view: Row, now: int) -> tuple[float, float]:
    """Position and conditional screen in panel metres, separate systematic."""
    dock: Registration = registration()
    dock.require(view)
    x: float = jog.position(view) / 1000
    dock.rear(x)
    if (
        type(view.get("ns")) is not int
        or not 0 < view["ns"] <= now <= view["ns"] + POLICY["gap_s"] * NS
    ):
        raise ValueError("Stale Station stripe")
    cov: list[float] = view.get("cov") or []
    # Unresolved conditional fit retains the policy sensitivity floor.
    # The original missing covariance remains explicit on the wire.
    radius: float = POLICY["spread_mm"] / 1000
    if cov:
        if type(cov[0]) not in (int, float) or not 0 <= cov[0] < math.inf:
            raise ValueError("Missing Station fit uncertainty")
        radius = max(radius, 3 * math.sqrt(cov[0]))
    if not Interval(dock.low, dock.high).covers(Interval(x - radius, x + radius)):
        raise ValueError("Station uncertainty leaves reviewed branch")
    return x, radius


def observation(view: Row, now: int, x: float, radius: float) -> Row:
    """Preserve the raw direct fit and distinguish poll time from exposure."""
    return {
        "view": dict(view),
        "checked_ns": now,
        "stripe_m": x,
        "stripe_radius_m": radius,
    }


def conflicting(a: Row, b: Row) -> bool:
    """Only poll time can change when reading the same exposure again."""
    return any(a[k] != b[k] for k in ("view", "stripe_m", "stripe_radius_m"))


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
    dock: Registration = registration()
    rear: float = dock.rear(x)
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
        "allowance_m": dock.scale * r + dock.shared,
        "stripe_radius_m": r,
        "systematic_m": dock.shared,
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
    dest: float = DOCK.goal if DOCK else DEST
    distance: float = (move.sign * (dest - start)) % LENGTH
    end: float = start + move.sign * distance
    # Preserve the two historical constructions for diagnostics only
    terminal: float = (
        DOCK.tolerance + DOCK.shared
        if DOCK
        else abs(geo.PRINT / 1000 - TARGET - DEST)
        + (TARGET - POLICY["park_mm"][0] / 1000) * geo.SCALE
    )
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
    if distance > LENGTH / 2 and abs(math.remainder(dest - start, LENGTH)) <= max(
        terminal, radius
    ):
        reasons.append("No search lap")
    geometric: bool = not reasons
    if not DOCK:
        reasons.append("Station return registration withheld")
        e = None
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
    dock: Registration = registration()
    if e.installation != installation():
        reasons.append("Changed Station return installation")
    if e.direction != direction:
        raise ValueError("Mismatched direction")
    if not set(pieces) <= set(e.pieces):
        reasons.append("Outside commissioned swept corridor")
    if not set(rear_pieces) <= set(e.visible):
        reasons.append("Gap in commissioned optical coverage")
    local: bool = pose.get("stripe_m") is not None
    uncertainty: float = pose["stripe_radius_m"] * dock.scale if local else radius
    if not local and not e.distributed:
        reasons.append("Distributed start or handoff uncommissioned")
    if dock.shared > e.registration_m:
        reasons.append("Unsupported Station registration")
    contacts: list[tuple[int, ...]] = [
        range_of_pieces(
            min(start, end)
            + offset / 1000
            - radius
            - (reserve if move.sign < 0 else 0),
            max(start, end)
            + offset / 1000
            + radius
            + (reserve if move.sign > 0 else 0),
        )
        for offset in geo.AXLES
    ]
    result.update(
        contact_pieces=contacts,
        missing_pickup=sorted(set().union(*contacts) - set(e.pickup)),
        missing_visibility=sorted(set(rear_pieces) - set(e.visible)),
        missing_sweep=sorted(set(pieces) - set(e.pieces)),
    )
    if result["missing_pickup"]:
        reasons.append("Gap in reviewed pickup support")
    errors: tuple[float, ...] = tuple(o.residual_m for o in e.outcomes)
    bound: float = uncertainty + dock.shared
    # Travel coordinates. Holding leaves a negative distance to the goal.
    # Each residual already includes this policy's complete terminal error.
    benefit: Comparison = compare((-distance,) * len(errors), errors, bound)
    risk: float = benefit.rms_m + bound
    result.update(
        endpoint_m=[end + move.sign * err for err in errors],
        terminal_rms_m=benefit.rms_m,
        scenario_p95_abs_m=benefit.tail_m,
        minimum_mean_square_gain_m2=benefit.gain_m2,
        correction_deadband_m=max(
            dock.tolerance + bound, risk + bound, e.minimum_m + uncertainty
        ),
        hold_lower_m=max(0.0, distance - bound),
        move_upper_rms_m=risk,
    )
    if max(map(abs, errors)) + bound > dock.tolerance:
        reasons.append("Unsupported terminal dispersion")
    if correction and (risk >= distance - bound or benefit.gain_m2 <= 0):
        reasons.append("No resolved correction benefit")
    if local and distance <= dock.tolerance + bound:
        reasons.append("Inside or straddling docking interval")
    if uncertainty > e.error_m or (local and radius - uncertainty > e.registration_m):
        reasons.append("Origin or registration uncertainty")
    if distance - uncertainty < e.minimum_m or distance + uncertainty > e.maximum_m:
        reasons.append("Unsupported travel or breakaway distance")
    if correction and (not local or distance + uncertainty > e.correction_m):
        reasons.append("Unsupported correction")
    approach: float = e.approach(e.ceiling_m_s)
    stop: float = e.braking(e.dock_m_s, e.delay_bound_s)
    if (
        stop + e.error_m + dock.shared + e.dock_m_s * e.observation_s + e.proof_m
        >= dock.tolerance + distance
    ):
        reasons.append("Insufficient stopping margin")
    if (
        not local
        and stop + 3 * e.dock_m_s * e.observation_s + e.error_m + dock.shared
        >= (
            dock.scale
            * (dock.high - dock.target if move.sign > 0 else dock.target - dock.low)
            + dock.tolerance
        )
    ):
        reasons.append("Insufficient direct handoff distance")
    slow: bool = local or distance <= approach + e.proof_m
    # Before signed motion is established, the first frame carries no
    # speed secant. A bounded initial move must still leave room to cut
    # from that observation, even at the full command ceiling.
    first_cut: float = e.braking(e.ceiling_m_s, e.delay_bound_s + 2 * e.observation_s)
    if local and first_cut + bound + e.proof_m >= distance + dock.tolerance:
        reasons.append("Insufficient travel to verify departure before cutoff")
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
        + (risk + stop) / e.dock_m_s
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
            profile(d, profiles) if any(e.direction == d for e in profiles) else None,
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
        "target_m": DOCK.target if DOCK else None,
        "window_mm": DOCK.window_mm if DOCK else None,
        "target_axle_model_m": DOCK.goal if DOCK else None,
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
        and 0 <= previous <= e.ceiling_m_s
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
    dock: Registration = registration()
    limit: float = radius + dock.shared + e.braking(upper, horizon)
    # Compare zero now with waiting one more observation using the same
    # paired outcomes. Residuals describe terminal policy dispersion, not
    # an extra delay to add to a confirmed actuator edge.
    stops: tuple[float, ...] = tuple(o.stopping(speed, age) for o in e.outcomes)
    nominal: float = sum(stops) / len(stops)
    cut_errors: tuple[float, ...] = tuple(z - remaining for z in stops)
    wait_errors: tuple[float, ...] = tuple(
        x + speed * e.observation_s for x in cut_errors
    )
    decision: Comparison = compare(wait_errors, cut_errors, radius + dock.shared)
    cut_loss: float = decision.rms_m
    # Delay only when its benefit survives one common absolute error.
    # Lost support and the existing physical limits still take precedence.
    wait: Comparison = compare(cut_errors, wait_errors, radius + dock.shared)
    wait_loss: float = wait.rms_m
    margin: float = remaining + dock.tolerance - limit
    # The next opportunity can be later and faster, including during
    # deceleration. A nominal loss preference cannot override this screen.
    next_h: float = horizon + e.observation_s
    next_speed: float = min(
        e.ceiling_m_s, upper + e.acceleration_m_s2 * e.observation_s
    )
    next_margin: float = (
        remaining
        + dock.tolerance
        - radius
        - dock.shared
        - e.braking(next_speed, next_h)
    )
    return {
        "remaining_m": remaining,
        "stop_m": nominal,
        "upper_m": limit,
        "margin_m": margin,
        "next_margin_m": next_margin,
        "predicted_error_m": e.sign * (remaining - nominal) / dock.scale,
        "rear_error_m": e.sign * (nominal - remaining),
        "cut_rms_m": cut_loss,
        "cut_scenario_p95_abs_m": decision.tail_m,
        "cut_minimum_mean_square_gain_m2": decision.gain_m2,
        "wait_rms_m": wait_loss,
        "wait_minimum_mean_square_gain_m2": wait.gain_m2,
        "age_s": age,
        "slow": remaining <= e.approach(upper) + radius + upper * age,
        "cut": next_margin <= 0
        or (speed > 0 and wait.gain_m2 <= 0)
        or remaining <= nominal + speed * POLICY["half_frame_s"],
    }
