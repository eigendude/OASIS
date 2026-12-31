# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Directed swept distances. Trial sensitivities never authorize a route."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from math import sqrt

from oasis_control.measurement.support import Row
from oasis_control.train import contact
from oasis_control.train import departure
from oasis_control.train import station_grade
from oasis_control.train.experiment import DISPATCH
from oasis_control.train.experiment import LEASE
from oasis_control.train.observations import ADMISSION_NS
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import admission_age
from oasis_control.train.track import JOINTS
from oasis_control.train.track import LENGTH


def _contact_allowance(spec: Row) -> float:
    """Use only the direct-contact registration's own endpoint evidence."""
    keys: tuple[str, ...] = (
        "placement_estimate_m",
        "worst_single_stop_elision_m",
        "worst_validation_frame_m",
    )
    mm: list[float] = []
    for key in keys:
        value: object = spec.get(key)
        message: str = f"Missing or invalid Station contact allowance {key}"
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(message)
        try:
            term: float = 1000.0 * value
        except OverflowError as error:
            raise ValueError(message) from error
        if not isfinite(term) or term < 0 or (not mm and term == 0):
            raise ValueError(message)
        mm.append(term)
    total: float = mm[0] + max(mm[1:])
    if not isfinite(total):
        raise ValueError("Invalid Station contact allowance total")
    return total


# Registered stripe branch and the two *different* survey constructions
# in Datasets/Train/Track/README.md. The stripe is not the axle.
BAND: tuple[int, int] = (-25, 105)
INTERCEPT: float = 196.5008529131505
SCALE: float = 1.2757253764476009
PRINT: float = 202.10976065
# oasis_perception.train.model has contact offsets 0, 48, 124, 148 mm
# and couplers spanning -34 to +192 mm. Use the next whole stud beyond
# both ends of that model. Actual clearance still needs inspection.
CHORD: float = 1000 * station_grade.CHORD
PAD: float = 40.0
AXLES: tuple[float, ...] = tuple(o * 1000 for o in station_grade.CONTACTS)


@dataclass(frozen=True)
class Movement:
    direction: str

    def __post_init__(self) -> None:
        """Reject implicit changes of direction."""
        if self.direction not in ("forward", "reverse"):
            raise ValueError("Unknown direction")

    @property
    def sign(self) -> int:
        return -1 if self.direction == "reverse" else 1

    def footprint(
        self, rear: float, travel: float, allowance: float
    ) -> tuple[float, float]:
        """Unwrapped T0 millimetres, including the entire starting vehicle."""
        if (
            not all(isfinite(x) for x in (rear, travel, allowance))
            or min(travel, allowance) < 0
        ):
            raise ValueError("Invalid swept distance")
        end: float = rear + self.sign * travel
        return (
            min(rear, end) - allowance - PAD,
            max(rear, end) + allowance + CHORD + PAD,
        )

    def circuit(self, proof: Row, travel: float | None = None) -> Row:
        rear: float = 1000 * proof["rear_m"] % LENGTH
        error: float = 1000 * proof["allowance_m"]
        lo, hi = self.footprint(rear, 0, error)
        # Pieces 50 through 55 inclusive. Compute the first contact along
        # the requested winding, including a rear on the far side of J0.
        excluded: bool = lo <= JOINTS[56] and hi >= JOINTS[50]
        distance: float = (
            0.0
            if excluded
            else ((JOINTS[50] - hi) if self.sign > 0 else (lo - JOINTS[56])) % LENGTH
        )
        sweep: tuple[float, float] | None = (
            self.footprint(rear, travel, error) if travel is not None else None
        )
        blocked: bool = excluded or (travel is not None and travel >= distance)
        return {
            "direction": self.direction,
            "source": "exact color",
            "physical_clearance_mm": None,
            "coverage_mm": None,
            "measured_loaded_bound_mm": None,
            "cameras": [r["camera"] for r in proof["cameras"]],
            "rear_chainage_mm": rear,
            "front_model_mm": (rear + CHORD) % LENGTH,
            "axle_model_mm": [(rear + offset) % LENGTH for offset in AXLES],
            "overhang_each_mm": PAD,
            "allowance_mm": error,
            "covariance": proof["covariance"],
            "available_to_exclusion_mm": distance,
            "swept_mm": sweep,
            "margin_mm": distance - travel if travel is not None else None,
            "status": "blocked" if blocked else "uncommissioned",
            "limiting": (
                "J50–55 intersects vehicle or sweep"
                if blocked
                else "No validated distributed pulse, coast or continuous observation corridor"
            ),
        }

    def stress(self, pulse: int) -> tuple[float, float, float, float, float, float]:
        """Original directional panel sensitivities for one firmware lease."""
        rev: bool = self.sign < 0
        # Motor 01 historical sensitivities in panel mm. Right/rear stops
        # use zero-to-rest. Left count 59 uses the larger dispatch-to-rest.
        # Stress speed and scale coast quadratically at equal deceleration.
        speed, coast, factor = (121.124, 5.981, 1.5) if rev else (183.591, 23.586, 1.25)
        powered: float = speed * pulse / 1000
        # Only one nonzero frame. Host ticks and late withdrawal are inside
        # the full watchdog case. Include three ms for AVR timer granularity.
        timeout: float = LEASE + 0.003
        timing: float = speed * timeout - powered
        mechanical: float = speed * timeout * (factor - 1) + coast * (factor**2 - 1)
        return speed, coast, factor, powered, timing, mechanical

    def bridge(
        self, s: float, pwm: int | None, pulse: int | None, sigma: float | None
    ) -> Row:
        """Direct T0 mm. Convert only the historical stress distances."""
        lo, hi = (x * 1000 for x in contact.SPAN)
        if not lo <= s <= hi or (
            sigma is not None and (not isfinite(sigma) or sigma < 0)
        ):
            raise ValueError("Outside Station contact span or invalid fit")
        result: Row = {
            "source": "Station T0 rear contact",
            "direction": self.direction,
            "registration": contact.DIGEST,
            "track_survey": station_grade.SURVEY,
            "rear_mm": s,
            "rear_model_mm": s,
            "front_model_mm": s + CHORD,
            "axle_model_mm": [s + x for x in AXLES],
            "overhang_each_mm": PAD,
            "fit_sigma_mm": sigma,
            "systematic_mm": None,
            "measured_loaded_bound_mm": None,
            "status": "uncommissioned",
            "limiting": "Unsupported local commissioning point",
            "margin_mm": None,
            "required_mm": None,
            "powered_mm": None,
            "stopping_mm": None,
            "span_mm": [lo, hi],
            "applied_ms": None,
        }
        if type(pwm) is not int or pwm != 59 or type(pulse) is not int or pulse != 150:
            return result
        speed, coast, factor, powered, timing, mechanical = self.stress(pulse)
        # Stress each archival distance at the larger historical scale.
        # Preserve the existing panel noise floor in those same units.
        # Add the hand alignment estimate and worst independent stop
        # deletion separately. These are engineering allowances only
        try:
            shared: float = _contact_allowance(contact.SPEC)
        except ValueError as error:
            return dict(
                result,
                status="blocked",
                limiting=str(error),
                conditional_mm=[],
                shared_allowance_mm=None,
            )
        endpoint: float = max(NOISE_MM * SCALE, 3 * (sigma or 0.0)) + shared
        required: float = (powered + timing + coast + mechanical) * SCALE + 2 * endpoint
        start, finish = (1000 * x for x in station_grade.level_straight(1))
        rev: bool = self.sign < 0
        observation: float = s - lo if rev else hi - s
        trailing: float = hi - s if rev else s - lo
        sweep: tuple[float, float] = self.footprint(s, required - endpoint, endpoint)
        limits: dict[str, float] = {
            "direct coverage": observation - required,
            "starting observation": trailing - endpoint,
            "J0 clearance": sweep[0] - start,
            "J4 clearance": finish - sweep[1],
        }
        limiting: str = min(limits, key=lambda k: limits[k])
        lower: float = max(lo, start + PAD) + (required if rev else endpoint)
        upper: float = min(hi, finish - CHORD - PAD) - (endpoint if rev else required)
        return dict(
            result,
            status="conditional" if limits[limiting] >= 0 else "blocked",
            limiting=limiting,
            margin_mm=limits[limiting],
            margins_mm=limits,
            observation_mm=observation,
            available_mm=min(
                observation, s - start - PAD if rev else finish - s - CHORD - PAD
            ),
            swept_track_mm=sweep,
            level_straight_mm=[start, finish],
            sweep_clearance_mm=[sweep[0] - start, finish - sweep[1]],
            position_reserve_each_mm=endpoint,
            shared_allowance_mm=shared,
            powered_mm=powered * SCALE,
            stopping_mm=coast * SCALE,
            required_mm=required,
            speed_sensitivity_mm_s=speed * SCALE,
            speed_factor=factor,
            timing_reserve_mm=timing * SCALE,
            mechanical_reserve_mm=mechanical * SCALE,
            dispatch_deadline_ms=1000 * DISPATCH,
            withdrawal_target_ms=pulse,
            owner_period_ms=50,
            firmware_timeout_ms=1000 * LEASE,
            timer_allowance_ms=3,
            stress_scale=SCALE,
            conditional_mm=[lower, upper] if lower <= upper else [],
            nearest_conditional_mm=(
                min(upper, max(lower, s)) if lower <= upper else None
            ),
            qualification="Historical stress only. Unknown common bias and loaded bound. Inspect full sweep and require attended trial.",
        )

    def station(
        self, x: float, pwm: int | None, pulse: int | None, sigma: float | None = None
    ) -> Row:
        if not isfinite(x) or (
            sigma is not None and (not isfinite(sigma) or sigma < 0)
        ):
            raise ValueError("Invalid Station position or covariance")
        rev: bool = self.sign < 0
        observation: float = BAND[1] - x if rev else x - BAND[0]
        result: Row = {
            "source": "Station stripe",
            "direction": self.direction,
            "rear_mm": x,
            "fit_sigma_mm": sigma,
            "systematic_mm": None,
            "observation_mm": observation,
            "status": "blocked",
            "limiting": "Stripe outside calibrated branch",
            "powered_mm": None,
            "stopping_mm": None,
            "margin_mm": None,
            "required_mm": None,
            "measured_loaded_bound_mm": None,
            "physical_clearance_mm": None,
        }
        if not BAND[0] <= x <= BAND[1]:
            return result
        rear: float = INTERCEPT - SCALE * x
        projection: float = PRINT - x
        low, high = sorted((rear, projection))
        result.update(
            rear_model_mm=rear,
            alternative_projection_mm=projection,
            front_model_mm=rear + CHORD,
            axle_model_mm=[rear + offset for offset in AXLES],
            overhang_each_mm=PAD,
        )
        if pwm != 59 or type(pulse) is not int or not 0 < pulse < LEASE * 1000:
            return dict(
                result,
                status="uncommissioned",
                limiting="No direction-specific model for this magnitude and duration",
            )
        speed, coast, factor, powered, timing, mechanical = self.stress(pulse)
        endpoint: float = max(NOISE_MM, 3 * (sigma or 0.0))
        required: float = powered + timing + coast + mechanical + 2 * endpoint
        # Both registrations must keep the entire padded vehicle on the
        # same level straight. Its ends can be a curve or a grade break.
        start, finish = (m * 1000 for m in station_grade.level_straight(1))
        behind: float = low - PAD - start
        ahead: float = finish - high - CHORD - PAD
        leading, trailing = (behind, ahead) if rev else (ahead, behind)
        limits: dict[str, float] = {
            "stripe coverage": observation - required,
            "starting stripe uncertainty": (x - BAND[0] if rev else BAND[1] - x)
            - endpoint,
            "leading vehicle end": leading / SCALE - required,
            "trailing vehicle end": trailing / SCALE - endpoint,
        }
        limiting: str = min(limits, key=lambda k: limits[k])
        # Invert both constructions. Return the nearest point of this
        # request's conditional set, never a substitute live observation.
        rmin: float = start + PAD + SCALE * (required if rev else endpoint)
        rmax: float = finish - CHORD - PAD - SCALE * (endpoint if rev else required)
        left: float = max(
            BAND[0] + (endpoint if rev else required),
            (INTERCEPT - rmax) / SCALE,
            PRINT - rmax,
        )
        right: float = min(
            BAND[1] - (required if rev else endpoint),
            (INTERCEPT - rmin) / SCALE,
            PRINT - rmin,
        )
        sweep: tuple[float, float] = self.footprint(
            (high + low) / 2,
            SCALE * (required - endpoint),
            (high - low) / 2 + endpoint * SCALE,
        )
        result.update(
            status="blocked" if limits[limiting] < 0 else "conditional",
            limiting=limiting,
            margin_mm=limits[limiting],
            margins_mm=limits,
            available_mm=max(
                0.0,
                min(
                    observation,
                    leading / SCALE,
                ),
            ),
            swept_track_mm=sweep,
            level_straight_mm=[start, finish],
            sweep_clearance_mm=[sweep[0] - start, finish - sweep[1]],
            gravity_along_motion_m_s2=[
                self.sign * station_grade.geometry(x / 1000)["gravity_m_s2"]
                for x in (rear, projection)
            ],
            required_mm=required,
            position_reserve_each_mm=endpoint,
            powered_mm=powered,
            stopping_mm=coast,
            timing_reserve_mm=timing,
            mechanical_reserve_mm=mechanical,
            speed_sensitivity_mm_s=speed,
            speed_factor=factor,
            dispatch_deadline_ms=1000 * DISPATCH,
            withdrawal_target_ms=pulse,
            owner_period_ms=50,
            firmware_timeout_ms=1000 * LEASE,
            timer_allowance_ms=3,
            applied_ms=None,
            evidence=(
                "legacy right rear zero to rest"
                if rev
                else "historical forward 59 dispatch to rest"
            ),
            qualification="Sensitivity only. Check actual axles, overhang, clear straight, isolated stop test and attendance.",
            nearest_conditional_mm=min(right, max(left, x)) if left <= right else None,
        )
        if pulse != 150:
            result.update(
                status="uncommissioned",
                limiting="Unsupported withdrawal target. Shortening it leaves the same watchdog case",
                nearest_conditional_mm=None,
            )
        return result


def evaluate(state: Row, drive: Row, now: int) -> Row:
    move: Movement = Movement(drive["direction"])
    view: Row = state.get("view", {})
    rear: float | None = view.get("rear_m")
    result: Row = {
        "status": "blocked",
        "direction": move.direction,
        "source": None,
        "limiting": "Need fresh direct position",
        "margin_mm": None,
        "powered_mm": None,
        "stopping_mm": None,
    }
    if drive.get("admission_ns", ADMISSION_NS) != ADMISSION_NS:
        return dict(result, limiting="Changed Station admission limit")
    if "contact" in view:
        if type(view.get("ns")) is int:
            result.update(
                exposure_ns=view["ns"],
                assessed_ns=now,
                admission_ns=ADMISSION_NS,
                observation_age_ms=(now - view["ns"]) / 1e6,
            )
        try:
            s: float = contact.position(view)
            if not admission_age(view.get("ns"), now):
                raise ValueError("Stale Station T0 observation")
            if drive.get("contact_registration", contact.DIGEST) != contact.DIGEST:
                raise ValueError("Changed Station contact registration")
            fit: Row = view["contact"]["fit"]
            if (
                fit.get("ns") != view["ns"]
                or fit.get("rear_m") != view["contact"]["s_m"]
            ):
                raise ValueError("Mismatched contact fit")
            variance: list[float] | None = fit.get("cov")
            spread: float | None = 1000 * sqrt(variance[0]) if variance else None
            result = move.bridge(s, drive.get("pwm"), drive.get("pulse_ms"), spread)
            result.update(
                exposure_ns=view["ns"],
                assessed_ns=now,
                admission_ns=ADMISSION_NS,
                observation_age_ms=(now - view["ns"]) / 1e6,
                contact=view["contact"],
                requested_pwm=drive.get("pwm"),
                requested_ms=drive.get("pulse_ms"),
                terrain=station_grade.preview(s / 1000, s / 1000),
            )
            if result["status"] == "conditional" and drive.get("trial") is not True:
                result.update(
                    status="uncommissioned", limiting="Loaded profile not commissioned"
                )
        except (KeyError, IndexError, TypeError, ValueError, OverflowError) as exc:
            result.update(status="blocked", limiting=str(exc))
        return dict(result, alternatives=[])
    if rear is not None:
        cov: list[float] | None = view.get("cov")
        sigma: float | None = 1000 * sqrt(cov[0]) if cov else None
        result = move.station(
            1000 * rear, drive.get("pwm"), drive.get("pulse_ms"), sigma
        )
        if (
            view.get("kind") != "station"
            or view.get("pipeline_valid") is not True
            or view.get("clear") is not False
            or not admission_age(view.get("ns"), now)
        ):
            result.update(status="blocked", limiting="Invalid or stale Station stripe")
        result.update(
            terrain=(
                station_grade.preview(
                    result["rear_model_mm"] / 1000,
                    result["alternative_projection_mm"] / 1000,
                )
                if "rear_model_mm" in result
                else None
            ),
            exposure_ns=view.get("ns"),
            assessed_ns=now,
            admission_ns=ADMISSION_NS,
            observation_age_ms=(
                (now - view["ns"]) / 1e6 if type(view.get("ns")) is int else None
            ),
        )
    else:
        try:
            result.update(move.circuit(departure.origin(state, now, attended=True)))
        except ValueError as error:
            result["limiting"] = f"Distributed pulse uncommissioned. {error}"
            result["status"] = "uncommissioned"
            result["physical_clearance_mm"] = None
            result["available_mm"] = None
            result["required_mm"] = None
            result["posterior_only"] = (
                departure.location(state, now) if state.get("fused") else None
            )
            result["direct_samples"] = [
                {k: v[k] for k in ("camera", "ns", "rear_m", "local_m", "shared_m")}
                for v in state.get("direct", {}).get("views", [])
                if 0 <= now - v["ns"] <= departure.FRESH
            ]
    if rear is None:
        result.update(
            firmware_timeout_ms=1000 * LEASE,
            dispatch_deadline_ms=1000 * DISPATCH,
            withdrawal_target_ms=drive.get("pulse_ms"),
            applied_ms=None,
            mechanical_reserve_mm=None,
            timing_reserve_mm=None,
        )
    result["alternatives"] = []
    result.update(requested_pwm=drive.get("pwm"), requested_ms=drive.get("pulse_ms"))
    if rear is not None and result.get("limiting") != "Invalid or stale Station stripe":
        for direction in ("forward", "reverse"):
            if (
                direction == move.direction
                and drive.get("pwm") == 59
                and drive.get("pulse_ms") == 150
                and drive.get("trial")
            ):
                continue
            option: Row = Movement(direction).station(
                1000 * rear, 59, 150, result.get("fit_sigma_mm")
            )
            if option["status"] == "conditional":
                result["alternatives"].append(
                    {
                        "direction": direction,
                        "pwm": 59,
                        "target_ms": 150,
                        "margin_mm": option["margin_mm"],
                        "status": "conditional trial only",
                    }
                )
    if result["status"] == "conditional" and not drive.get("trial"):
        result.update(
            status="uncommissioned", limiting="Loaded profile not commissioned"
        )
    return result


def require(result: Row) -> None:
    if result["status"] != "conditional":
        margin: float | None = result["margin_mm"]
        detail: str = f" ({margin:+.2f} mm)" if margin is not None else ""
        raise ValueError(result["limiting"] + detail)
