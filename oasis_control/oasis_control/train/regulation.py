# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Bounded powered prediction and PI advice. No clock, ROS, disk or writer."""

from __future__ import annotations

import hashlib
import math
from bisect import bisect_right
from collections import deque
from dataclasses import replace
from pathlib import Path
from statistics import median
from typing import TYPE_CHECKING

from oasis_control.measurement.support import Row
from oasis_control.train.station_grade import SURVEY
from oasis_control.train.track import JOINTS
from oasis_control.train.track import LENGTH


if TYPE_CHECKING:
    from oasis_control.train.velocity.adapter import Adapter
    from oasis_control.train.velocity.model import Profile

# See station-operation.md for the training seal and parameter semantics
MODEL: str = "12501ec50ef1baf854475dc8674f542b2bea338ca44adcda28bb76d1c09a27bc"
CONTROLLER: str = "motor01-t0-force/2"
ADAPTER: str = "69b1cf26dc4fee88b728c4f9998862f1708f948c"
TIMING: str = "4e92927ccd15df4cc1671fc356ff6afd9fdd03a8c797e558b34a977a4f3f89de"
GEOMETRY: str = SURVEY
CIRCUIT: float = LENGTH / 1000
MINIMUM: int = 63
MAXIMUM: int = 102
# Maximum ascending increment in the installed ramp
SLEW: int = 7
# One confirmed ramp dwell, including a full signed-rail check interval
DWELL_NS: int = 300_000_000
# Tracker prediction limit and the shorter eligibility windows, in ns
LOSS: int = 750_000_000
FRESH: int = 250_000_000
QUERY: int = 100_000_000
# Discrete supervised trial points. No extrapolation or implicit promotion
PILOTS: tuple[int, ...] = (450, 500)
COMMISSIONED: tuple[int, ...] = ()
# Median application bracket midpoint, seconds
DELAY: float = 0.053
# Loaded calibration, metres per second and PWM counts, from pooled visits
KNOTS: tuple[tuple[float, int], ...] = (
    (0.288701, 63),
    (0.365259, 70),
    (0.423888, 77),
    (0.502118, 86),
    (0.506298, 90),
    (0.555484, 100),
)


def nominal(target: float) -> float:
    """Interpolate only between measured powered speeds."""
    for (a, low), (b, high) in zip(KNOTS, KNOTS[1:]):
        if a <= target <= b:
            return low + (target - a) * (high - low) / (b - a)
    raise ValueError("Outside empirical calibration")


def supported(x: Row, now: int) -> bool:
    """Reject invalid estimates. A valid prediction can still be too old."""
    if x.get("conflict"):
        reason: str = x.get("last_conflict", {}).get("reason", "")
        raise ValueError(
            "Conflicting fused estimate" + (f" ({reason})" if reason else "")
        )
    if not x or x.get("lost"):
        return False
    ns: int = x["ns"]
    stamp: int = x["observed_ns"]
    # Both callbacks must precede any use, including departure, support
    # renewal during dwell and the owner's independent change check
    for key in ("track_receipt_ns", "status_receipt_ns"):
        receipt: int | None = x.get(key)
        if type(receipt) is not int or not ns <= receipt <= now:
            raise ValueError("Invalid velocity receipt")
    ss, sv, vs, vv = x["covariance"]
    if not (
        0 < stamp <= ns <= now
        and x["state"] == ("recent" if ns - stamp <= QUERY else "predicted")
        and 0 < x["cameras"] < 32
        and 0 <= x["position_m"] < CIRCUIT
        and math.isfinite(x["velocity_mps"])
        and all(map(math.isfinite, (ss, sv, vs, vv)))
        and 0 <= ss
        and 0 <= vv
        and math.isclose(sv, vs, abs_tol=1e-12)
        and sv * sv <= ss * vv + 1e-14
    ):
        raise ValueError("Invalid fused estimate")
    # At 0.12 m/s conditional sigma two scales cover most of the span
    # between the departure and target speeds. Never integrate such a fix
    return now - ns <= QUERY and now - stamp <= FRESH and vv <= 0.12**2


class Regulator:
    """One session. History contains only confirmed timer observations."""

    def __init__(self, target: float) -> None:
        if target * 1000 not in (*PILOTS, *COMMISSIONED):
            raise ValueError("Unsupported speed")
        self.target: float = target
        self.model: Profile | None = None
        self.integral: float = 0.0
        self.rear: float | None = None
        self.last: int = 0
        self.seen: int = 0
        self.clock: int = 0
        self.query: int = 0
        self.last_exposure: int = 0
        self.adapter: Adapter | None = None
        self.history: deque[tuple[int, int, float]] = deque(maxlen=8)

    def prepare(self, path: Path, mode: str = "force") -> None:
        """Construct once before reservation. The standalone CLI uses no NumPy."""
        from oasis_control.train.regulation_setup import build

        if self.adapter or self.clock:
            raise ValueError("Cannot switch active controller")
        if hashlib.sha256(path.read_bytes()).hexdigest() != GEOMETRY:
            raise ValueError("Changed T0 survey")
        self.adapter, self.model = build(path, mode)

    def update(
        self,
        x: Row,
        now: int,
        steady: int,
        pwm: int,
        confirmed: int,
        rail: float,
        supply: float,
        scan: int,
        reference: float,
    ) -> Row:
        """One owner cycle. Wall and monotonic ns never share an epoch.

        The input snapshot includes the optical query and original exposure,
        full covariance, contributor mask, filtered signed volts and scan ns.
        A repeated exposure buys neither integral gain nor a change.
        """
        if (
            steady <= self.clock
            or not MINIMUM <= pwm <= MAXIMUM
            or not 0 < reference <= self.target
            or not math.isfinite(rail)
            or not 0 < supply < math.inf
            or not 0 <= confirmed <= now
        ):
            raise ValueError("Invalid regulation input")
        self.clock = steady
        if (
            confirmed
            and confirmed <= scan <= now
            and (not self.history or scan > self.history[-1][0])
        ):
            self.history.append((scan, pwm, rail))
        fresh: bool = supported(x, now)
        if fresh:
            self.seen = max(self.seen, x["observed_ns"])
        if not self.seen or now - self.seen > LOSS:
            raise ValueError("Lost fused velocity support")
        out: Row = {
            "target": self.target,
            "reference": reference,
            "optical": x,
            "confirmed_ns": confirmed,
            "rail_v": rail,
            "supply_v": supply,
            "scan_ns": scan,
            "pwm": pwm,
            "proposed": pwm,
            "valid": False,
            "state": "hold",
            "age_ns": now - self.seen,
            "state_ns": x.get("ns"),
            "expected_delay_ns": round(DELAY * 1e9),
            "observed_age_ns": now - x["observed_ns"] if x.get("observed_ns") else None,
            "integral": self.integral,
            "saturated": False,
            "history": tuple(self.history),
        }
        if not fresh:
            return out
        speed: float = x["velocity_mps"]
        s: float = x["position_m"]
        if self.rear is not None:
            s = self.rear + math.remainder(s - self.rear, CIRCUIT)
            # Allow 2 m/s plus one axle chord for association uncertainty
            if (
                x["ns"] < self.query
                or abs(s - self.rear) > 0.16 + 2 * (x["ns"] - self.query) * 1e-9
            ):
                raise ValueError("Discontinuous rear estimate")
        self.query = x["ns"]
        self.rear = s
        out.update(
            rear_m=s,
            joint=bisect_right(JOINTS, x["position_m"] * 1000) - 1,
            error=self.target - speed,
            sigma_m_s=math.sqrt(x["covariance"][3]),
        )
        if not confirmed or not confirmed <= scan <= now or now - scan > FRESH:
            out["state"] = "confirming"
            return out
        # Rail collapse cannot be compensated by increasing the demand
        if rail <= 0 or rail > supply:
            raise ValueError("Unsupported powered rail")
        if x["observed_ns"] <= self.last_exposure:
            return out
        self.last_exposure = x["observed_ns"]
        # Only use a settled plateau within the latest confirmed interval.
        # A fresh posterior following any unresolved edge is compulsory
        if (
            now - confirmed < DWELL_NS
            or steady - self.last < DWELL_NS
            or self.query < confirmed
        ):
            out["state"] = "dwell"
            return out
        plateau: list[float] = [
            v
            for stamp, count, v in self.history
            if count == pwm and confirmed + 40_000_000 <= stamp <= scan
        ]
        if not plateau:
            out["state"] = "confirming"
            return out
        if self.adapter is None or self.model is None:
            raise ValueError("Velocity controller unavailable")
        rail = median(plateau)
        from oasis_control.train.longitudinal import Input
        from oasis_control.train.longitudinal import Plant
        from oasis_control.train.longitudinal import State
        from oasis_control.train.rail_load import Section
        from oasis_control.train.velocity.adapter import Decision
        from oasis_control.train.velocity.observer import Fix
        from oasis_control.train.velocity.observer import Forecast
        from oasis_control.train.velocity.observer import Interval
        from oasis_control.train.velocity.observer import propagate

        plant: Plant = self.adapter.controller.plant
        # The empirical full scale came from the loaded powered run.
        # Bound corrections to 5 percent and inhibit boosts on a pickup loss
        full: float = self.model.full_v
        observed: float = 255 * rail / pwm
        if (
            min(rail, out["rail_v"]) * 255 / pwm < full * 0.90
            or max(rail, out["rail_v"]) * 255 / pwm > full * 1.10
        ):
            raise ValueError("Unsupported PWM to rail response")
        self.adapter.controller.plant = replace(
            plant, full_v=min(full * 1.05, max(full * 0.95, observed))
        )
        ss, sv, _, vv = x["covariance"]
        received: int = max(x["track_receipt_ns"], x["status_receipt_ns"])
        # Shared registration error is unresolved. Zero here means that no
        # extra calibrated allowance is available to the force controller
        fix: Fix = Fix(
            str(x["cameras"]),
            x["observed_ns"],
            received,
            1,
            x["ns"],
            State(s, speed),
            (ss, sv, vv),
            0.0,
            x["state"] != "recent",
            state_ns=self.query,
        )
        u: Input = Input(pwm, rail)
        spans: tuple[Interval, ...] = (
            (Interval(fix.epoch, now, u),) if fix.epoch < now else ()
        )
        forecast: Forecast = propagate(
            plant,
            fix,
            now,
            now + round(DELAY * 1e9),
            spans,
            u,
            max_age_s=FRESH * 1e-9,
            acceleration_sd=0.22,
        )
        if min(speed, forecast.state.v) < 0:
            raise ValueError("Non-forward velocity estimate")
        segment: Section = plant.road.at(s)
        sigma: float = self.model.acceleration_sd(
            rail, speed, segment.slope, segment.curvature
        )
        out.update(
            predicted=forecast.state.v,
            predicted_rear_m=forecast.state.s,
            acceleration=plant.acceleration(State(s, speed), u),
            plateau_v=rail,
            scan_hold_s=(now - scan) * 1e-9,
            delay_s=forecast.delay_s,
            application_ns=forecast.application,
            query_to_application_s=forecast.propagation_s,
            history_s=forecast.history_s,
            application_age_s=forecast.application_age_s,
            grade=segment.slope,
            bend=segment.curvature,
            parameter_sigma_m_s=forecast.propagation_s * sigma,
            before=self.adapter.snapshot(),
            full_v=self.adapter.controller.plant.full_v,
            prediction_covariance=forecast.covariance,
            shared_m=None,
        )
        decision: Decision = self.adapter.update(forecast, pwm, reference)
        if not decision.valid or decision.pwm is None:
            raise ValueError("Rejected velocity advice " + decision.reason)
        self.last = steady
        self.integral = decision.replay[0]
        out.update(
            valid=True,
            proposed=decision.pwm,
            integral=self.integral,
            feedforward=decision.feedforward,
            feedback=decision.feedback,
            saturated=decision.saturated,
            state="tracking",
            after=decision.replay,
        )
        return out
