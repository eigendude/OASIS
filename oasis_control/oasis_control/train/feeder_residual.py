# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Commissioned residual indications. No controller, ROS or hardware callbacks."""
from __future__ import annotations

import hashlib
import json
from collections.abc import Iterable
from dataclasses import asdict
from dataclasses import dataclass
from math import isfinite
from statistics import covariance

from oasis_control.measurement.feeder import IRMS
from oasis_control.train.feeder_assessment import ACTIVE_W
from oasis_control.train.feeder_assessment import GAP_NS
from oasis_control.train.feeder_assessment import NS
from oasis_control.train.feeder_assessment import RMS_A
from oasis_control.train.feeder_assessment import RMS_V
from oasis_control.train.feeder_assessment import SECONDS
from oasis_control.train.feeder_assessment import Assessment
from oasis_control.train.feeder_assessment import Sample
from oasis_control.train.feeder_assessment import assess
from oasis_control.train.feeder_epoch import CommissionedEpoch
from oasis_control.train.feeder_trace import HEADER
from oasis_control.train.feeder_trace import TRANSFER
from oasis_control.train.feeder_trace import Packet
from oasis_control.train.feeder_trace import Trace
from oasis_control.train.feeder_zero import rms_range
from oasis_control.train.reachability import Interval


MODEL: str = "station-residual/1"
Pair = tuple[Trace, Trace]
Values = tuple[float, float]


def digest(value: bytes) -> str:
    return hashlib.sha256(value).hexdigest()


def valid_id(value: str) -> bool:
    return (
        type(value) is str
        and len(value) == 64
        and all(c in "0123456789abcdef" for c in value)
    )


@dataclass(frozen=True)
class Evidence:
    """Independent continuity observation plus unmodified local datagrams.

    monitor identifies the external power, owner and environment record.
    Temperature (K) and supply (V) are sensor-local in mux order.
    """

    epoch: CommissionedEpoch
    packets: tuple[Packet, Packet]
    monitor: str
    continuous: bool
    temperature_k: Values
    supply_v: Values

    def pair(self) -> Pair:
        if (
            self.continuous is not True
            or not valid_id(self.monitor)
            or len(self.packets) != 2
            or len(self.temperature_k) != 2
            or len(self.supply_v) != 2
        ):
            raise ValueError("Lost monitor or power continuity")
        a, b = (p.decode(self.epoch) for p in self.packets)
        if (
            (a.sample.mux, b.sample.mux) != (1, 6)
            or a.serial + 1 != b.serial
            or a.sample.sequence != b.sample.sequence
            or a.stamp_ns != b.stamp_ns
            or b.scan_ns <= a.sample.rms_ns
            or a.sample.end_ns > b.sample.iv_ns
            or a.packet.received_ns > b.packet.received_ns
        ):
            raise ValueError("Unpaired observation")
        return a, b


@dataclass(frozen=True)
class OpenWitness:
    """Reviewed record covering both feeds before, throughout and after.

    The independent verifier supplies this evidence. No inference from PWM,
    RMS, position, or fitted samples. All times are host monotonic ns.
    """

    source: str
    epoch: CommissionedEpoch
    before_ns: int
    after_ns: int
    feeds_disconnected: tuple[bool, bool]
    motor_isolated: bool
    alternate_sources_excluded: bool
    stored_energy_excluded: bool
    fixture_open: bool
    stop_latched: bool
    idle_owner: bool

    def check(self, start_ns: int, available_ns: int) -> None:
        self.epoch.check()
        if (
            not valid_id(self.source)
            or len(self.feeds_disconnected) != 2
            or not all(
                v is True
                for v in (
                    *self.feeds_disconnected,
                    self.motor_isolated,
                    self.alternate_sources_excluded,
                    self.stored_energy_excluded,
                    self.fixture_open,
                    self.stop_latched,
                    self.idle_owner,
                )
            )
            or not all(
                type(v) is int
                for v in (self.before_ns, self.after_ns, available_ns, start_ns)
            )
            or not 0
            < self.before_ns
            < start_ns
            < start_ns + SECONDS * NS
            < self.after_ns
            <= available_ns
        ):
            raise ValueError("Missing independent zero evidence")


@dataclass(frozen=True)
class Budget:
    """Explicit application assumptions. No default service life or accuracy.

    Temperature and supply ranges in K and V apply throughout the epoch.
    Margins in indicated A bound zero reference, drift and sampling alias.
    Unresolved gain and noise transfer preclude physical accuracy claims.
    """

    review: str
    lifetime_ns: int
    freshness_ns: int
    clock_slip_ns: int
    temperature_k: Interval
    supply_v: Interval
    zero_a: float
    drift_a: float
    alias_a: float
    maximum_a: float

    def check(self) -> None:
        if (
            not valid_id(self.review)
            or not all(
                type(t) is int and t > 0
                for t in (self.lifetime_ns, self.freshness_ns, self.clock_slip_ns)
            )
            or min(self.temperature_k.lo, self.supply_v.lo) <= 0
            or not all(
                isfinite(x) and x >= 0
                for x in (self.zero_a, self.drift_a, self.alias_a, self.maximum_a)
            )
            or self.maximum_a <= 0
        ):
            raise ValueError("Unsupported residual budget")

    def radius(self, a: Assessment) -> float:
        """Statistical screen plus shared systematic allowances, in A."""
        return a.distance_a + self.zero_a + self.drift_a + self.alias_a


def verify(e: Evidence, previous: Pair | None, budget: Budget, now_ns: int) -> Pair:
    """Continuity across the reader, monotonic and UTC clocks on both sides."""
    pair: Pair = e.pair()
    for i, t in enumerate(pair):
        if (
            not budget.temperature_k.lo <= e.temperature_k[i] <= budget.temperature_k.hi
            or not budget.supply_v.lo <= e.supply_v[i] <= budget.supply_v.hi
        ):
            raise ValueError("Environment outside review")
        if (
            not t.packet.received_ns <= now_ns <= t.scan_ns + budget.freshness_ns
            or abs((t.wall_ns - t.stamp_ns) - (t.sample.iv_ns - pair[0].scan_ns))
            > budget.clock_slip_ns
        ):
            raise ValueError("Stale or discontinuous clocks")
        if previous is not None:
            startup: slice = slice(HEADER.size, HEADER.size + 12 * TRANSFER.size)
            p: Trace = previous[i]
            if (
                p.epoch != t.epoch
                or t.packet.wire[startup] != p.packet.wire[startup]
                or t.serial != p.serial + 2
                or t.sample.sequence != p.sample.sequence + 1
                or t.stamp_ns <= p.stamp_ns
                or t.wall_ns <= p.wall_ns
                or t.packet.received_ns < previous[1].packet.received_ns
                or t.scan_ns <= previous[1].sample.end_ns
                or not 0 < t.scan_ns - p.scan_ns <= GAP_NS
                or abs((t.wall_ns - p.wall_ns) - (t.sample.iv_ns - p.sample.iv_ns))
                > budget.clock_slip_ns
            ):
                raise ValueError("Reset, remap, loss or clock change")
    return pair


@dataclass(frozen=True)
class Unsupported:
    """One board lacks sufficient distinct signed or RMS support."""

    start_ns: int
    rejected: tuple[str, ...]


Fit = Assessment | Unsupported


@dataclass(frozen=True)
class Calibration:
    """Immutable pair record. Independent screens, common provenance.

    Bin covariance in A² is descriptive, not the covariance of the fit.
    The calibration identity is shared across dependent observations.
    """

    model: str
    scale: str
    witness: OpenWitness
    acquired: str
    available_ns: int
    budget: Budget
    fits: tuple[Fit, Fit]
    covariance_a2: float | None
    last_sequence: int

    @property
    def identity(self) -> str:
        return digest(
            json.dumps(asdict(self), sort_keys=True, allow_nan=False).encode()
        )


@dataclass(frozen=True)
class Estimate:
    """Current point plus conditional bounds for a single scan.

    Bounds retain noise, a full code of rounding sensitivity and shared
    calibration terms. They exclude gain, channel offset in voltage,
    aperture mismatch and external waveform uncertainty.
    """

    sample: Sample
    calibration: str
    age_ns: int
    status: str
    instant_a: float | None = None
    rms_a: Interval | None = None
    active_w: Interval | None = None
    shared_a: float | None = None
    # Conditional code and translation sensitivity only, no accuracy claim
    power_status: str = "unsupported"
    evaluated_ns: int | None = None


def bounds(
    x: Sample, bias_a: float, radius_a: float
) -> tuple[Interval, Interval | None]:
    """Translate indicated RMS and W with unknown aperture means.

    Reverse triangle for a norm with unknown sign. Cauchy bounds the
    unknown signed mean voltage. Expand RMS by one LSB per channel and
    active power by a full code in either direction. No narrowing with n.
    """
    x.check()
    if not isfinite(radius_a) or radius_a < 0:
        raise ValueError("Invalid radius")
    shift: Interval = Interval(-bias_a - radius_a, -bias_a + radius_a)
    r: Interval = rms_range(x.rms, shift)
    rms: Interval = Interval(max(0, r.lo - RMS_A), r.hi + RMS_A)
    w: float | None = x.watts
    dw: float = ACTIVE_W + (x.volts + RMS_V) * (abs(bias_a) + radius_a)
    # Keep the raw indication even if one code of power rounding cannot
    # reconcile it with a same-window apparent power. No controller effect.
    if w is None or abs(w) > (x.volts + RMS_V) * (x.rms + RMS_A) + ACTIVE_W:
        return rms, None
    return rms, Interval(w - dw, w + dw)


class Residuals:
    """Causal, single-epoch diagnostic. Start from the original tape only."""

    def __init__(
        self,
        rows: tuple[Evidence, ...],
        witness: OpenWitness,
        start_ns: int,
        available_ns: int,
        budget: Budget,
        pending: Iterable[Evidence] = (),
    ) -> None:
        budget.check()
        witness.check(start_ns, available_ns)
        if not rows or len(rows) > SECONDS * 30:
            raise ValueError("Invalid assessment length")
        previous: Pair | None = None
        samples: tuple[list[Sample], list[Sample]] = ([], [])
        source = hashlib.sha256()
        for e in rows:
            if e.epoch != witness.epoch:
                raise ValueError("Witness epoch mismatch")
            if len(e.packets) != 2:
                raise ValueError("Missing partner")
            previous = verify(e, previous, budget, e.packets[1].received_ns)
            if previous[1].packet.received_ns > witness.after_ns:
                raise ValueError("Late calibration evidence")
            for i, t in enumerate(previous):
                samples[i].append(t.sample)
                source.update(t.packet.wire)
                source.update(str(t.packet.received_ns).encode())
            source.update(
                json.dumps(
                    [e.monitor, e.temperature_k, e.supply_v], allow_nan=False
                ).encode()
            )
        assert previous is not None

        def fit(channel: list[Sample]) -> Fit:
            try:
                return assess(tuple(channel), start_ns)
            except ValueError as error:
                return Unsupported(start_ns, (str(error),))

        a, b = fit(samples[0]), fit(samples[1])
        self.record: Calibration = Calibration(
            MODEL,
            IRMS,
            witness,
            source.hexdigest(),
            available_ns,
            budget,
            (a, b),
            (
                covariance(a.means_a, b.means_a)
                if isinstance(a, Assessment) and isinstance(b, Assessment)
                else None
            ),
            previous[0].sample.sequence,
        )
        self.identity: str = self.record.identity
        # Retain continuity during review. Never backdate estimates to scans
        # acquired while the witness or assessment was still outstanding.
        for e in pending:
            if len(e.packets) != 2:
                raise ValueError("Missing partner")
            previous = verify(e, previous, budget, e.packets[1].received_ns)
            if previous[0].scan_ns > available_ns:
                raise ValueError("Unexpected post-review evidence")
        self._previous: Pair = previous
        self._now: int = available_ns
        self.failure: str | None = None

    def invalidate(self, reason: str) -> None:
        """A failed lease, missing observation or suspected reset is terminal."""
        self.failure = self.failure or reason or "Unknown continuity"

    def observe(self, e: Evidence, now_ns: int) -> tuple[Estimate, Estimate]:
        """Never return an estimate for a rejected, expired or backdated fit."""
        if self.failure:
            raise ValueError(self.failure)
        c: Calibration = self.record
        b: Budget = c.budget
        try:
            if type(now_ns) is not int or now_ns < self._now:
                raise ValueError("Clock regression")
            pair: Pair = verify(e, self._previous, b, now_ns)
            # Age starts at the end of support, including review latency
            stop: int = c.fits[0].start_ns + SECONDS * NS
            if pair[0].scan_ns <= c.available_ns or now_ns - stop > b.lifetime_ns:
                raise ValueError("Unavailable or expired calibration")
        except ValueError as error:
            self.invalidate(str(error))
            raise
        self._now = now_ns
        self._previous = pair

        def one(t: Trace, a: Fit) -> Estimate:
            x: Sample = t.sample
            age: int = x.rms_ns - stop
            if not isinstance(a, Assessment):
                return Estimate(
                    x, self.identity, age, "unsupported", evaluated_ns=now_ns
                )
            radius: float = b.radius(a)
            if a.rejected or radius > b.maximum_a:
                return Estimate(x, self.identity, age, "rejected", evaluated_ns=now_ns)
            rms, power = bounds(x, a.bias_a, radius)
            raw: float | None = x.amps
            status: str = (
                "point"
                if raw is not None
                else "missing" if x.iv is None else "out of range"
            )
            return Estimate(
                x,
                self.identity,
                age,
                status,
                None if raw is None else raw - a.bias_a,
                rms,
                power,
                radius,
                "bounds" if power else "inconsistent",
                now_ns,
            )

        return one(pair[0], c.fits[0]), one(pair[1], c.fits[1])
