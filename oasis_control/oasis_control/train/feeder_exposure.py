# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Bounded analysis windows. No authority over indicated measurements."""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from math import sqrt
from statistics import fmean
from statistics import stdev

from oasis_control.train.feeder_assessment import NS
from oasis_control.train.feeder_assessment import Assessment
from oasis_control.train.feeder_residual import Calibration
from oasis_control.train.feeder_residual import Estimate
from oasis_control.train.reachability import Interval


@dataclass(frozen=True)
class Exposure:
    """Left-report indices, no interpolation or implied endpoint coverage.

    Mean and sample SD refer only to the distinct signed slots. Shared A
    is a sensitivity, not a standard error. Time refers to RMS reads.
    """

    calibration: str
    mux: int
    sequences: tuple[int, ...]
    signed_count: int
    mean_a: float | None
    sd_a: float | None
    shared_a: float | None
    elapsed_s: float
    exposure_s: float
    energy_s: float
    indicated_a2s: float | None
    indicated_j: float | None
    corrected_a2s: Interval | None
    corrected_j: Interval | None


def summarize(rows: tuple[Estimate, ...], max_gap_ns: int) -> Exposure:
    """Include one board and calibration only. Omit missing report intervals."""
    if not rows or type(max_gap_ns) is not int or max_gap_ns <= 0:
        raise ValueError("Invalid integration support")
    first: Estimate = rows[0]
    signed: list[float] = []
    exposure: int = 0
    energy: int = 0
    raw: float = 0
    watts: float = 0
    low: float = 0
    high: float = 0
    lower: float = 0
    upper: float = 0
    prev: Estimate | None = None
    for e in rows:
        e.sample.check()
        if (
            e.calibration != first.calibration
            or e.sample.mux != first.sample.mux
            or e.shared_a != first.shared_a
        ):
            raise ValueError("Mixed calibration or board")
        if e.instant_a is not None:
            signed.append(e.instant_a)
        if prev is not None:
            dt: int = e.sample.rms_ns - prev.sample.rms_ns
            if (
                dt <= 0
                or e.sample.sequence <= prev.sample.sequence
                or e.sample.rms_ns <= prev.sample.end_ns
            ):
                raise ValueError("Reused or unordered observation")
            if (
                dt <= max_gap_ns
                and e.sample.sequence == prev.sample.sequence + 1
                and prev.rms_a is not None
                and e.rms_a is not None
            ):
                exposure += dt
                raw += prev.sample.rms**2 * dt
                low += prev.rms_a.lo**2 * dt
                high += prev.rms_a.hi**2 * dt
                w: float | None = prev.sample.watts
                if (
                    w is not None
                    and prev.active_w is not None
                    and e.active_w is not None
                ):
                    energy += dt
                    watts += w * dt
                    lower += prev.active_w.lo * dt
                    upper += prev.active_w.hi * dt
        prev = e
    return Exposure(
        first.calibration,
        first.sample.mux,
        tuple(e.sample.sequence for e in rows),
        len(signed),
        fmean(signed) if signed else None,
        stdev(signed) if len(signed) > 1 else None,
        first.shared_a,
        (rows[-1].sample.rms_ns - first.sample.rms_ns) / NS,
        exposure / NS,
        energy / NS,
        raw / NS if exposure else None,
        watts / NS if energy else None,
        Interval(low / NS, high / NS) if exposure else None,
        Interval(lower / NS, upper / NS) if energy else None,
    )


def consistent(
    old: Calibration,
    new: Calibration,
    mux: int,
    shared_cov_a2: float,
    multiplier: float,
    drift_a: float,
) -> bool:
    """Compare independent open windows before a refresh, never pool them.

    Supply covariance of the two mean errors, a reviewed statistical
    multiplier and a separate drift allowance. False requires investigation.
    """
    if (
        old.witness.epoch != new.witness.epoch
        or old.witness.source == new.witness.source
        or mux not in (1, 6)
        or not all(map(isfinite, (multiplier, drift_a, shared_cov_a2)))
        or multiplier <= 0
        or drift_a < 0
    ):
        return False
    i: int = (1, 6).index(mux)
    a, b = old.fits[i], new.fits[i]
    if not isinstance(a, Assessment) or not isinstance(b, Assessment):
        return False
    if (
        a.rejected
        or b.rejected
        or old.available_ns >= b.start_ns
        or old.budget.radius(a) > old.budget.maximum_a
        or new.budget.radius(b) > new.budget.maximum_a
    ):
        return False
    s: float = a.sd_a / sqrt(a.effective_n)
    t: float = b.sd_a / sqrt(b.effective_n)
    if abs(shared_cov_a2) > s * t:
        raise ValueError("Infeasible covariance")
    scale: float = sqrt(max(0, s * s + t * t - 2 * shared_cov_a2))
    return abs(a.bias_a - b.bias_a) <= drift_a + scale * multiplier
