# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline classification of single-motor trials and possible start regions.

These screens do not confer admission, continue a run, issue a command or
clear a stop. Coordinates are rear-contact metres on one unwrapped track.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import isfinite

from oasis_control.train.reachability import Interval
from oasis_control.train.reachability import Leg


class Placement(Enum):
    """Disposition of an already closed movement for study accounting."""

    STOPPED = "stopped"
    UNKNOWN = "insufficient evidence"
    RELOCATE = "outside common start region"
    REUSE = "same site supported"


@dataclass(frozen=True)
class StartRegion:
    """Absolute support for a matched test and its entire protected sweep."""

    physical: Interval
    visible: Interval
    site: Interval
    leg: Leg

    def allowed(self) -> Interval | None:
        """Keep the test site distinct from the broader acquisition region."""
        origins: Interval | None = self.leg.origins(self.physical, self.visible)
        return origins.meet(self.site) if origins is not None else None

    def reuse(
        self,
        position: Interval | None,
        *,
        stopped: bool,
        confirmed_zero: bool,
        verified_rest: bool,
        same_configuration: bool,
    ) -> Placement:
        """A terminal observation can save a relocation, never a fresh check.

        Position includes its common survey allowance once. Relative
        displacement support in the leg must omit that same allowance.
        Intersecting the region is insufficient if an endpoint escapes.
        """
        if stopped:
            return Placement.STOPPED
        if (
            not (confirmed_zero and verified_rest and same_configuration)
            or position is None
        ):
            return Placement.UNKNOWN
        valid: Interval | None = self.allowed()
        if valid is None:
            return Placement.UNKNOWN
        if valid.covers(position):
            return Placement.REUSE
        return Placement.RELOCATE if valid.meet(position) is None else Placement.UNKNOWN


@dataclass(frozen=True)
class FixedInput:
    """A measured constant signed demand over an observation interval."""

    start_ns: int
    end_ns: int
    pwm: int
    max_gap_ns: int

    def __post_init__(self) -> None:
        """Require a nonempty interval and a nonzero signed demand."""
        if not (
            0 < self.start_ns < self.end_ns
            and 1 <= abs(self.pwm) <= 255
            and self.max_gap_ns > 0
        ):
            raise ValueError("Invalid powered interval")

    def supported(self, reports: tuple[tuple[int, int], ...]) -> bool:
        """Require bracketing firmware reports with no observed transition.

        A sequence in receipt order with repeated or inverted source stamps
        is ambiguous. Resolve replacements before scoring. A transition log
        alone cannot demonstrate coverage between its events.
        """
        previous: int | None = None
        before: int | None = None
        after: int | None = None
        for index, (stamp, demand) in enumerate(reports):
            if stamp <= 0 or (previous is not None and previous >= stamp):
                raise ValueError("Invalid or ambiguous source order")
            if abs(demand) > 255:
                raise ValueError("Invalid firmware report")
            previous = stamp
            if stamp <= self.start_ns:
                before = index
            if stamp >= self.end_ns and after is None:
                after = index
        if before is None or after is None:
            return False
        for index in range(before, after + 1):
            if reports[index][1] != self.pwm:
                return False
            if (
                index > before
                and reports[index][0] - reports[index - 1][0] > self.max_gap_ns
            ):
                return False
        return True


@dataclass(frozen=True)
class GateSpeed:
    """Finite-difference speed and standard uncertainty for a fixed gate."""

    speed_m_s: float
    sigma_m_s: float


def gate_speed(
    distance_m: float,
    elapsed_ns: int,
    *,
    distance_sd_m: float,
    elapsed_sd_s: float,
    correlation: float,
) -> GateSpeed:
    """Propagate joint distance and elapsed-time errors to average speed.

    Use the uncertainty of each difference after accounting for shared
    calibration and clock effects. Keep unbounded systematic errors separate.
    A flying gate yields an average, with no assumption of steady speed.
    """
    if not (
        all(map(isfinite, (distance_m, distance_sd_m, elapsed_sd_s, correlation)))
        and elapsed_ns > 0
        and distance_sd_m >= 0
        and elapsed_sd_s >= 0
        and -1 <= correlation <= 1
    ):
        raise ValueError("Invalid gate support or covariance")
    seconds: float = elapsed_ns * 1e-9
    velocity: float = distance_m / seconds
    timing_m: float = velocity * elapsed_sd_s
    variance: float = (distance_sd_m - timing_m * correlation) ** 2 + timing_m**2 * (
        1 - correlation**2
    )
    return GateSpeed(velocity, variance**0.5 / seconds)
