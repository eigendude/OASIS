# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline zero evidence and conditional RMS translations for paired feeders."""
from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from math import sqrt

from oasis_control.train.feeder_epoch import Contract
from oasis_control.train.feeder_epoch import Observation
from oasis_control.train.feeder_epoch import State
from oasis_control.train.reachability import Interval


@dataclass(frozen=True)
class ZeroEvidence:
    """An independently witnessed open interval, on one monotonic clock.

    Source identifies the immutable acquisition. Both endpoints are included
    in scans_ns. The producer owns the gap limit in ns and the acceptance
    decision. Each signed residual interval in A belongs to the active words
    on that sensor, in contract order. Bounds need independent justification.
    """

    source: str
    contract: Contract
    scans_ns: tuple[int, ...]
    gap_limit_ns: int
    available_ns: int
    open_confirmed: bool
    accepted: bool
    residual_a: tuple[Interval, Interval]

    def inspect(self, observations: tuple[Observation, ...], now_ns: int) -> State:
        """Audit a later observation without repairing any failed acquisition."""
        state: State = self.contract.inspect(observations, now_ns)
        if state not in (State.ORIGINAL, State.VOLATILE):
            return state
        if (
            not self.source
            or not self.accepted
            or not self.open_confirmed
            or len(self.residual_a) != 2
            or len(self.scans_ns) < 2
            or self.gap_limit_ns <= 0
            or self.scans_ns[0] <= 0
        ):
            return State.INCOMPLETE
        if (
            self.scans_ns[-1] > self.available_ns
            or self.available_ns >= observations[0].scan_ns
            or any(
                not 0 < end - start <= self.gap_limit_ns
                for start, end in zip(self.scans_ns, self.scans_ns[1:])
            )
        ):
            return State.STALE
        return state


def rms_range(
    rms_a: float, shift_a: Interval, *, mean_a: Interval | None = None
) -> Interval:
    """Extrema for a signed translation on one unchanged RMS window.

    Supply mean_a only with the same samples, weights and calibration as
    rms_a. An instantaneous signed reading or direction is insufficient.
    Without that support use the entire feasible mean range. These are
    marginal bounds, with no claim of joint attainability across windows.
    """
    if not isfinite(rms_a) or rms_a < 0:
        raise ValueError("Expected a finite nonnegative norm")
    means: Interval = mean_a if mean_a is not None else Interval(-rms_a, rms_a)
    if means.lo < -rms_a or means.hi > rms_a:
        raise ValueError("Inconsistent mean and norm")

    # The squared norm is affine in the mean and convex in the shift.
    # At either mean endpoint also test its closest feasible zero.
    def squared(m: float, d: float) -> float:
        return (rms_a - abs(m)) * (rms_a + abs(m)) + (m + d) ** 2

    values: list[float] = [
        squared(m, d)
        for m in (means.lo, means.hi)
        for d in (shift_a.lo, shift_a.hi, max(shift_a.lo, min(-m, shift_a.hi)))
    ]
    return Interval(sqrt(min(values)), sqrt(max(values)))
