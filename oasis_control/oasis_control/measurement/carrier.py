# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Exact first-order observation of a rectangular carrier on one tap."""

from __future__ import annotations

import math
from dataclasses import dataclass


def _advance(v: float, target: float, ns: int, pole_s: float) -> float:
    # 1e-9 converts elapsed integer nanoseconds to seconds
    return v - (target - v) * math.expm1(-ns * 1e-9 / pole_s)


@dataclass(frozen=True)
class Carrier:
    """Unipolar PWM hypothesis, high first in each period.

    period_ns is one positive cycle and high_ns its active part in
    [0, period_ns]. phase_ns is the elapsed cycle time at the start of
    this segment, in [0, period_ns). high_v is the positive driven
    amplitude in V. The inactive level is zero. tau_s is a positive
    linear sensor time constant in seconds, independent of motor load.
    """

    period_ns: int
    high_ns: int
    phase_ns: int
    high_v: float
    tau_s: float

    def __post_init__(self) -> None:
        """Reject inconsistent phase, pole and drive scales."""
        if not (
            all(type(v) is int for v in (self.period_ns, self.high_ns, self.phase_ns))
            and 0 <= self.phase_ns < self.period_ns
            and 0 <= self.high_ns <= self.period_ns
            and 0 < self.high_v < math.inf
            and 0 < self.tau_s < math.inf
        ):
            raise ValueError("Invalid carrier or tap")

    def periodic_v(self, phase_ns: int) -> float:
        """Periodic steady solution at a cycle offset, modulo the period."""
        if type(phase_ns) is not int:
            raise ValueError("Expected integer nanoseconds")
        if self.high_ns in (0, self.period_ns):
            return self.high_v if self.high_ns else 0.0
        # Solve the high then low recurrence at the end of a high pulse.
        # The homogeneous part decays by exp(-period / tau) per period.
        peak: float = _advance(0, self.high_v, self.high_ns, self.tau_s) / _advance(
            0, 1, self.period_ns, self.tau_s
        )
        trough: float = _advance(peak, 0, self.period_ns - self.high_ns, self.tau_s)
        offset: int = phase_ns % self.period_ns
        if offset <= self.high_ns:
            return _advance(trough, self.high_v, offset, self.tau_s)
        return _advance(peak, 0, offset - self.high_ns, self.tau_s)

    def voltage(self, initial_v: float, elapsed_ns: int) -> float:
        """Propagate a nonnegative tap voltage for any number of cycles."""
        if not (
            type(elapsed_ns) is int and elapsed_ns >= 0 and 0 <= initial_v < math.inf
        ):
            raise ValueError("Invalid initial voltage or interval")
        if elapsed_ns == 0:
            return initial_v
        # Subtracting the periodic solution leaves a pure exponential
        error: float = initial_v - self.periodic_v(self.phase_ns)
        return max(
            0.0,
            self.periodic_v(self.phase_ns + elapsed_ns)
            + error * math.exp(-elapsed_ns * 1e-9 / self.tau_s),
        )

    def mean_input(self, elapsed_ns: int) -> float:
        """Physical applied mean over a positive interval, in volts."""
        if type(elapsed_ns) is not int or elapsed_ns <= 0:
            raise ValueError("Expected a positive duration")
        cycles, offset = divmod(self.phase_ns + elapsed_ns, self.period_ns)
        active: int = (
            cycles * self.high_ns
            + min(offset, self.high_ns)
            - min(self.phase_ns, self.high_ns)
        )
        return self.high_v * (active / elapsed_ns)
