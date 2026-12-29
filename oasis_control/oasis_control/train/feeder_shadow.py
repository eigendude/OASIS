# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Versioned offline feeder counterfactuals, never an operational input."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from oasis_control.train.reachability import Interval


SCHEMA: str = "ACS37800-IRMS-uQ16-shadow/1"


@dataclass(frozen=True)
class Report:
    """Preserve both the scan and the witnessed decision path, in wall ns.

    A filtered indication has no register of its own. Missing member
    stamps denote an unresolved window. Publication is insufficient to
    prove availability. The aperture belongs to each underlying reading.
    """

    scan_ns: int
    published_ns: int | None
    received_ns: int | None
    evaluated_ns: int | None
    integration_ns: int | None
    members_ns: tuple[int, ...] | None
    word20: int | None
    legacy_a: float | None
    filtered: bool
    schema: str = SCHEMA

    def __post_init__(self) -> None:
        """Refuse incompatible scales, code provenance and membership."""
        if self.schema != SCHEMA or self.scan_ns <= 0:
            raise ValueError("Unsupported report")
        if self.integration_ns is not None and self.integration_ns <= 0:
            raise ValueError("Invalid integration time")
        m = self.members_ns
        if m is not None and (
            not m
            or m[-1] != self.scan_ns
            or m[0] <= 0
            or tuple(sorted(set(m))) != m
            or (not self.filtered and len(m) != 1)
        ):
            raise ValueError("Invalid report membership")
        if self.legacy_a is not None and (
            not isfinite(self.legacy_a)
            or self.legacy_a < 0
            or self.legacy_a > 32767 * 35.7 / 32768
        ):
            raise ValueError("Unsupported legacy indication")
        if self.word20 is not None:
            if self.filtered or not 0 <= self.word20 < 2**32:
                raise ValueError("Only raw register provenance is valid")
            field = self.word20 >> 16
            if field >= 32768 or (
                self.legacy_a is not None
                and abs(self.legacy_a - field * 35.7 / 32768) > 1e-10
            ):
                raise ValueError("Unverified upper range or inconsistent scales")

    def q16_a(self) -> float | None:
        """Keep a missing indication missing even with a diagnostic word."""
        if self.legacy_a is None:
            return None
        return (
            self.legacy_a / 2
            if self.word20 is None
            else (self.word20 >> 16) * 35.7 / 65536
        )

    def available(self, decision_ns: int) -> bool:
        """Require actual receipt and previous processing by this deadline."""
        p = self.published_ns
        r = self.received_ns
        e = self.evaluated_ns
        return (
            self.legacy_a is not None
            and r is not None
            and e is not None
            and self.scan_ns <= r <= e <= decision_ns
            and (p is None or self.scan_ns <= p <= r)
        )


def translated(y_a: float, shift_a: float) -> Interval:
    """RMS range after a constant signed shift with unknown waveform.

    For a single window use the reverse triangle inequality. For a mean
    of RMS values, convexity also gives mean(abs(y-d)) >= abs(mean(y)-d).
    A change of gain, noise, clipping or overcurrent action is outside
    this conditional model. The sign of travel never determines mean.
    """
    if not isfinite(y_a) or y_a < 0 or not isfinite(shift_a):
        raise ValueError("Invalid magnitude or shift")
    d = abs(shift_a)
    return Interval(abs(y_a - d), y_a + d)


def physical(
    y_a: float, bias_abs_a: float, gain: Interval, residual_cap_a: float
) -> Interval:
    """Conditional outer range given an RMS error cap and gain limits.

    Use an actual cap or a stated scenario. An open-load standard deviation
    alone cannot serve as a deterministic bound. No signed mean is assumed.
    """
    if gain.lo <= 0 or not all(
        isfinite(x) and x >= 0 for x in (y_a, bias_abs_a, residual_cap_a)
    ):
        raise ValueError("Invalid conditional physical range")
    d = bias_abs_a + residual_cap_a
    return Interval(max(0.0, y_a - d) / gain.hi, (y_a + d) / gain.lo)
