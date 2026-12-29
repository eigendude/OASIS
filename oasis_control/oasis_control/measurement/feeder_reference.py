# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

"""Offline bipolar DC comparisons. No source, device or protection interface."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import product
from math import isfinite
from math import sqrt
from typing import Iterable


@dataclass(frozen=True)
class Span:
    """Extrema for supplied scenarios, never a confidence statement."""

    low: float
    high: float

    def __post_init__(self) -> None:
        """Require finite ordered endpoints."""
        if not isfinite(self.low) or not isfinite(self.high) or self.low > self.high:
            raise ValueError("Invalid interval")

    def ends(self) -> tuple[float, float]:
        return self.low, self.high


def meter_span(
    readings: Iterable[float],
    fraction: float,
    counts: int,
    resolution: float,
    stability: float = 0.0,
) -> Span:
    """Envelope all displayed values. No averaging down of instrument error."""
    data: list[float] = list(readings)
    if (
        not data
        or not all(map(isfinite, [*data, fraction, resolution, stability]))
        or resolution <= 0
        or not 0 <= fraction < 1
        or type(counts) is not int
        or counts < 0
        or stability < 0
    ):
        raise ValueError("Invalid readings or meter specification")
    fixed: float = counts * resolution + stability
    return Span(
        min(x - fraction * abs(x) for x in data) - fixed,
        max(x + fraction * abs(x) for x in data) + fixed,
    )


@dataclass(frozen=True)
class Plateau:
    """Signed reference A, signed mean ADC counts and mean squared RMS counts."""

    reference: Span
    signed: Span
    square: Span

    def __post_init__(self) -> None:
        """Require a realizable nonnegative squared indication."""
        if self.square.low < 0:
            raise ValueError("Negative second moment")


@dataclass(frozen=True)
class Slopes:
    """Empirical channel coefficients for a balanced reversal test."""

    signed_per_amp: Span
    offset_counts: Span
    rms_per_amp: Span
    rms_to_signed: Span | None


def reversal(positive: Plateau, negative: Plateau, zero_square: Span) -> Slopes:
    """Estimate the intercept and slopes under a common additive second moment.

    Weight by the opposite current magnitude to cancel the linear term
    even for unequal applied currents. Enclose all values in the supplied
    spans. The bound is deliberately conservative for shared systematics.
    """
    if (
        positive.reference.low <= 0
        or negative.reference.high >= 0
        or zero_square.low < 0
    ):
        raise ValueError("Independent references must bracket zero")
    p: Span = positive.reference
    n: Span = Span(-negative.reference.high, -negative.reference.low)
    g: list[float] = []
    offsets: list[float] = []
    for a, b, u, v in product(
        p.ends(), n.ends(), positive.signed.ends(), negative.signed.ends()
    ):
        g.append((u - v) / (a + b))
        offsets.append((b * u + a * v) / (a + b))
    # The weighted mean is monotone in the weight. Bound the divisor
    # separately so interior current values cannot escape the envelope.
    moments: list[float] = [
        (b * x + a * y) / (a + b) - z
        for a, b, x, y, z in product(
            p.ends(),
            n.ends(),
            positive.square.ends(),
            negative.square.ends(),
            zero_square.ends(),
        )
    ]
    if max(moments) < 0:
        raise ValueError("No feasible fixed second moment")
    rms: Span = Span(
        sqrt(max(0.0, min(moments)) / (p.high * n.high)),
        sqrt(max(moments) / (p.low * n.low)),
    )
    ratio: Span | None = None
    if min(g) > 0 or max(g) < 0:
        ratio = Span(rms.low / max(map(abs, g)), rms.high / min(map(abs, g)))
    return Slopes(Span(min(g), max(g)), Span(min(offsets), max(offsets)), rms, ratio)


def crossing(
    indicated: float, mean_fraction: float, offset: float, residual: float, gain: float
) -> float:
    """First rising crossing for fixed signed mean/RMS and a steady aperture.

    All currents are in A on the hypothesized common scale. Returns zero
    when the idle indication already reaches the selected level.
    """
    if (
        not all(map(isfinite, [indicated, mean_fraction, offset, residual, gain]))
        or abs(mean_fraction) > 1
        or gain <= 0
        or residual < 0
        or indicated <= 0
    ):
        raise ValueError("Invalid measurement model")
    delta: float = indicated**2 - residual**2 - offset**2
    if delta <= 0:
        return 0.0
    cross: float = offset * mean_fraction
    return (sqrt(delta + cross * cross) - cross) / gain


def two_wire_load(
    connected: Iterable[float],
    shorted: Iterable[float],
    *,
    variation_ohm: float,
) -> Span:
    """10040N, 400.0 ohm range. Preserve two reading errors and load changes."""
    load: list[float] = list(connected)
    short: list[float] = list(shorted)
    if not all(0 <= x < 400 for x in load + short):
        raise ValueError("Use unsigned readings from the 400 ohm range")
    observed: Span = meter_span(load, 0.012, 4, 0.1, variation_ohm)
    leads: Span = meter_span(short, 0.012, 4, 0.1)
    corrected: Span = Span(observed.low - leads.high, observed.high - leads.low)
    if corrected.low <= 0:
        raise ValueError("Unresolved limiting resistance")
    return corrected


def load_current(
    volts: Iterable[float],
    load_ohm: Span,
    *,
    variation_v: float,
    input_ohm: float = 7.8e6,
) -> Span:
    """Magnitude through a common return with the 10040N across the load.

    Positive drops only on the 4.000 V DC range. Direction is separately
    established by inspection. The meter input resistance is nominal.
    """
    samples: list[float] = list(volts)
    if (
        not all(0.4 <= v < 4 for v in samples)
        or not isfinite(input_ohm)
        or input_ohm <= 0
        or load_ohm.low <= 0
    ):
        raise ValueError("Invalid range, load or meter input")
    drop: Span = meter_span(samples, 0.012, 2, 0.001, variation_v)
    if drop.low <= 0:
        raise ValueError("Unresolved voltage drop")
    return Span(
        drop.low * (1 / load_ohm.high + 1 / input_ohm),
        drop.high * (1 / load_ohm.low + 1 / input_ohm),
    )
