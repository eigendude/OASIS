# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline forward model of Station tap observations, independent of traction."""
from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.programmed import programmed
from oasis_drivers.mcu.rail_scan import RailScan


def fraction(count: int) -> float:
    """Signed fast PWM duty from a decoded D5 count in [-255, 255]."""
    if type(count) is not int or abs(count) > 255:
        raise ValueError("Bad signed PWM count")
    # OC0B is disconnected at digital endpoints. Interior high time
    # includes the matching tick in a 256-tick period
    return math.copysign((abs(count) + 1) / 256, count) if count else 0.0


@dataclass(frozen=True)
class Readback:
    """One joined acquisition. Times are estimated Station wall ns.

    Preserve the complete snapshot with the parent measurement.
    available_ns is the first proven controller availability, which may
    be unknown. A snapshot alone supplies only a bridge receipt.
    """

    source_ns: int
    bridge_ns: int
    available_ns: int | None
    reverse: bool
    count: int
    blue_ns: tuple[int, ...]
    green_ns: tuple[int, ...]

    def visible(self, decision_ns: int) -> bool:
        return self.available_ns is not None and self.available_ns <= decision_ns


def decode(raw: tuple[int, ...], available_ns: int | None) -> Readback:
    """Check ADC packet and Timer0 before exposing either tap or direction."""
    if any(type(v) is not int or not 0 <= v <= 0xFFFFFFFF for v in raw):
        raise ValueError("Bad unsigned snapshot")
    scan: RailScan | None = RailScan.from_snapshot(raw)
    if scan is None or max(raw[1], raw[3]) >= 1_000_000:
        raise ValueError("Bad rail snapshot")
    stamp: int = (raw[0] * 1_000_000 + raw[1]) * 1000
    bridge: int = (raw[2] * 1_000_000 + raw[3]) * 1000
    if (
        stamp <= 0
        or bridge < stamp
        or (
            available_ns is not None
            and (type(available_ns) is not int or available_ns < bridge)
        )
    ):
        raise ValueError("Impossible rail timeline")
    # Invert ScanClock.midpoint_age. First retained sample about 120 us
    # from each mux start. Its center lies 4.5 conversion periods later.
    # Start timestamps, not the measured pair span, set the tap spacing.
    blue: tuple[int, ...] = tuple(
        stamp + (104 * i - 468 - scan.separation_us // 2) * 1000 for i in range(10)
    )
    green: tuple[int, ...] = tuple(t + scan.separation_us * 1000 for t in blue)
    if green[-1] > bridge:
        raise ValueError("Incomplete scan at receipt")
    return Readback(
        stamp,
        bridge,
        available_ns,
        bool(raw[9] & 0x1000),
        programmed(raw[9], raw[10]),
        blue,
        green,
    )


@dataclass(frozen=True)
class Step:
    """Bridge average from a prescribed actuation time, signed in V.

    supply_v is the estimated VIN at this step. efficiency is an explicit
    transfer sensitivity in [0,1], excluding the sensor poles.
    """

    time_ns: int
    count: int
    supply_v: float
    efficiency: float = 1.0

    def average(self) -> float:
        if (
            type(self.time_ns) is not int
            or not 0 < self.supply_v < math.inf
            or not 0 <= self.efficiency <= 1
        ):
            raise ValueError("Invalid actuator step")
        return fraction(self.count) * self.supply_v * self.efficiency


@dataclass(frozen=True)
class Taps:
    """A3 and A4 predicted ADC codes in order, with calibrated V per code."""

    blue: tuple[int, ...]
    green: tuple[int, ...]
    scale: tuple[float, float]

    def difference(self) -> float | None:
        """Signed differential volts before display zero band. Reject clips."""
        if max(self.blue + self.green) >= 1023:
            return None
        return (sum(self.green) * self.scale[1] - sum(self.blue) * self.scale[0]) / 10


def predict_taps(
    scan: Readback,
    steps: tuple[Step, ...],
    scale: tuple[float, float],
    *,
    rise_s: tuple[float, float],
    fall_s: tuple[float, float],
    initial_v: tuple[float, float] = (0.0, 0.0),
) -> Taps:
    """Predict a scan from a held initial state before the first transition.

    All pairs are A3 (reverse) then A4 (forward). Supply positive effective
    time constants in seconds and calibrated V per code. This duty-averaged
    envelope excludes subcycle ripple and unknown common-mode offsets.
    Never apply it to measured volts or to motor drive.
    """
    for pair in (rise_s, fall_s, scale):
        if len(pair) != 2 or not all(0 < v < math.inf for v in pair):
            raise ValueError("Invalid tap calibration")
    if len(initial_v) != 2 or not all(0 <= v < math.inf for v in initial_v):
        raise ValueError("Invalid initial condition")
    if any(a.time_ns >= b.time_ns for a, b in zip(steps, steps[1:])):
        raise ValueError("Unordered drive history")

    def channel(i: int, times: tuple[int, ...]) -> tuple[int, ...]:
        codes: list[int] = []
        value: float = initial_v[i]
        target: float = value
        j: int = 0
        now: int = min(steps[0].time_ns, times[0]) if steps else times[0]

        def advance(t: int) -> float:
            tau: float = rise_s[i] if target > value else fall_s[i]
            return target + (value - target) * math.exp(-(t - now) * 1e-9 / tau)

        for stamp in times:
            while j < len(steps) and steps[j].time_ns <= stamp:
                value = advance(steps[j].time_ns)
                now = steps[j].time_ns
                target = max(0.0, steps[j].average() * (1 if i else -1))
                j += 1
            value = advance(stamp)
            now = stamp
            codes.append(min(1023, max(0, math.floor(value / scale[i] + 0.5))))
        return tuple(codes)

    return Taps(channel(0, scan.blue_ns), channel(1, scan.green_ns), scale)
