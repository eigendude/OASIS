################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station divider parameters and normalization of electrical observations."""

from __future__ import annotations

import math
import struct
from collections.abc import Iterable
from dataclasses import dataclass
from statistics import correlation
from statistics import median
from typing import Any

from oasis_drivers.hardware.station_meter import BANKS
from oasis_drivers.hardware.station_meter import verified_scan


# Duty cycle per volt calibrated from measured 7.00 V. Under load at 7.00 V,
# in the current train configuration, the voltage sags to around 6.7 V.
MOTOR_DUTY_CYCLE_PER_VOLT: float = 0.020527

# Existing Station telemetry zero band, in indicated differential volts
MOTOR_VOLTAGE_ZERO_EPSILON: float = 0.05

# A3 blue and A4 green rail dividers in kΩ, source then ground
MOTOR_VOLTAGE_A_R1: float = 17.80
MOTOR_VOLTAGE_A_R2: float = 9.84
MOTOR_VOLTAGE_B_R1: float = 17.78
MOTOR_VOLTAGE_B_R2: float = 9.89


# One differential state for the measured A4 and A3 rise/fall poles.
# Historical logs serialize their own tau. This is the unloaded tap RC,
# independent of motor response and controller qualification deadlines.
FORWARD_RISE: float = 0.00577
FORWARD_FALL: float = 0.00564
REVERSE_RISE: float = 0.00628
REVERSE_FALL: float = 0.00615
RAIL_TAU: float = (FORWARD_RISE + FORWARD_FALL + REVERSE_RISE + REVERSE_FALL) / 4


def bridge_count(volts: float) -> int:
    """Predicted D5 count from request magnitude through Float32 and truncation."""
    duty: float = abs(volts) * MOTOR_DUTY_CYCLE_PER_VOLT
    if not math.isfinite(duty) or duty > 1:
        raise ValueError("Invalid voltage")
    count: int = int(struct.unpack("<f", struct.pack("<f", duty))[0] * 1023)
    if count > 255:
        raise ValueError("Duty exceeds the Uno motor field")
    return count


def center_mv(count: int) -> int:
    """Center an offline comparison in a count bin. Zero means no drive."""
    if type(count) is not int or not 0 <= count <= 255:
        raise ValueError("Expected unsigned eight-bit PWM")
    return (
        round((count + 0.5) * 1000 / (1023 * MOTOR_DUTY_CYCLE_PER_VOLT)) if count else 0
    )


def tap_volts(sample: dict[str, Any]) -> float | None:
    """Voltage at the ADC input. Full scale cannot identify the supply."""
    value: float = sample["analog_value"]
    reference: float = sample["reference_voltage"]
    if not all(
        type(v) in (float, int) and math.isfinite(v) for v in (value, reference)
    ):
        return None
    return value * reference if 0 <= value < 1 and reference > 0 else None


@dataclass(frozen=True)
class Meter:
    stamp_ns: int
    rms_a: float
    rms_v: float
    active_w: float
    overcurrent: bool
    mux: int
    epoch_ns: int
    sequence: int
    filtered: bool

    @classmethod
    def parse(cls, row: dict[str, Any]) -> Meter:
        if (
            row.get("contract") != 3
            or row.get("words_present") is not True
            or type(row.get("filtered")) is not bool
            or type(row.get("epoch_ns")) is not int
            or row["epoch_ns"] <= 0
            or type(row.get("sequence")) is not int
            or row["sequence"] <= 0
            or row.get("verified_scan") != verified_scan(row["sequence"])
            or row.get("filter_length") != 3
            or row.get("filter_count") not in ((1, 2, 3) if row["filtered"] else (1,))
            or type(row.get("fault_word")) is not int
            or not 0 <= row["fault_word"] < 2**32
            or type(row.get("active_power_word")) is not int
            or not 0 <= row["active_power_word"] < 2**32
            or type(row.get("voltage_current_word")) is not int
            or not 0 <= row["voltage_current_word"] < 2**31
        ):
            raise ValueError("Expected valid PowerMeterV3 evidence")
        bank: tuple[int, ...] = (
            row.get("mux_channel", -1),
            row.get("range_amperes", -1),
            *row.get("bank", ()),
        )
        if (
            bank not in BANKS
            or row["header"].get("frame_id") != f"power_meter_{BANKS.index(bank)}"
        ):
            raise ValueError("Unknown PowerMeterV3 board")
        stamp: dict[str, int] = row["header"]["stamp"]
        sec: int = stamp["sec"]
        ns: int = stamp["nanosec"]
        if (
            type(sec) is not int
            or type(ns) is not int
            or sec < 0
            or not 0 <= ns < 10**9
            or not (sec or ns)
        ):
            raise ValueError("Missing meter timestamp")
        if row["status"] != 0 or type(row["overcurrent"]) is not bool:
            raise ValueError("Invalid meter status")
        for key in ("current", "voltage", "power"):
            value: float = row[key]
            if (
                type(value) not in (float, int)
                or not math.isfinite(value)
                or (value < 0 and key != "power")
            ):
                raise ValueError(f"Invalid meter {key}")
        return cls(
            sec * 10**9 + ns,
            row["current"],
            row["voltage"],
            row["power"],
            row["overcurrent"] or bool(row["fault_word"] & 2),
            bank[0],
            row["epoch_ns"],
            row["sequence"],
            row["filtered"],
        )


@dataclass(frozen=True)
class Pair:
    station: Meter
    far: Meter

    def __post_init__(self) -> None:
        """Only readings from the same ADC acquisition are comparable."""
        if (
            self.station.mux != BANKS[0][0]
            or self.far.mux != BANKS[1][0]
            or self.station.stamp_ns != self.far.stamp_ns
            or self.station.epoch_ns != self.far.epoch_ns
            or self.station.sequence != self.far.sequence
            or self.station.filtered != self.far.filtered
        ):
            raise ValueError("Mismatched meter stamps")

    def share(self, station_idle_a: float, far_idle_a: float) -> float | None:
        """Relative magnitude index above the measured idle band."""
        a: float = self.station.rms_a
        b: float = self.far.rms_a
        if not all(math.isfinite(x) and x >= 0 for x in (station_idle_a, far_idle_a)):
            raise ValueError("Invalid idle band")
        if (
            (a <= station_idle_a and b <= far_idle_a)
            or self.station.overcurrent
            or self.far.overcurrent
        ):
            return None
        return a / (a + b)


def paired(station: Iterable[Meter], far: Iterable[Meter]) -> list[Pair]:
    """Order a closed recording by source time. Exclude ambiguous duplicates."""

    def unique(samples: Iterable[Meter]) -> dict[int, Meter]:
        index: dict[int, Meter] = {}
        repeated: set[int] = set()
        for meter in samples:
            key: int = meter.stamp_ns
            if key in index:
                repeated.add(key)
            index[key] = meter
        for key in repeated:
            del index[key]
        return index

    a, b = unique(station), unique(far)
    return [Pair(a[t], b[t]) for t in sorted(a.keys() & b.keys())]


def fingerprint(
    pairs: list[Pair],
    start_ns: int,
    end_ns: int,
    bins: int,
    station_idle_a: float,
    far_idle_a: float,
) -> list[float | None]:
    """Median share in equal elapsed-time bins between witnessed landmarks."""
    if bins < 2 or end_ns <= start_ns:
        raise ValueError("Invalid reference span")
    buckets: list[list[float]] = [[] for _ in range(bins)]
    for pair in pairs:
        stamp: int = pair.station.stamp_ns
        if start_ns <= stamp < end_ns:
            share: float | None = pair.share(station_idle_a, far_idle_a)
            if share is not None:
                buckets[(stamp - start_ns) * bins // (end_ns - start_ns)].append(share)
    return [median(group) if group else None for group in buckets]


def similarity(
    a: list[float | None], b: list[float | None]
) -> tuple[int, float | None]:
    """Number of common bins and Pearson correlation on independent passes."""
    x: list[float] = []
    y: list[float] = []
    for u, v in zip(a, b, strict=True):
        if u is not None and v is not None:
            x.append(u)
            y.append(v)
    if len(x) < 3 or len(set(x)) < 2 or len(set(y)) < 2:
        return len(x), None
    return len(x), correlation(x, y)
