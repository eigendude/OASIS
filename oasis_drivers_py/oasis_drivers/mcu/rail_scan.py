################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Station ADC extension to Telemetrix's variable-length analog batch."""

import struct
from collections.abc import Sequence
from dataclasses import dataclass


@dataclass(frozen=True)
class RailScan:
    """One pair of independently averaged taps with a common time origin."""

    start_us: int
    separation_us: int
    age_us: int
    reference: int
    output: int
    taps: tuple[tuple[int, ...], tuple[int, ...]]
    timer: int

    @classmethod
    def decode(cls, data: Sequence[int]) -> "RailScan | None":
        if len(data) != 32 or data[:2] != [0xA1, 10]:
            return None
        start, dt, age, ref, state, *rest = struct.unpack(">I13H", bytes(data[2:]))
        if not 1100 <= dt < age <= 10000 or ref > 1023:
            return None
        scan = cls(
            start, dt, age, ref, state, (tuple(rest[:4]), tuple(rest[4:8])), rest[8]
        )
        for total, lo, hi, span in scan.taps:
            if not (
                0 <= lo <= hi <= 1023
                and 9 * lo + hi <= total <= lo + 9 * hi
                and 1100 <= span <= 1300
            ):
                return None
        if dt < scan.taps[0][3] or age - dt < scan.taps[1][3]:
            return None
        return scan

    def value(self, pin: int, raw: int) -> float | None:
        """Cross-check the redundant rounded average, preserving clipping."""
        total, _, peak, _ = self.taps[pin - 3]
        if raw != (1023 if peak == 1023 else (total + 5) // 10):
            return None
        return 1023.0 if peak == 1023 else total / 10

    def midpoint_age(self, wire_bytes: int) -> int:
        # First aperture ~120 us after start plus 4.5 conversion periods.
        # Include UART serialization. USB and executor lag are additional.
        return (
            self.age_us
            - self.separation_us // 2
            - 588
            + round(wire_bytes * 10_000_000 / 115200)
        )


class ScanClock:
    """Track recent minimum transit time across micros() rollover."""

    def __init__(self) -> None:
        self.anchor: tuple[int, int] | None = None

    def estimate(self, scan: RailScan, received_us: int, wire_bytes: int) -> int:
        latest: int = received_us - scan.midpoint_age(wire_bytes)
        if self.anchor is not None:
            start, stamp = self.anchor
            elapsed: int = (scan.start_us - start) & 0xFFFFFFFF
            # Bound drift from the independent Uno oscillator. Never date
            # a batch later than receipt minus acquisition and wire time.
            if elapsed < 1_000_000 and stamp + elapsed <= latest:
                return stamp + elapsed
        self.anchor = (scan.start_us, latest)
        return latest
