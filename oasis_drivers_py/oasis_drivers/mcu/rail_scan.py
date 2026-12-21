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

import math
import struct
from collections.abc import Sequence
from dataclasses import dataclass


# ATmega328/P datasheet table 32-11, typical TUE at 4 V, 200 kHz.
# Also used for A1 images which did not transmit the profile.
TYPICAL_LSB: int = 2


def _valid_squares(total: int, lo: int, hi: int, squares: int) -> bool:
    # Remove one of each extremum. For the remaining eight integers,
    # equalize to minimize squares or pack against the ends to maximize.
    if lo == hi:
        return squares == 10 * lo**2
    remaining: int = total - lo - hi
    middle, extra = divmod(remaining, 8)
    minimum: int = (8 - extra) * middle**2 + extra * (middle + 1) ** 2
    full, tail = divmod(remaining - 8 * lo, hi - lo)
    maximum: int = full * hi**2 + (8 - full) * lo**2 + tail * (2 * lo + tail)
    # Each code and its square have identical parity
    return minimum <= squares - lo**2 - hi**2 <= maximum and (squares - total) % 2 == 0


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
    # A2 appends typical ADC error (codes) and the two sums of squares
    moments: tuple[int, ...] = ()

    def snapshot(self, stamp_us: int, received_us: int) -> list[int]:
        return [
            *divmod(stamp_us, 1_000_000),
            *divmod(received_us, 1_000_000),
            self.start_us,
            self.separation_us,
            self.age_us,
            10,
            self.reference,
            self.output,
            self.timer,
            *self.taps[0],
            *self.taps[1],
            *self.moments,
        ]

    @classmethod
    def from_snapshot(cls, raw: tuple[int, ...]) -> "RailScan | None":
        if len(raw) not in (19, 22) or raw[7] != 10:
            return None
        try:
            packet: bytes = struct.pack(
                ">I13H", *raw[4:7], *raw[8:10], *raw[11:19], raw[10]
            )
            if len(raw) == 19:
                return cls.decode([0xA1, 10, *packet])
            return cls.decode(
                [
                    0xA2,
                    10,
                    *packet,
                    raw[19],
                    *raw[20].to_bytes(3, "big"),
                    *raw[21].to_bytes(3, "big"),
                ]
            )
        except (struct.error, OverflowError):
            return None

    @property
    def typical_lsb(self) -> int:
        return self.moments[0] if self.moments else TYPICAL_LSB

    def spread(self, tap: int) -> float | None:
        """Population SD in codes over the retained apertures, including PWM."""
        if not self.moments:
            return None
        return math.sqrt(10 * self.moments[tap + 1] - self.taps[tap][0] ** 2) / 10

    @classmethod
    def decode(cls, data: Sequence[int]) -> "RailScan | None":
        moments: tuple[int, ...] = ()
        if len(data) == 39 and tuple(data[:2]) == (0xA2, 10):
            if data[32] != TYPICAL_LSB:
                return None
            moments = (
                data[32],
                int.from_bytes(data[33:36], "big"),
                int.from_bytes(data[36:39], "big"),
            )
        elif len(data) != 32 or tuple(data[:2]) != (0xA1, 10):
            return None
        start, dt, age, ref, state, *rest = struct.unpack(">I13H", bytes(data[2:32]))
        if not 1100 <= dt < age <= 10000 or ref > 1023:
            return None
        scan = cls(
            start,
            dt,
            age,
            ref,
            state,
            (tuple(rest[:4]), tuple(rest[4:8])),
            rest[8],
            moments,
        )
        for index, (total, lo, hi, span) in enumerate(scan.taps):
            if not (
                0 <= lo <= hi <= 1023
                and 9 * lo + hi <= total <= lo + 9 * hi
                and 1100 <= span <= 1300
                and (not moments or _valid_squares(total, lo, hi, moments[index + 1]))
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
