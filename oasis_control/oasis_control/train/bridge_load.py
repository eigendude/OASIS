################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Per-feeder RMS protection for the registered bridge approach."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from oasis_control.train import topics
from oasis_control.train.reposition import LOAD_COUNT
from oasis_control.train.reposition import LOAD_GAP_NS
from oasis_control.train.reposition import LOAD_LIMIT
from oasis_control.train.reposition import PROGRESS_MM


# Six loaded uphill returns peaked at 454.7 / 168.5 mA. The stalled
# return rose through 509.5 / 203.4 to 534.2 / 207.0 mA. These are
# experimental RMS thresholds for the bridge, not device ratings.
WARNING = (0.45, 0.18)
# Allow the observed amplitude for brief surges. The stall is identified
# by time under load and camera displacement before either peak bound.
PEAK = (0.55, 0.21)
SPAN_NS = 300_000_000
STILL_SCANS = 3


def profile() -> str:
    return (
        f"station {WARNING[0]} {PEAK[0]} far {WARNING[1]} {PEAK[1]} "
        f"still {STILL_SCANS} sustained {LOAD_COUNT} {SPAN_NS} "
        f"progress {PROGRESS_MM} gap {LOAD_GAP_NS}"
    )


@dataclass
class Feeder:
    """One independent channel. Duration spans observed source stamps only."""

    topic: str
    stamp: int = 0
    current: float = 0.0
    peak: float = 0.0
    first: int = 0
    count: int = 0
    origin: float = 0.0
    travel: float = 0.0
    longest: int = 0
    trip: str = ""

    def sample(self, stamp: int, current: float, bridge: bool, position: float) -> bool:
        channel = topics.METERS.index(self.topic)
        warning = WARNING[channel] if bridge else LOAD_LIMIT[self.topic]
        ceiling = PEAK[channel] if bridge else warning
        if self.stamp and not 0 < stamp - self.stamp <= LOAD_GAP_NS:
            self.trip = "meter_discontinuity"
            return True
        self.stamp = stamp
        self.current = current
        self.peak = max(self.peak, current)
        if current < warning:
            self.count = self.first = 0
            self.travel = 0.0
            return False
        if not self.count:
            self.first = stamp
            self.origin = position
        self.count += 1
        self.travel = position - self.origin
        span = stamp - self.first
        self.longest = max(self.longest, span)
        if current >= ceiling:
            self.trip = "peak"
        elif self.count >= STILL_SCANS and self.travel < PROGRESS_MM:
            self.trip = "high_load_no_progress"
        elif self.count >= LOAD_COUNT or span >= SPAN_NS:
            self.trip = "sustained_load"
        return bool(self.trip)

    def report(self) -> dict[str, Any]:
        return {
            "scan_ns": self.stamp,
            "rms_a": self.current,
            "peak_a": self.peak,
            "high_scans": self.count,
            "high_ms": (self.stamp - self.first) / 1e6 if self.count else 0.0,
            "longest_ms": self.longest / 1e6,
            "progress_mm": self.travel,
            "trip": self.trip or None,
        }
