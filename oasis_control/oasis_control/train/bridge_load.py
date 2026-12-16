################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Independent feeder evidence and a voltage-referenced start window."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from oasis_control.train.reposition import LOAD_GAP_NS
from oasis_control.train.reposition import PROGRESS_MM


# Six Phase 2D uphill starts resolved 5 mm within 400 ms of 2.0 V
# measured. Include one scan period and one camera deadline. The
# independent absolute deadline covers a ramp that never gets there.
EFFECTIVE_V: float = 2.0
WINDOW_NS: int = 750_000_000
# R08 (covered, opposite heading to those six returns) first resolved
# 3 mm after 791 ms. Add one delivery deadline. Never extend the
# independent 3.4 s guard or use a late exposure for live driving.
COVERED_NS: int = 1_050_000_000
PROGRESS_NS: int = 500_000_000


def profile() -> str:
    return (
        f"measured {EFFECTIVE_V} window {WINDOW_NS} covered {COVERED_NS} progress {PROGRESS_MM} "
        f"moving {PROGRESS_NS} gap {LOAD_GAP_NS} rms-log hardware-faults"
    )


@dataclass
class Feeder:
    """Record both channels independently, including the time of each peak."""

    stamp: int = 0
    current: float = 0.0
    peak: float = 0.0
    peak_ns: int = 0
    first: int = 0
    count: int = 0

    def sample(self, stamp: int, current: float, *, sparse: bool = False) -> str:
        if self.stamp and not 0 < stamp - self.stamp <= (
            350_000_000 if sparse else LOAD_GAP_NS
        ):
            return "meter_discontinuity"
        self.stamp = stamp
        self.current = current
        self.first = self.first or stamp
        self.count += 1
        if current > self.peak:
            self.peak = current
            self.peak_ns = stamp
        return ""

    def report(self) -> dict[str, Any]:
        return {
            "scan_ns": self.stamp,
            "rms_a": self.current,
            "peak_a": self.peak,
            "peak_ns": self.peak_ns,
            "scans": self.count,
            "span_ms": (self.stamp - self.first) / 1e6,
        }
