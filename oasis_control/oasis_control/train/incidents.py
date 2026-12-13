################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Configuration and incident lifetimes shared by the shadow rules."""

from __future__ import annotations

import math
from dataclasses import asdict
from dataclasses import dataclass
from dataclasses import replace
from typing import Any


# All internal clocks are Unix nanoseconds. Configuration durations use ms
MS: int = 1_000_000


@dataclass(frozen=True)
class Thresholds:
    """Provisional review thresholds. No setting commands hardware."""

    # Allow time for ROS discovery, then require fresh periodic signals
    discovery_ms: int = 3000
    stale_ms: int = 350
    # Independent observation of the existing command freshness budget
    controller_ms: int = 250
    # Idle controllers may report more slowly than active controllers
    idle_controller_ms: int = 1000
    # Allow decisions and controller reports to arrive in either order
    decision_ms: int = 300
    rejected_reports: int = 3
    # Maximum separation of a voltage snapshot and a paired current reading
    alignment_ms: int = 160
    # Maximum spacing between consecutive 10 Hz samples including jitter
    continuity_ms: int = 160
    # Ignore the sensor transient after a launch or polarity change
    settle_ms: int = 400
    # Demand, measured drive and near-zero differential magnitudes in volts
    demand_v: float = 2.0
    driven_v: float = 1.5
    low_v: float = 0.5
    low_voltage_samples: int = 2
    # Simultaneous idle bands in A RMS, including each meter's idle offset
    station_idle_a: float = 0.14
    far_idle_a: float = 0.06
    contact_pairs: int = 3
    # Require a rapid redistribution under nearly constant command
    share_window_ms: int = 200
    share_step: float = 0.15
    share_samples: int = 1
    current_drop: float = 0.40
    target_span_v: float = 0.5
    # Separate per-feeder review threshold in A RMS, not a rated trip point
    station_high_a: float = 0.45
    far_high_a: float = 0.30
    high_samples: int = 4

    def __post_init__(self) -> None:
        """Reject unusable thresholds before observing any samples."""
        for name, value in asdict(self).items():
            default: int | float = getattr(type(self), name)
            if (
                type(value) not in (int, float)
                or (isinstance(default, int) and not isinstance(value, int))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"Invalid threshold {name}")
        if max(self.share_step, self.current_drop) > 1:
            raise ValueError("Current fractions must be in (0, 1]")
        if not self.low_v < self.driven_v <= self.demand_v:
            raise ValueError("Expected low_v < driven_v <= demand_v")
        if (
            self.station_idle_a >= self.station_high_a
            or self.far_idle_a >= self.far_high_a
        ):
            raise ValueError("Idle bands must be below high current thresholds")


@dataclass(frozen=True)
class Incident:
    """An opening or closing update. Match by kind, source and detected_ns.

    onset_ns is the first evidence stamp or missed deadline. detected_ns
    and closed_ns are observer times. A missing close leaves evidence open.
    Context records the command at detection. Evidence uses named units.
    """

    kind: str
    source: str
    severity: str
    onset_ns: int
    detected_ns: int
    mode: str
    phase: str
    target_v: float
    evidence: dict[str, Any]
    closed_ns: int | None = None
    resolution: str | None = None


Key = tuple[str, str]


class Conditions:
    """Debounce distinct samples, emit once per edge and retain active state."""

    def __init__(self) -> None:
        self.now: int = 0
        self.mode: str = "unknown"
        self.phase: str = "unknown"
        self.target: float = 0.0
        self.pending: dict[Key, tuple[int, int]] = {}
        self.active: dict[Key, Incident] = {}
        self._changes: list[Incident] = []

    def check(
        self,
        kind: str,
        source: str,
        present: bool,
        onset: int,
        *,
        count: int = 1,
        severity: str = "warning",
        resolution: str = "recovered",
        **evidence: Any,
    ) -> None:
        key: Key = (kind, source)
        if not present:
            self.end(key, resolution)
            return
        if key in self.active:
            return
        first: int
        samples: int
        first, samples = self.pending.get(key, (onset, 0))
        if samples + 1 < count:
            self.pending[key] = (first, samples + 1)
            return
        self.pending.pop(key, None)
        event: Incident = Incident(
            kind,
            source,
            severity,
            first,
            self.now,
            self.mode,
            self.phase,
            self.target,
            evidence,
        )
        self.active[key] = event
        self._changes.append(event)

    def end(self, key: Key, resolution: str) -> None:
        self.pending.pop(key, None)
        event: Incident | None = self.active.pop(key, None)
        if event is not None:
            self._changes.append(
                replace(event, closed_ns=self.now, resolution=resolution)
            )

    def changes(self) -> list[Incident]:
        result: list[Incident] = self._changes
        self._changes = []
        return result
