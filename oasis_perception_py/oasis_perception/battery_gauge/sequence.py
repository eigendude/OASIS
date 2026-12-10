################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from collections import deque
from dataclasses import dataclass
from math import dist
from math import isfinite


@dataclass(frozen=True)
class FlashCalibration:
    """Bounds measured from sensor-stamped empty-gauge footage, in seconds."""

    # Bounds on the observed interval between successive first-bar rising edges
    min_period: float
    max_period: float

    # Lower bound on the length of either phase, allowing for sampling jitter
    min_phase: float

    def __post_init__(self) -> None:
        """Check that both phases can fit within one period."""
        bounds: tuple[float, ...] = (self.min_period, self.max_period, self.min_phase)
        if not all(isfinite(value) and value > 0 for value in bounds):
            raise ValueError("Flash bounds must be positive and finite")
        if not 2 * self.min_phase <= self.min_period <= self.max_period:
            raise ValueError("Flash phase and period bounds are inconsistent")


class GaugeSequence:
    """Confirm one visible gauge across consecutive exposures."""

    # Three independent readings at Station's nominal 15 Hz reject transients
    _CONFIRM_FRAMES: int = 3

    # A quarter second without a new exposure breaks the track
    _MAX_GAP: float = 0.25

    # Reject movement greater than half the narrower panel's width per frame
    _MAX_TRAVEL: float = 0.5

    def __init__(self, flash: FlashCalibration | None = None) -> None:
        self._flash: FlashCalibration | None = flash
        self._stamp: float | None = None
        self._last_resolved: float | None = None
        self._center: tuple[float, float] | None = None
        self._width: float = 0.0
        self._bars: int | None = None
        self._frames: int = 0
        self._phase_start: float = 0.0

        # Three consecutive rising edges bracket two complete flash periods
        self._rises: deque[float] = deque(maxlen=3)

    def _clear(self) -> None:
        self._last_resolved = None
        self._center = None
        self._bars = None
        self._frames = 0
        self._rises.clear()

    def update(
        self,
        bars: int | None,
        stamp_seconds: float,
        center: tuple[float, float] | None,
        panel_width: float = 1.0,
    ) -> int | None:
        """Return indicated percent, or None without a confirmed current reading.

        Center and width are in image pixels. A missing or ambiguous panel
        supplies None. Zero means the entire housing is registered and dark.
        """
        previous: float | None = self._stamp
        self._stamp = stamp_seconds if isfinite(stamp_seconds) else None
        if self._stamp is None or (previous is not None and self._stamp <= previous):
            self._clear()
            return None

        # An unreadable exposure supplies no phase evidence. Retain the last
        # resolved phase only while a whole on or off phase cannot fit in the
        # gap. The next publication still requires three fresh observations.
        if (
            bars is None
            and self._flash is not None
            and self._bars in (0, 1)
            and self._last_resolved is not None
            and self._stamp - self._last_resolved < self._flash.min_phase / 2
        ):
            self._frames = 0
            return None
        if (
            bars not in (0, 1, 2, 3, 4)
            or center is None
            or not all(isfinite(value) for value in center)
            or not isfinite(panel_width)
            or panel_width <= 0
        ):
            self._clear()
            return None

        # Sample at least twice per shortest measured phase to resolve a blink
        max_gap: float = self._MAX_GAP
        if bars <= 1 and self._flash is not None:
            max_gap = min(max_gap, self._flash.min_phase / 2)
        if (
            self._last_resolved is not None
            and self._stamp - self._last_resolved > max_gap
        ) or (
            self._center is not None
            and dist(self._center, center)
            > self._MAX_TRAVEL * min(self._width, panel_width)
        ):
            self._clear()
        self._last_resolved = self._stamp
        self._center, self._width = center, panel_width

        if bars != self._bars:
            self._begin_phase(bars, self._stamp)
        self._frames += 1
        if self._frames < self._CONFIRM_FRAMES:
            return None
        if bars >= 2:
            return bars * 25
        if bars == 1 and self._flash is not None:
            phase_age: float = self._stamp - self._phase_start
            if phase_age > self._flash.max_period:
                return 25
            if len(self._rises) == self._rises.maxlen and (
                phase_age <= self._flash.max_period - self._flash.min_phase
            ):
                return 0
        return None

    def _begin_phase(self, bars: int, stamp: float) -> None:
        # Missing frames and unregistered dark intervals never establish a rise
        flash: FlashCalibration | None = self._flash
        if (
            flash is None
            or self._bars not in (0, 1)
            or bars not in (0, 1)
            or stamp - self._phase_start < flash.min_phase
        ):
            self._rises.clear()
        elif bars == 1:
            if self._rises and not (
                flash.min_period <= stamp - self._rises[-1] <= flash.max_period
            ):
                self._rises.clear()
            self._rises.append(stamp)
        self._bars, self._phase_start, self._frames = bars, stamp, 0
