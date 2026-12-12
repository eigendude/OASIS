################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""ROS-independent train passage timing and exclusive command lease."""

from dataclasses import dataclass
from math import isfinite
from typing import Optional


@dataclass(frozen=True)
class Passage:
    """Confirmed passage; timestamps and durations are in seconds."""

    # First missing frame and first subsequent visible frame
    entry: float
    exit: float

    # Seconds between successive entry edges; unknown on the first pass
    lap_seconds: Optional[float]

    @property
    def occlusion_seconds(self) -> float:
        return self.exit - self.entry

    def gate_speed(self, effective_length_m: float) -> Optional[float]:
        """Mean m/s across the calibrated detection interval."""
        if effective_length_m <= 0.0:
            return None
        return effective_length_m / self.occlusion_seconds

    def lap_speed(self, loop_length_m: float) -> Optional[float]:
        """Mean m/s around a measured loop."""
        if loop_length_m <= 0.0 or self.lap_seconds is None:
            return None
        return loop_length_m / self.lap_seconds


class PassageDetector:
    """Debounce visibility without moving edge times to confirmation frames."""

    def __init__(self, confirm_frames: int = 2) -> None:
        if confirm_frames < 1:
            raise ValueError("confirm_frames must be positive")
        self._confirm_frames: int = confirm_frames
        self.reset()

    def reset(self) -> None:
        self._stable: Optional[bool] = None
        self._candidate: Optional[bool] = None
        self._count: int = 0
        self._candidate_time: float = 0.0
        self._last_time: Optional[float] = None
        self._entry: Optional[float] = None
        self._previous_entry: Optional[float] = None

    @property
    def clear(self) -> bool:
        return self._stable is True and self._candidate is True

    def start_run(self) -> None:
        """Discard previous lap history while preserving the clear baseline."""
        if not self.clear:
            raise ValueError("A study must start with a clear gate")
        self._entry = None
        self._previous_entry = None

    def update(self, visible: bool, stamp: float) -> Optional[Passage]:
        """Consume a time-ordered detector publication; return a complete pass."""
        if not isfinite(stamp):
            return None
        if self._last_time is not None and stamp <= self._last_time:
            return None
        self._last_time = stamp
        if visible != self._candidate:
            self._candidate = visible
            self._candidate_time = stamp
            self._count = 1
        else:
            self._count = min(self._count + 1, self._confirm_frames)
        if self._count < self._confirm_frames or self._stable == visible:
            return None

        previous: Optional[bool] = self._stable
        self._stable = visible
        edge: float = self._candidate_time
        if previous is True and not visible:
            self._entry = edge
        elif visible and self._entry is not None:
            entry: float = self._entry
            self._entry = None
            lap: Optional[float] = (
                None if self._previous_entry is None else entry - self._previous_entry
            )
            self._previous_entry = entry
            return Passage(entry, edge, lap)
        return None


class MotorStudyLease:
    """One explicitly armed publisher; expiry never implicitly re-arms it."""

    def __init__(self, timeout: float) -> None:
        self._timeout: float = timeout
        self.active: bool = False
        self._deadline: float = 0.0
        self._last_stamp: int = 0
        self._publisher: Optional[bytes] = None

    def arm(self, now: float, wall_ns: int) -> bool:
        if self.active:
            return False
        self.active = True
        self._deadline = now + self._timeout
        self._last_stamp = wall_ns
        self._publisher = None
        return True

    def expired(self, now: float) -> bool:
        return self.active and now >= self._deadline

    def disarm(self) -> bool:
        was_active: bool = self.active
        self.active = False
        self._publisher = None
        return was_active

    def accept(
        self, now: float, wall_ns: int, stamp: int, publisher: bytes
    ) -> bool:
        age: float = (wall_ns - stamp) * 1e-9
        if (
            not self.active
            or self.expired(now)
            or stamp <= self._last_stamp
            or not -self._timeout < age < self._timeout
            or (self._publisher is not None and self._publisher != publisher)
        ):
            return False
        self._publisher = publisher
        self._last_stamp = stamp
        self._deadline = now + self._timeout - max(age, 0.0)
        return True
