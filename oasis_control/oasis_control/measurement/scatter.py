################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Sample dispersion of contiguous measurements in one operating state."""

from __future__ import annotations

from collections import deque
from math import dist
from math import isfinite
from math import sqrt


class Scatter:
    """Up to one second of distinct reports, reset on gaps and changes."""

    def __init__(self, hz: int) -> None:
        self.hz: int = hz
        self.rows: deque[tuple[float, ...]] = deque(maxlen=hz)
        self.last: float = -1
        self.setting: int | None = None

    def update(
        self, stamp: float, setting: int | None, row: tuple[float, ...]
    ) -> tuple[float, ...] | None:
        """Return sample SD in input units. No division by root sample count."""
        if not isfinite(stamp) or stamp <= self.last:
            return None
        # Break correspondence half a nominal sample beyond expected
        if setting != self.setting or stamp - self.last > 1.5 / self.hz:
            self.rows.clear()
        self.setting, self.last = setting, stamp
        if setting is None or not row or not all(map(isfinite, row)):
            self.rows.clear()
            return None
        self.rows.append(row)
        n: int = len(self.rows)
        if n < 2:
            return None
        result: list[float] = []
        # Euclidean distance from the mean, scaled for sample SD
        divisor: float = sqrt(n - 1)
        for data in zip(*self.rows, strict=True):
            center: float = sum(data) / n
            result.append(dist(data, (center,) * n) / divisor)
        return tuple(result)


def motor_label(sd_v: float | None) -> str:
    """Compact second HUD value. A zero describes repeated ADC codes only."""
    if sd_v is None or not isfinite(sd_v) or sd_v < 0:
        return ""
    if sd_v == 0:
        return "±0 mV"
    if sd_v < 0.001:
        return "±<1 mV"
    return f"±{sd_v * 1000:.0f} mV"


class MotorDisplay:
    """Rate limit the HUD only. Never carry a sample into a new SD."""

    def __init__(self) -> None:
        self.last: float = -1
        self.sent: float = -1
        self.visible: bool = False
        self.support: int = 0

    def update(self, stamp: float, sd_v: float | None) -> str | None:
        """Return a fresh label, empty for unavailable or None to skip."""
        if not isfinite(stamp) or stamp <= self.last:
            return None
        self.last = stamp
        label: str = motor_label(sd_v)
        self.support = self.support + 1 if label else 0
        # Require three consecutive supported reports after a reset.
        # At 25 Hz this avoids flashing the one-sample hole at a step.
        ready: bool = self.support >= 3
        # About three visible changes per second. Publish a blank on
        # prolonged loss and keep the consumer's one-second lease fresh.
        if not ready:
            if self.sent >= 0 and (
                not self.visible or stamp - self.sent < 0.40 + 0.04 * self.support
            ):
                return None
        elif self.visible and stamp - self.sent < 0.32:
            return None
        self.sent = stamp
        self.visible = ready
        return label if ready else ""
