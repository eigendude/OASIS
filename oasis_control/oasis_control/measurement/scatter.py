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
        for data in zip(*self.rows, strict=True):
            center: float = sum(data) / n
            result.append(sqrt(sum((x - center) ** 2 for x in data) / (n - 1)))
        return tuple(result)
