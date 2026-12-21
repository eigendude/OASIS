################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Supplementary signed feeder readings joined before clock conversion."""

from __future__ import annotations

from collections import deque
from math import isfinite


# Each row holds local source seconds, raw Station watts and raw far watts
History = tuple[tuple[float, float, float], ...]


class RawPower:
    """Match the full time support, allowing one reader queue of skew."""

    def __init__(self) -> None:
        self.stamps: deque[int] = deque(maxlen=19)
        # Three tenths of a second at up to 60 Hz, plus one reader queue
        self.streams: tuple[dict[int, float], dict[int, float]] = ({}, {})

    def filtered(self, stamp: int) -> None:
        """Record a complete filtered pair's original nanosecond stamp."""
        if self.stamps and stamp <= self.stamps[-1]:
            self.stamps.clear()
            return
        self.stamps.append(stamp)

    def add(self, branch: int, stamp: int, power: float | None) -> None:
        """A bad or reordered raw reading invalidates this branch's support."""
        stream: dict[int, float] = self.streams[branch]
        if (
            power is None
            or not isfinite(power)
            or (stream and stamp <= next(reversed(stream)))
        ):
            stream.clear()
            return
        stream[stamp] = power
        if len(stream) > 24:
            del stream[next(iter(stream))]

    def history(self, offset: float, hz: int = 10) -> History:
        """Return only complete exact matches, in the controller clock."""
        a, b = self.streams
        count: int = support_size(hz)
        stamps: tuple[int, ...] = tuple(self.stamps)[-count:]
        if len(stamps) != count or any(s not in a or s not in b for s in stamps):
            return ()
        return tuple(
            (s // 10**9 + (s % 10**9) * 1e-9 + offset, a[s], b[s]) for s in stamps
        )


def support_size(hz: int) -> int:
    """Retain 300 ms of source time, including the endpoint samples."""
    if not 10 <= hz <= 60:
        raise ValueError("Unsupported Station meter rate")
    return 1 + (3 * hz + 9) // 10
