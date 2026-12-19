################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Match independent cameras by exposure time, with immediate loss on a miss."""

from __future__ import annotations

from collections import deque

from .registration import Side


class StationGate:
    """Consume increasing Station timestamps in ns. Never coast through a miss."""

    def __init__(self) -> None:
        self.latest: int = 0
        self.samples: deque[tuple[int, Side]] = deque(maxlen=6)

    def update(self, stamp: int, side: Side | None) -> None:
        if stamp <= self.latest:
            return
        self.latest = stamp
        if side is None:
            self.samples.clear()
        else:
            self.samples.append((stamp, side))

    def match(self, exposure: int, now: int) -> Side | None:
        if not self.samples:
            return None
        # At 15 Hz allow one frame of inter-camera skew plus 33 ms jitter.
        # Budget seven frame periods for decode, inference and rendering
        stamp, side = min(self.samples, key=lambda pair: abs(pair[0] - exposure))
        if abs(stamp - exposure) > 100_000_000:
            return None
        if not all(0 <= now - t <= 466_000_000 for t in (exposure, stamp, self.latest)):
            return None
        return side
