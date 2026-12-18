################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Short, non-renewable gaps in an already moving train's camera coverage."""

from __future__ import annotations

from collections import deque
from statistics import median

from oasis_control.train.placement import FRESH_NS
from oasis_control.train.reposition import LOAD_GAP_NS


# Total exposure age. Only the part beyond normal freshness is grace.
MAX_EXPOSURE_NS: int = 350_000_000
RECOVERY_NS: int = MAX_EXPOSURE_NS - FRESH_NS
# Bound the open departure portion of S30 to half its nominal length.
# This is a conservative study envelope, not instantaneous odometry.
OPEN_MM: float = 1920.0
SPEED_BOUND: float = 400.0
# One full lease plus 50 mm coast (above L29's upper sampling bound).
STOP_MM: float = SPEED_BOUND * FRESH_NS / 1e9 + 50.0


def open_segment(
    exit_ns: int, last_until: int, now: int, stage: int, *, fast: bool = False
) -> bool:
    """Budget travel from verified exit, including the gap and stopping."""
    exposure = last_until - FRESH_NS
    if not exit_ns or stage not in (1, 2) or not exit_ns <= exposure <= now:
        return False
    # Exit is logged on dispatch. Charge a full freshness interval
    # for the age of the image which established that exit.
    speed = 500.0 if fast else SPEED_BOUND
    stop = 50.0 + speed * FRESH_NS / 1e9 if fast else STOP_MM
    remaining = OPEN_MM - speed * (exposure - exit_ns + FRESH_NS) / 1e9
    return speed * (now - exposure) / 1e9 + stop < remaining


# Three seconds covers the shallow final rise on the approach to Station.
HISTORY_NS: int = 3_000_000_000


class CruiseProgress:
    """Exact, loaded scan pairs during steady cruise. Currents are in A."""

    def __init__(self) -> None:
        self.pairs: deque[tuple[int, float, float]] = deque()
        self.until: int = 0

    def reset(self) -> None:
        self.pairs.clear()
        self.until = 0

    def sample(self, scan: tuple[int, float, float], now: int, wall: int) -> None:
        stamp, station, far = scan
        if self.pairs and self.pairs[-1][0] == stamp:
            return
        age = wall - stamp
        if not stamp or not 0 <= age < FRESH_NS or (station <= 0.14 and far <= 0.060):
            self.reset()
            return
        if self.pairs and not 0 < stamp - self.pairs[-1][0] <= LOAD_GAP_NS:
            self.reset()
        self.until = now + FRESH_NS - age
        self.pairs.append(scan)
        while self.pairs and stamp - self.pairs[0][0] > HISTORY_NS:
            self.pairs.popleft()

    def advancing(self, stage: int, now: int) -> bool:
        # Check opposing feeder redistribution, never elapsed time or
        # common-mode load rise. The four route stages are the ordered
        # outward, far, and returning landmarks detected by Route.sample.
        if not stage or now >= self.until or len(self.pairs) < 15:
            return False
        rows = list(self.pairs)
        recent = rows[-5:]

        def share(group: list[tuple[int, float, float]]) -> float:
            return median(a / (a + b) for _, a, b in group)

        end = share(recent)
        # Reject implausible application of the route trend elsewhere.
        # L08–L12 ranged from ~0.3 near the far end to ~0.62 at Station.
        if not 0.22 <= end <= 0.70:
            return False
        # At least one meter must still be shifting across adjacent
        # half-second groups. A 3 mA change spans several native steps.
        if all(
            abs(median(v[i] for v in recent) - median(v[i] for v in rows[-10:-5]))
            < 0.003
            for i in (1, 2)
        ):
            return False
        # Approaching the far S-curve the Station channel can flatten
        # near its offset. Check a sustained descent into the recorded
        # trough and a rising far current while Station stays flat or falls.
        if stage == 3 and 0.25 <= end <= 0.31 and len(rows) >= 25:
            blocks = [rows[i - 5 : i] for i in (-20, -15, -10, -5)] + [recent]
            shares = [share(block) for block in blocks]
            if (
                shares[0] - end >= 0.02
                and shares[2] - end >= 0.01
                and all(b - a <= 0.005 for a, b in zip(shares, shares[1:]))
                and median(v[1] for v in recent) <= median(v[1] for v in blocks[0])
                and median(v[2] for v in recent) - median(v[2] for v in blocks[0])
                >= 0.012
            ):
                return True
        for start in (rows[:5], rows[-15:-10]):
            delta = end - share(start)
            # Require a sustained shift of 1.2 percentage points,
            # smaller than L12's ~0.02 rise over its last 3 s. Either
            # direction is possible near the far-end turning point.
            if (
                abs(delta) < 0.012
                or (stage < 3 and delta > 0)
                or (stage == 4 and delta < 0)
            ):
                continue
            a = median(v[1] for v in recent) - median(v[1] for v in start)
            b = median(v[2] for v in recent) - median(v[2] for v in start)
            # At least one channel must fall. Reject simultaneous
            # increases like the powered stationary L09 start.
            if min(a, b) <= -0.003 and (a - b) * delta > 0:
                return True
        return False
