################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Plan from a registered observation, never from elapsed travel alone."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.campaign import START_NS
from oasis_control.train.reposition import FORWARD


@dataclass(frozen=True)
class Departure:
    """Measured distance to the last visible column on the Station straight."""

    distance_mm: float
    allowance_mm: int
    deep: bool

    @classmethod
    def plan(
        cls,
        x: int,
        start: float,
        destination: float,
        supported: bool,
        overlap: float | None = None,
    ) -> Departure | None:
        if type(x) is not int or not 230 <= x <= 605:
            return None
        if not all(
            type(v) in (int, float) and math.isfinite(v) for v in (start, destination)
        ):
            return None
        distance: float = start - destination
        if not -140 <= destination <= -85 or not 0 < distance <= 225:
            return None
        # Near the left column the board can flicker. Require a registered
        # side plane crossing the sightline with margin for edge jitter.
        if x < 245 and not (
            type(overlap) in (int, float)
            and overlap is not None
            and 6 <= overlap <= 16
            and -30 <= start <= -20
            and 75 <= distance <= 95
        ):
            return None
        deep: bool = x > 565 or distance > 200
        # An extended start needs the lower body corners, including valid
        # camera pixels beyond the right corner. Never trust the image seam.
        if deep and (
            not supported or not 530 <= x <= 605 or not 185 <= distance <= 225
        ):
            return None
        # Allow registration and edge jitter plus scale sensitivity at the
        # assumed side plane. This is an engineering allowance, not a CI.
        return cls(distance, math.ceil(distance * 1.04 + 5), deep)

    @property
    def deadline_ns(self) -> int:
        # ~72 mm/s on approach. Plan conservatively at 50 mm/s after
        # breakaway. The independent no-start and eight-second bounds stand.
        return min(8_000_000_000, START_NS + self.allowance_mm * 20_000_000)

    def remaining_ns(self, progress: float) -> int:
        # Re-evaluate the time left after real progress, never extend the
        # original deadline. One second allows for slow local acceleration.
        return 1_000_000_000 + math.ceil(
            max(0.0, self.allowance_mm - progress) * 20_000_000
        )

    def budget(self, start: float) -> dict[str, float | str | bool]:
        return {
            "start_mm": start,
            "destination_mm": start - self.distance_mm,
            "departure_limit_mm": self.allowance_mm,
            "departure_timeout_ns": self.deadline_ns,
            "extended": self.deep,
            "launch_v": FORWARD,
            "adjustment": (
                "covered approach through launch zone"
                if self.deep
                else "direct covered departure"
            ),
        }
