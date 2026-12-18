################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Score ordered approach windows by exposure, independent of actuation."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass

from oasis_control.train.placement import FRESH_NS
from oasis_control.train.placement import MIN_FRAMES
from oasis_control.train.placement import STABLE_NS


@dataclass(frozen=True)
class Exposure:
    """Detector and rail on one original image. None means no evidence.

    stamp_ns is the camera time. visible is the validated detector result.
    front_px is the calibrated leading platform x, increasing to the right.
    """

    stamp_ns: int
    visible: bool | None
    front_px: int | None
    flow_from_ns: int = 0
    flow_px: float | None = None
    flow_count: int = 0


def witnessed_edge(window: Iterable[Exposure]) -> int | None:
    """Rescore one independently identified approach, including late arrivals.

    Require the same clear to covered transition as the live lap. Sort by
    camera time, never by callback or publication time. Missing data cannot
    substitute for a transition or a moving platform.
    """
    ordered = sorted(window, key=lambda item: item.stamp_ns)
    if any(a.stamp_ns >= b.stamp_ns for a, b in zip(ordered, ordered[1:])):
        return None
    for i in range(1, len(ordered) - MIN_FRAMES + 1):
        previous = ordered[i - 1]
        sample = ordered[i]
        if previous.visible is not True or sample.visible is not False:
            continue
        # A later clear within an earlier occlusion cannot establish
        # the leading edge of this same approach (L11, fourth return).
        if any(row.visible is False for row in ordered[:i]):
            return None
        group = ordered[i - 1 : i + MIN_FRAMES]
        if not all(x.visible is False for x in group[1:]):
            continue
        if sample.front_px is None or not 245 <= sample.front_px <= 460:
            continue
        if (
            not 0 < sample.stamp_ns - previous.stamp_ns < FRESH_NS
            or not STABLE_NS <= group[-1].stamp_ns - sample.stamp_ns < FRESH_NS
        ):
            continue
        # Successive rail positions must advance left at a plausible
        # image speed and clear at least the live 25 px motion minimum.
        # At the optical handoff the last rail point can be outside
        # tracking range. Require two directly measured advances plus
        # the same adjacent-frame optical evidence as the live client.
        if len(group) == 4:
            p, q, r, s = group
            if (
                p.front_px is not None
                and q.front_px is not None
                and r.front_px is not None
                and s.front_px is None
                and 0 < p.front_px - q.front_px <= 50
                and 0 < q.front_px - r.front_px <= 50
                and p.front_px - r.front_px >= 25
                and r.front_px <= 380
                and s.flow_from_ns == r.stamp_ns
                and s.flow_count >= 5
                and s.flow_px is not None
                and -50 <= s.flow_px <= -1
            ):
                return sample.stamp_ns
        if all(
            p.front_px is not None
            and q.front_px is not None
            and 0 < p.front_px - q.front_px <= 50
            for p, q in zip(group, group[1:])
        ):
            last = group[-1].front_px
            if (
                previous.front_px is not None
                and last is not None
                and previous.front_px - last >= 25
            ):
                return sample.stamp_ns
    return None


class Streak:
    """Never bridge an unknown physical passage with a two-lap interval."""

    def __init__(self) -> None:
        self.count = 0
        self.previous = 0

    def append(self, stamp_ns: int | None) -> int | None:
        if stamp_ns is None:
            self.count = self.previous = 0
            return None
        if stamp_ns <= self.previous:
            raise ValueError("Repeated or reversed edge")
        interval = stamp_ns - self.previous if self.previous else None
        self.count += 1
        self.previous = stamp_ns
        return interval
