################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read original Station exports and compare co-observed cues with local motion."""

from __future__ import annotations

from dataclasses import dataclass

from oasis_control.train.observations import Channel
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View


@dataclass(frozen=True)
class Exposure:
    ns: int
    callback: int
    rear: float | None
    clear: bool | None


def crossings(frames: list[Exposure]) -> list[int]:
    """Reconstruct registered rear edges in exposure order from a closed clip."""
    pose: Pose = Pose()
    channel: Channel[View] = Channel()
    edges: list[int] = []
    base: int = min((f.ns for f in frames), default=0)
    # A closed recording has no live memory or delivery deadline
    for f in sorted(frames, key=lambda f: f.ns):
        now: float = (f.callback - base) / 1e9
        sample: Sample[View] = Sample(
            (f.ns - base) / 1e9, now, now, View(f.rear, f.clear)
        )
        if channel.accept(sample, now, float("inf")):
            edge: float | None = pose.observe(sample)
            if edge is not None:
                edges.append(base + round(edge * 1e9))
    return edges
