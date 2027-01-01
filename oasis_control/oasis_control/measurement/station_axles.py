# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Stationary wheel evidence for a seated Motor 01, without motion authority."""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import permutations


@dataclass(frozen=True)
class Axles:
    """Right hub, adjacent hub and panel estimate along T0 X, in mm."""

    right_mm: float
    other_mm: float
    panel_mm: float


def pair(
    candidates_mm: tuple[float, ...],
    panel_mm: float | None,
    reference_pitch_mm: float,
) -> Axles | None:
    """Check a same-exposure panel and two independent projected hub proposals.

    X increases left. Reject aliases beyond half the 8 mm alignment pitch.
    This only disambiguates which features to inspect. It supplies neither
    absolute uncertainty nor equivalence for a different motor installation.
    """
    if (
        panel_mm is None
        or not math.isfinite(panel_mm)
        or not math.isfinite(reference_pitch_mm)
        or reference_pitch_mm <= 0
        or any(not math.isfinite(c) for c in candidates_mm)
    ):
        return None
    matches = [
        Axles(x, y, panel_mm)
        for x, y in permutations(candidates_mm, 2)
        if y > x
        and abs(x - panel_mm) < 4.0
        and abs((y - x) - reference_pitch_mm) < 4.0
        and abs(y - (panel_mm + reference_pitch_mm)) < 4.0
    ]
    return matches[0] if len(matches) == 1 else None
