################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Physical voltage references and the stability of single-batch evidence."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from math import fsum
from math import sqrt


@dataclass(frozen=True)
class Plateau:
    """Joint support of indicated volts and ratio, with no accuracy claim.

    Slopes use source seconds. Ratio statistics are scaled back to volts at
    the window mean supply. Omission is a sensitivity, never a standard error.
    """

    mean_v: float
    sd_v: float
    slope_v_s: float
    normalized_sd_v: float
    normalized_slope_v_s: float
    omission_v: float
    span_s: float
    contrast_v: float
    normalized_contrast_v: float
    supply_contrast_v: float


# Source s, differential V, indicated supply V and omission sensitivity V
Point = tuple[float, float, float, float]


def plateau(rows: Iterable[Point]) -> Plateau:
    """Fit both paths on identical paired epochs, preserving common gain."""
    t, v, supply, influence = zip(*rows, strict=True)
    n: int = len(t)
    origin: float = fsum(t) / n
    dt: tuple[float, ...] = tuple(x - origin for x in t)
    ss: float = fsum(x * x for x in dt)
    level: float = fsum(supply) / n
    normalized: tuple[float, ...] = tuple(x / y * level for x, y in zip(v, supply))

    def fit(data: tuple[float, ...]) -> tuple[float, float, float]:
        center: float = fsum(data) / n
        residual: tuple[float, ...] = tuple(x - center for x in data)
        sd: float = sqrt(fsum(x * x for x in residual) / (n - 1))
        return center, sd, fsum(a * b for a, b in zip(dt, residual)) / ss

    def contrast(data: tuple[float, ...]) -> float:
        # Disjoint outer thirds distinguish a persistent level change
        # from a large fitted derivative driven by one endpoint
        width: int = n // 3
        return (fsum(data[-width:]) - fsum(data[:width])) / width

    mean_v, sd, slope = fit(v)
    _, ratio_sd, ratio_slope = fit(normalized)
    # Allow one omitted code on EACH tap in EVERY batch in the same
    # direction. Shared errors do not shrink with repeated observations
    return Plateau(
        mean_v,
        sd,
        slope,
        ratio_sd,
        ratio_slope,
        fsum(influence) / n,
        t[-1] - t[0],
        contrast(v),
        contrast(normalized),
        contrast(supply) * mean_v / level,
    )
