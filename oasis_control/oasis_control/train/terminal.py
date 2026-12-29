# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Joint endpoint comparisons for a single decision epoch, without I/O."""

from __future__ import annotations

import math
from dataclasses import dataclass


def relative_variance(a: float, b: float, cross: float) -> float:
    """Variance of rear minus goal (or final minus initial), in m².

    Supply the two marginal variances and their covariance on one datum.
    Omit this calculation for unknown systematic error. A common mode
    already included on both diagonals must also appear in cross.
    """
    if not 0 <= a < math.inf or not 0 <= b < math.inf:
        raise ValueError("Invalid marginal variance")
    limit: float = math.sqrt(a) * math.sqrt(b)
    if not math.isfinite(cross) or abs(cross) > limit + math.ulp(limit):
        raise ValueError("Inconsistent endpoint covariance")
    return max(0.0, math.fsum((a, b, -cross, -cross)))


@dataclass(frozen=True)
class Comparison:
    """Equal-weight paired scenarios for one maneuver versus the alternative.

    Errors use the same signed axis in metres in each pair. rms_m and
    tail_m describe the candidate. tail_m is the nearest-rank 95th
    percentile of absolute error in the supplied scenarios. gain_m2 is
    the smallest expected reduction of squared error over one unknown
    common additive error in the supplied closed interval. No confidence
    or physical containment is implied.
    """

    rms_m: float
    tail_m: float
    gain_m2: float


def compare(
    baseline: tuple[float, ...],
    candidate: tuple[float, ...],
    shared_m: float,
) -> Comparison:
    """Compare aligned joint scenarios. Include each shared effect once.

    For a shared error b, (h+b)² − (m+b)² is affine in b. Minimize the
    mean over b in [−shared_m, shared_m], without varying b across draws.
    Each pair may already contain correlated vehicle and goal errors.
    """
    n: int = len(candidate)
    if not n or n != len(baseline) or not 0 <= shared_m < math.inf:
        raise ValueError("Missing paired support or invalid shared bound")
    if not all(map(math.isfinite, baseline + candidate)):
        raise ValueError("Unresolved endpoint")
    differences: tuple[float, ...] = tuple(
        h - m for h, m in zip(baseline, candidate, strict=True)
    )
    raw: float = math.fsum(
        d * (h + m) for d, h, m in zip(differences, baseline, candidate, strict=True)
    )
    # Quantile index is ceil(0.95 n) − 1
    index: int = n - n // 20 - 1
    result: Comparison = Comparison(
        math.hypot(*candidate) / math.sqrt(n),
        sorted(map(abs, candidate))[index],
        (raw - 2 * shared_m * abs(math.fsum(differences))) / n,
    )
    if not math.isfinite(result.gain_m2):
        raise ValueError("Nonfinite endpoint risk")
    return result
