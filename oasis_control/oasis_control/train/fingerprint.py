################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline alignment against a witnessed circuit. Never authorizes output."""

from __future__ import annotations

from dataclasses import dataclass
from math import exp
from math import isfinite
from statistics import median


# Five 10 Hz pairs per reference bin suppress the switching ripple.
BIN: float = 0.5
# Match the paired-meter discontinuity guard in the lap observer, in seconds.
MAX_GAP: float = 0.16


@dataclass(frozen=True)
class Scan:
    """A same-stamp current pair plus recent traction feedback."""

    # Seconds since first board visibility. Negative samples precede departure.
    seconds: float
    # Station and far feeder RMS readings in A, each independently nonnegative
    station: float
    far: float
    # Signed, filtered differential voltage in V
    voltage: float

    @property
    def loaded(self) -> bool:
        # Reject idle offsets and measurements outside the cruise envelope
        return (
            all(
                isfinite(x)
                for x in (self.seconds, self.station, self.far, self.voltage)
            )
            and 0 <= self.station < 0.45
            and 0 <= self.far < 0.30
            and (self.station > 0.14 or self.far > 0.060)
            and 1.5 <= self.voltage <= 3.0
        )

    @property
    def share(self) -> float | None:
        return self.station / (self.station + self.far) if self.loaded else None


@dataclass(frozen=True)
class Progress:
    """Estimated fraction of reference time to reentry, never track length."""

    # Median and central 80 percent of model weight, unitless fractions [0,1]
    mid: float
    lo: float
    hi: float


def template(samples: list[Scan], duration: float) -> list[Scan]:
    """Build a reference only from uninterrupted loaded scans between landmarks."""
    if not isfinite(duration) or not 15 <= duration <= 85:
        raise ValueError("Missing return landmark or invalid circuit time")
    points: list[Scan] = [s for s in samples if 0 <= s.seconds <= duration]
    if (
        not points
        or points[0].seconds > MAX_GAP
        or duration - points[-1].seconds > MAX_GAP
        or any(not s.loaded for s in points)
        or any(
            not 0 < b.seconds - a.seconds <= MAX_GAP for a, b in zip(points, points[1:])
        )
    ):
        raise ValueError("Incomplete reference coverage")
    bins: int = round(duration / BIN)
    result: list[Scan] = []
    for i in range(bins):
        chunk: list[Scan] = [
            s
            for s in points
            if i * duration / bins <= s.seconds < (i + 1) * duration / bins
        ]
        result.append(
            Scan(
                (i + 0.5) * duration / bins,
                median(s.station for s in chunk),
                median(s.far for s in chunk),
                median(s.voltage for s in chunk),
            )
        )
    return result


class Alignment:
    """Forward-only filter for review. Stop estimating on loss of evidence."""

    def __init__(self, reference: list[Scan]) -> None:
        if len(reference) < 2 or not all(x.loaded for x in reference):
            raise ValueError("Need a loaded route template")
        self.reference: list[Scan] = list(reference)
        self.weights: list[float] = [1.0] + [0.0] * (len(reference) - 1)
        self.last: float | None = None
        self.updated: float | None = None
        self.lost: bool = False
        self.progress: Progress | None = None

    def update(self, s: Scan) -> Progress | None:
        if self.lost or s.seconds < 0:
            return None
        if (
            not s.loaded
            or (self.last is None and s.seconds > MAX_GAP)
            or (self.last is not None and not 0 < s.seconds - self.last <= MAX_GAP)
        ):
            self.lost = True
            return None
        self.last = s.seconds
        # One update per half second avoids treating held values as independent
        if self.updated is not None and int(self.updated / BIN) == int(s.seconds / BIN):
            return self.progress
        new: list[float] = []
        for i, r in enumerate(self.reference):
            prior: float = self.weights[i]
            if self.updated is not None:
                # Stay, advance one bin or two. Nominal speed is most likely.
                prior = 0.20 * self.weights[i]
                if i:
                    prior += 0.60 * self.weights[i - 1]
                if i >= 2:
                    prior += 0.20 * self.weights[i - 2]
            new.append(prior * self.similarity(s, r))
        self.updated = s.seconds
        total: float = sum(new)
        if total <= 0:
            self.lost = True
            return None
        self.weights = [w / total for w in new]
        self.progress = Progress(
            self.quantile(0.5), self.quantile(0.1), self.quantile(0.9)
        )
        return self.progress

    @staticmethod
    def similarity(s: Scan, r: Scan) -> float:
        # Broad scales in A and V. Downweight the ratio because it shares
        # both channels with the current terms. Cap single-scan leverage.
        a, b = s.share, r.share
        if a is None or b is None:
            return 0.0
        loss: float = (
            ((s.station - r.station) / 0.03) ** 2
            + ((s.far - r.far) / 0.04) ** 2
            + 0.5 * ((a - b) / 0.09) ** 2
            + ((s.voltage - r.voltage) / 0.15) ** 2
        )
        return exp(-0.5 * min(loss, 10.0))

    def quantile(self, q: float) -> float:
        total: float = 0.0
        for i, weight in enumerate(self.weights):
            total += weight
            if total >= q:
                return (i + 0.5) / len(self.weights)
        return 1.0
