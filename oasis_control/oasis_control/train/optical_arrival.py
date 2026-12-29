# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Pair native and decoded direct evidence before optical correction."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

from oasis_control.train.predictive_return import Fix


Path = Literal["decoded", "native"]
Identity = tuple[int, int, int, str]


@dataclass(frozen=True)
class Observation:
    """Capture identity and processing history on one aligned timeline.

    Sensor time is a join key in its original clock. Exposure is on the
    controller timeline. Unavailable historical stages stay absent.
    """

    path: Path
    generation: int
    sensor_ns: int
    sequence: int
    calibration: str
    registration: str
    exposure_ns: int
    buffer_ns: int | None
    start_ns: int | None
    done_ns: int | None
    supervisor_ns: int
    consumed_ns: int
    position_m: float
    conditional_sd_m: float
    quality: str

    @property
    def key(self) -> Identity:
        return self.generation, self.sensor_ns, self.sequence, self.calibration

    def fix(self) -> Fix:
        times = (
            self.exposure_ns,
            self.buffer_ns,
            self.start_ns,
            self.done_ns,
            self.supervisor_ns,
            self.consumed_ns,
        )
        ordered = [t for t in times if t is not None]
        if (
            self.path not in ("decoded", "native")
            or (self.path == "native" and None in times)
            or any(type(t) is not int or t <= 0 for t in ordered)
            or ordered != sorted(ordered)
            or type(self.generation) is not int
            or self.generation < 0
            or type(self.sequence) is not int
            or self.sequence < 0
            or type(self.sensor_ns) is not int
            or self.sensor_ns <= 0
            or len(self.calibration) != 64
            or any(c not in "0123456789abcdef" for c in self.calibration)
            or not self.registration
            or self.quality != "observed"
            or not math.isfinite(self.position_m)
            or not 0 < self.conditional_sd_m < math.inf
        ):
            raise ValueError("Unsupported direct observation")
        return Fix(
            self.exposure_ns, self.consumed_ns, self.position_m, self.conditional_sd_m
        )


def innovations(
    rows: tuple[Observation, ...],
    *,
    generation: int,
    calibration: str,
    registration: str,
    through_ns: int,
    decision_ns: int,
    assimilated: frozenset[Identity] = frozenset(),
) -> tuple[Fix, ...]:
    """Use the first consumed representation of a physical exposure once.

    Caller selects one calibrated camera epoch and retains excluded rows
    for audit. Missing older exposures require rollback and a new prior.
    """
    if (
        type(through_ns) is not int
        or type(decision_ns) is not int
        or not 0 < through_ns <= decision_ns
    ):
        raise ValueError("Invalid optical watermark")
    seen: dict[Identity, Fix] = {}
    for row in sorted(
        (r for r in rows if r.consumed_ns <= decision_ns), key=lambda r: r.consumed_ns
    ):
        if (row.generation, row.calibration, row.registration) != (
            generation,
            calibration,
            registration,
        ):
            raise ValueError("Camera epoch mismatch")
        if row.key in assimilated or row.quality != "observed":
            continue
        fix = row.fix()
        if fix.exposure_ns <= through_ns:
            raise ValueError("Optical rollback required")
        prior = seen.setdefault(row.key, fix)
        if prior.exposure_ns != fix.exposure_ns:
            raise ValueError("Inconsistent exposure clock")
    ordered = sorted(seen, key=lambda k: k[1])
    if any(
        a[2] >= b[2] or seen[a].exposure_ns >= seen[b].exposure_ns
        for a, b in zip(ordered, ordered[1:])
    ):
        raise ValueError("Conflicting source identity")
    return tuple(seen[key] for key in ordered)
