# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Descriptive comparisons only. No grants, commands or electrical settings."""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Iterable
from dataclasses import dataclass
from math import isfinite
from statistics import covariance
from statistics import fmean

from oasis_control.measurement.feeder import IRMS


@dataclass(frozen=True)
class Consist:
    """Declared powered units in train order and rolling configuration."""

    motors: tuple[str, ...]
    vehicle: str
    wagons: int
    # Identity of the loading, wheel and pickup configuration
    load: str
    calibration: str

    def known(self) -> bool:
        return bool(
            self.vehicle
            and self.load
            and self.calibration
            and self.wagons >= 0
            and self.motors
            and all(self.motors)
            and len(set(self.motors)) == len(self.motors)
        )


@dataclass(frozen=True)
class Passage:
    """One supported window. Signed timer count encodes direction."""

    session: int
    train: Consist
    pwm: int
    section: int
    curvature_per_m: float
    grade: float
    velocity_m_s: float
    acceleration_m_s2: float
    # Mean indicated branch RMS A and total signed W, over the same pairs
    load: tuple[float, float, float]
    irms: str

    def valid(self) -> bool:
        return (
            self.irms == IRMS
            and self.train.known()
            and self.session > 0
            and 0 < abs(self.pwm) <= 255
            and self.section >= 0
            and min(self.load[:2]) >= 0
            and all(
                map(
                    isfinite,
                    (
                        self.curvature_per_m,
                        self.grade,
                        self.velocity_m_s,
                        self.acceleration_m_s2,
                        *self.load,
                    ),
                )
            )
        )


@dataclass(frozen=True)
class Reference:
    """Equal weight per session. Scatter is between sessions, not error of a mean."""

    sessions: tuple[int, ...]
    mean: tuple[float, ...]
    covariance: tuple[tuple[float, ...], ...]


def reference(
    query: Passage,
    history: Iterable[Passage],
    *,
    speed_radius_m_s: float,
    acceleration_radius_m_s2: float,
) -> Reference | None:
    """Compare only overlapping support. Never infer motor count from load."""
    if not query.valid() or not all(
        isfinite(x) and x >= 0 for x in (speed_radius_m_s, acceleration_radius_m_s2)
    ):
        return None
    groups: dict[int, list[tuple[float, float, float]]] = defaultdict(list)
    for p in history:
        if (
            p.session != query.session
            and p.train == query.train
            and p.pwm == query.pwm
            and p.section == query.section
            and p.grade == query.grade
            and p.curvature_per_m == query.curvature_per_m
            and p.valid()
            and abs(p.velocity_m_s - query.velocity_m_s) <= speed_radius_m_s
            and abs(p.acceleration_m_s2 - query.acceleration_m_s2)
            <= acceleration_radius_m_s2
        ):
            groups[p.session].append(p.load)
    # At least two different sessions are needed for sample covariance
    if len(groups) < 2:
        return None
    means: list[tuple[float, ...]] = [
        tuple(map(fmean, zip(*values))) for values in groups.values()
    ]
    columns: list[tuple[float, ...]] = list(zip(*means))
    return Reference(
        tuple(groups),
        tuple(map(fmean, columns)),
        tuple(tuple(covariance(a, b) for b in columns) for a in columns),
    )


@dataclass(frozen=True)
class MotionFix:
    """Exposure ns and delivery ns, unwrapped body position and speed in SI."""

    observed_ns: int
    delivered_ns: int
    position_m: float
    speed_m_s: float
    # Caller-supplied allowances include shared registration and clock effects
    position_allowance_m: float
    speed_allowance_m_s: float
    identity: str
    direct: bool


def motion_context(
    fixes: list[MotionFix],
    *,
    now_ns: int,
    max_gap_ns: int,
    span_ns: int,
    still_m: float,
    slow_m_s: float,
    signed_w: float,
    power_allowance_w: float,
) -> str:
    """Describe body movement only, independent of the HUD and of motor health."""
    if (
        not fixes
        or not fixes[0].identity
        or min(max_gap_ns, span_ns) <= 0
        or not isfinite(signed_w)
        or not all(
            isfinite(x) and x >= 0 for x in (still_m, slow_m_s, power_allowance_w)
        )
    ):
        return "unknown"
    last: MotionFix = fixes[-1]
    if (
        now_ns - last.observed_ns > max_gap_ns
        or last.observed_ns - fixes[0].observed_ns < span_ns
    ):
        return "unknown"
    for i, f in enumerate(fixes):
        if (
            not f.direct
            or f.identity != last.identity
            or not 0 < f.observed_ns <= f.delivered_ns <= now_ns
            or (i and not 0 < f.observed_ns - fixes[i - 1].observed_ns <= max_gap_ns)
            or min(f.position_allowance_m, f.speed_allowance_m_s) < 0
            or not all(
                map(
                    isfinite,
                    (
                        f.position_m,
                        f.speed_m_s,
                        f.position_allowance_m,
                        f.speed_allowance_m_s,
                    ),
                )
            )
        ):
            return "unknown"
    # No cancellation or averaging down of common errors
    extent: float = max(f.position_m + f.position_allowance_m for f in fixes) - min(
        f.position_m - f.position_allowance_m for f in fixes
    )
    travel: float = (
        abs(last.position_m - fixes[0].position_m)
        - last.position_allowance_m
        - fixes[0].position_allowance_m
    )
    if travel > still_m and abs(last.speed_m_s) - last.speed_allowance_m_s > slow_m_s:
        return "body moving"
    if extent > still_m or any(
        abs(f.speed_m_s) + f.speed_allowance_m_s > slow_m_s for f in fixes
    ):
        return "unknown"
    if signed_w > power_allowance_w:
        return "loaded without progress"
    if signed_w < -power_allowance_w:
        return "possible pickup loss"
    return "stationary, load unresolved"
