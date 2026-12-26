################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded handoff of rewindable optical states and confirmed inputs."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State
from oasis_control.train.prediction import Scenario


Covariance = tuple[float, float, float]


@dataclass(frozen=True)
class Fix:
    """One upstream posterior, keyed by camera and original exposure ns.

    Sequence increases on replacement or retraction (state None). Clocks
    must be joined before entry. Covariance is ss, sv, vv in SI units.
    Shared registration allowance in metres stays outside conditional P.
    """

    camera: str
    exposure: int
    received: int
    generation: int
    sequence: int
    state: State | None
    covariance: Covariance
    shared_m: float
    provisional: bool = False
    state_ns: int | None = None

    @property
    def epoch(self) -> int:
        """Posterior time, defaulting to exposure for raw observations."""
        return self.exposure if self.state_ns is None else self.state_ns

    def __post_init__(self) -> None:
        """Check clock order and conditional covariance."""
        ss, sv, vv = self.covariance
        if not (
            self.camera
            and self.exposure <= self.epoch <= self.received
            and self.sequence >= 0
            and min(ss, vv, self.shared_m) >= 0
            and all(map(math.isfinite, (*self.covariance, self.shared_m)))
            and ss * vv >= sv * sv
        ):
            raise ValueError("invalid optical evidence")


@dataclass(frozen=True)
class Interval:
    """Half-open joined firmware interval in ns, None for missing support.

    Use only evidence already received at decision. Bound uncertain edges
    separately, splitting the timeline at every transition or loss.
    """

    start: int
    end: int
    value: Input | None


@dataclass(frozen=True)
class Forecast:
    """State at application, exposure age at decision and conditional SI P."""

    fix: Fix
    state: State
    age_s: float
    covariance: Covariance
    application: int

    @property
    def propagation_s(self) -> float:
        """Additional transport from the state epoch, including future hold."""
        return (self.application - self.fix.epoch) * 1e-9

    @property
    def application_age_s(self) -> float:
        """Age of the original observation at anticipated application."""
        return (self.application - self.fix.exposure) * 1e-9

    @property
    def history_s(self) -> float:
        """Confirmed duration from the posterior epoch through decision."""
        return (round(self.age_s * 1e9) - (self.fix.epoch - self.fix.exposure)) * 1e-9

    @property
    def delay_s(self) -> float:
        """Anticipated future application delay only."""
        return (self.application - self.fix.exposure - round(self.age_s * 1e9)) * 1e-9


class Unsupported(ValueError):
    """No defensible forward recommendation from this input."""


class Observer:
    """Keep one posterior per source key. Do not fuse overlapping estimates."""

    def __init__(self, capacity: int, max_age_s: float, acceleration_sd: float) -> None:
        if not (
            capacity > 0
            and 0 < max_age_s < math.inf
            and 0 <= acceleration_sd < math.inf
        ):
            raise ValueError("invalid prediction budget")
        self.capacity: int = capacity
        self.max_age_s: float = max_age_s
        self.acceleration_sd: float = acceleration_sd
        self.rows: dict[tuple[int, str], Fix] = {}
        self.generation: int = 0
        self.floor: int = -1

    def reset(self, generation: int = 0) -> None:
        self.rows.clear()
        self.floor = -1
        self.generation = generation

    def update(self, fix: Fix) -> bool:
        """Accept out-of-order deliveries. Retain tombstones against replay."""
        if fix.generation < self.generation:
            return False
        if fix.generation > self.generation:
            self.reset(fix.generation)
        key: tuple[int, str] = (fix.exposure, fix.camera)
        old: Fix | None = self.rows.get(key)
        if fix.exposure <= self.floor:
            return False
        if old is not None:
            if fix.sequence == old.sequence and fix != old:
                raise Unsupported("conflicting optical copies")
            if fix.sequence <= old.sequence or (
                fix.provisional and not old.provisional
            ):
                return False
        self.rows[key] = fix
        if len(self.rows) > self.capacity:
            self.floor = min(self.rows)[0]
            self.rows = {k: r for k, r in self.rows.items() if k[0] > self.floor}
        return key in self.rows

    def predict(
        self,
        plant: Plant,
        now: int,
        application: int,
        history: tuple[Interval, ...],
        hold: Input,
    ) -> Forecast:
        """Transport the newest eligible optical state to a proposed edge.

        Supply contiguous confirmed history through now. Future hold is
        explicitly assumed. Never fill a missing past span with demand.
        """
        if (
            not 0 <= application - now <= self.max_age_s * 1e9
            or len(history) > self.capacity
        ):
            raise Unsupported("prediction budget")
        fix: Fix | None = max(
            (
                r
                for r in self.rows.values()
                if r.received <= now and r.state is not None
            ),
            key=lambda r: (r.exposure, not r.provisional, r.camera),
            default=None,
        )
        if fix is None or fix.state is None:
            raise Unsupported("no optical state")
        return propagate(
            plant,
            fix,
            now,
            application,
            history,
            hold,
            max_age_s=self.max_age_s,
            acceleration_sd=self.acceleration_sd,
        )


def propagate(
    plant: Plant,
    fix: Fix,
    now: int,
    application: int,
    history: tuple[Interval, ...],
    hold: Input,
    *,
    max_age_s: float,
    acceleration_sd: float,
) -> Forecast:
    """Advance one available posterior over confirmed inputs then future hold.

    All timestamps are joined integer ns. Keep exposure age for freshness,
    even for estimates previously advanced by the tracker. Acceleration
    dispersion is a common conditional scale in m/s² over this interval.
    """
    if not (
        fix.state is not None
        and fix.received <= now <= application
        and 0 < max_age_s < math.inf
        and 0 <= acceleration_sd < math.inf
        and application - now <= max_age_s * 1e9
        and len(history) <= 256
    ):
        raise Unsupported("unavailable state or invalid forecast horizon")
    # Cap integrator work independently of caller-supplied step size
    if (application - fix.epoch) * 1e-9 > 4096 * plant.step_s:
        raise Unsupported("integration budget")
    age: float = (now - fix.exposure) * 1e-9
    if age > max_age_s:
        raise Unsupported("expired optical state")
    cursor: int = fix.epoch
    spans: list[tuple[Input, float]] = []
    previous: int | None = None
    for part in history:
        if (
            part.end <= part.start
            or (previous is not None and part.start < previous)
            or part.end > now
        ):
            raise Unsupported("ambiguous input timeline")
        previous = part.end
        if part.end <= cursor:
            continue
        if part.start > cursor or part.value is None:
            raise Unsupported("unknown input")
        spans.append((part.value, (part.end - cursor) * 1e-9))
        cursor = part.end
    if cursor != now or (spans and spans[-1][0] != hold):
        raise Unsupported("unconfirmed hold")
    spans.append((hold, (application - now) * 1e-9))
    x: State = Scenario(plant, fix.state, tuple(spans)).predicted()
    # Constant velocity transition with a single common acceleration
    # disturbance over the remaining propagation interval
    dt: float = (application - fix.epoch) * 1e-9
    ss, sv, vv = fix.covariance
    q: float = (dt * acceleration_sd) ** 2
    p: Covariance = (
        ss + 2 * dt * sv + dt * dt * (vv + q / 4),
        sv + dt * (vv + q / 2),
        vv + q,
    )
    return Forecast(fix, x, age, p, application)
