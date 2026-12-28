# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Reviewed physical rear registration and conditional terminal predictions."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.measurement.support import Row
from oasis_control.train import feasibility
from oasis_control.train import station_grade
from oasis_control.train.drive_profile import PROFILE


@dataclass(frozen=True)
class Registration:
    """Increasing stripe x points against T0. All distances are in metres.

    Survey and panel are SHA256 pins of the track and installed calibration.
    The measured branch spans low to high. Scale is rear travel per stripe
    metre. Intercept is rear chainage at x=0. Shared is the retained absolute
    registration allowance across the entire branch. Goal and tolerance
    apply to the physical rear. No number of images reduces shared.
    """

    survey: str
    panel: str
    low: float
    high: float
    intercept: float
    scale: float
    shared: float
    goal: float
    tolerance: float

    def __post_init__(self) -> None:
        """Reject an unattainable goal or a changed installation."""
        if not (
            self.survey == station_grade.SURVEY
            and self.panel == PROFILE["calibration"]["registration.json"]
            and all(
                math.isfinite(x)
                for x in (
                    self.intercept,
                    self.scale,
                    self.goal,
                    self.tolerance,
                    self.shared,
                )
            )
            and self.scale > 0
            and 0 < self.shared < self.tolerance
            and station_grade.level_straight(1)[0]
            <= self.goal - self.tolerance - feasibility.PAD / 1000
            and self.goal
            + self.tolerance
            + station_grade.CHORD
            + feasibility.PAD / 1000
            <= station_grade.level_straight(1)[1]
            and feasibility.BAND[0] <= self.low * 1000
            and self.high * 1000 <= feasibility.BAND[1]
            and self.low < self.target - self.half < self.target + self.half < self.high
        ):
            raise ValueError("Invalid Station return registration")

    @property
    def target(self) -> float:
        return (self.intercept - self.goal) / self.scale

    @property
    def half(self) -> float:
        return self.tolerance / self.scale

    @property
    def window_mm(self) -> list[float]:
        return [1000 * (self.target + d * self.half) for d in (-1, 1)]

    def rear(self, x: float) -> float:
        if not self.low <= x <= self.high:
            raise ValueError("Outside reviewed Station branch")
        return self.intercept - self.scale * x

    def inside(self, x: float, radius: float) -> bool:
        """Require the whole conditional and shared interval inside the goal."""
        return (
            abs(self.goal - self.rear(x)) + radius * self.scale + self.shared
            <= self.tolerance
        )

    def require(self, view: Row) -> None:
        if (
            view.get("registration_valid") is not True
            or view.get("panel_survey") != self.survey
            or view.get("track_survey") != self.survey
            or view.get("pipeline_valid") is not True
            or view.get("provisional")
            or view.get("withdrawn")
        ):
            raise ValueError("Unregistered Station return observation")


@dataclass(frozen=True)
class Outcome:
    """One equally weighted reviewed whole-run scenario in travel coordinates.

    Delay (s) starts at the future decision. Deceleration (m/s²) represents
    the observed electrical mode. Residual (m) is excess terminal travel
    after the complete policy, including breakaway and contact variation.
    These are paired samples, never a Cartesian product of marginal fits.
    """

    delay_s: float
    deceleration_m_s2: float
    residual_m: float

    def valid(self, delay_bound: float, minimum_deceleration: float) -> bool:
        return (
            0 <= self.delay_s <= delay_bound
            and minimum_deceleration <= self.deceleration_m_s2 < math.inf
            and math.isfinite(self.residual_m)
        )

    def stopping(self, speed: float, horizon: float) -> float:
        return speed * (horizon + self.delay_s) + speed**2 / (
            2 * self.deceleration_m_s2
        )


def error_rms(errors: tuple[float, ...]) -> float:
    """Empirical root mean squared endpoint error in m, including bias."""
    return math.sqrt(math.fsum(x * x for x in errors) / len(errors))
