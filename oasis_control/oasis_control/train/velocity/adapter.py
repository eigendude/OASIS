################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Constant-reference handoff for a caller that owns actuator eligibility."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.train.velocity.control import Advice
from oasis_control.train.velocity.control import Controller
from oasis_control.train.velocity.observer import Forecast
from oasis_control.train.velocity.observer import Unsupported


Replay = tuple[float, int | None, int | None]


@dataclass(frozen=True)
class Decision:
    """Proposed count, application speed, conditional scale, terms and state.

    A missing proposal does not authorize continuing the previous demand.
    Replay stores count trim, last application ns and registration generation.
    """

    pwm: int | None
    predicted_m_s: float | None
    sigma_m_s: float | None
    valid: bool
    reason: str
    feedforward: float
    feedback: float
    saturated: bool
    replay: Replay


class Adapter:
    """Apply caller-selected age, uncertainty and per-change bounds."""

    def __init__(
        self,
        controller: Controller,
        max_age_s: float,
        max_sigma_m_s: float,
        max_step: int,
    ) -> None:
        if not (
            0 < max_age_s < math.inf
            and 0 < max_sigma_m_s < math.inf
            and type(max_step) is int
            and 1 <= max_step <= 255
        ):
            raise ValueError("invalid recommendation budget")
        self.controller: Controller = controller
        self.max_age_s: float = max_age_s
        self.max_sigma_m_s: float = max_sigma_m_s
        self.max_step: int = max_step

    def reset(self) -> None:
        self.controller.reset()

    def restore(self, replay: Replay) -> None:
        """Restore only under identical controller, model and clock identity."""
        trim, stamp, generation = replay
        actions: tuple[int, ...] = self.controller.policy.actions
        if not (
            abs(trim) <= actions[-1] - actions[0]
            and (
                (stamp is None and generation is None and trim == 0)
                or (type(stamp) is int and type(generation) is int)
            )
        ):
            raise ValueError("invalid replay state")
        self.controller.integral = trim
        self.controller.last = stamp
        self.controller.generation = generation

    def snapshot(self) -> Replay:
        c: Controller = self.controller
        return c.integral, c.last, c.generation

    def update(
        self, forecast: Forecast | None, current: int, reference_m_s: float
    ) -> Decision:
        """Consume one application forecast. Leave state untouched on failure."""
        before: Replay = self.snapshot()
        v: float | None = None
        sigma: float | None = None
        try:
            if forecast is None or forecast.fix.state is None:
                raise Unsupported("missing observation")
            v = forecast.state.v
            ss, sv, vv = forecast.covariance
            if not (
                all(map(math.isfinite, (ss, sv, vv)))
                and min(ss, vv) >= 0
                and ss * vv >= sv * sv
            ):
                raise Unsupported("invalid covariance")
            sigma = math.sqrt(vv)
            if not (
                0 <= forecast.age_s <= self.max_age_s
                and forecast.fix.received <= forecast.application
                and forecast.fix.exposure + round(forecast.age_s * 1e9)
                >= forecast.fix.received
            ):
                raise Unsupported("observation timing")
            if sigma > self.max_sigma_m_s:
                raise Unsupported("velocity uncertainty")
            if type(current) is not int:
                raise Unsupported("unknown count")
            advice: Advice = self.controller.update(
                forecast, current, lambda t, s: reference_m_s
            )
        except Unsupported as error:
            return Decision(None, v, sigma, False, str(error), 0, 0, False, before)
        actions: tuple[int, ...] = self.controller.policy.actions
        pwm: int = min(
            (u for u in actions if abs(u - current) <= self.max_step),
            key=lambda u: abs(u - advice.pwm),
        )
        if pwm != advice.pwm:
            # Prevent accumulation behind a tighter external slew constraint
            self.controller.integral = (
                before[0] if before[2] == forecast.fix.generation else 0
            )
        saturated: bool = pwm != advice.pwm or pwm in (actions[0], actions[-1])
        return Decision(
            pwm,
            v,
            sigma,
            True,
            "outside lookup" if advice.extrapolated else "ok",
            advice.feedforward,
            pwm - advice.feedforward,
            saturated,
            self.snapshot(),
        )
