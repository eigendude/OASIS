################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optional offline powered descent preview. No authority over scheduling."""

from __future__ import annotations

import math
from dataclasses import replace

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import State
from oasis_control.train.velocity.adapter import Adapter
from oasis_control.train.velocity.adapter import Decision
from oasis_control.train.velocity.adapter import Replay
from oasis_control.train.velocity.control import Controller
from oasis_control.train.velocity.observer import Forecast


class Preview(Adapter):
    """Limit a requested increase by anticipating future falling grades.

    This is a tracking heuristic for dense, forward powered count tables.
    It assumes a new eligible change after each visit and approximately
    monotone speed response to PWM. Neither assumption is a guarantee.
    The caller still owns all dwell, withdrawal and protective decisions.
    """

    def __init__(
        self,
        controller: Controller,
        max_age_s: float,
        max_sigma_m_s: float,
        max_step: int,
        *,
        visit_s: float,
        visits: int,
        margin_m_s: float,
    ) -> None:
        super().__init__(controller, max_age_s, max_sigma_m_s, max_step)
        actions: tuple[int, ...] = controller.policy.actions
        if not (
            type(visits) is int
            and 1 <= visits <= 4
            and 0 < visit_s <= 1
            and 0 <= margin_m_s < math.inf
            and actions[-1] - actions[0] + 1 == len(actions)
        ):
            raise ValueError("invalid descent preview")
        self.visit_s: float = visit_s
        self.visits: int = visits
        self.margin_m_s: float = margin_m_s

    def _fits(self, x: State, count: int, limit: float) -> bool:
        # Eight midpoint load evaluations per visit. Permit initial
        # deceleration from an already high entry speed for two cells.
        dt: float = self.visit_s / 8
        minimum: int = self.controller.policy.actions[0]
        for j in range(self.visits):
            u: Input = Input(max(minimum, count - self.max_step * j))
            for k in range(8):
                mid: State = State(x.s + x.v * dt / 2, x.v)
                a: float = self.controller.plant.acceleration(mid, u)
                v: float = max(0.0, x.v + dt * a)
                if v > limit and (j > 0 or k > 1 or a > 0):
                    return False
                x = State(x.s + dt * (x.v + v) * 0.5, v)
        return True

    def update(
        self, forecast: Forecast | None, current: int, reference_m_s: float
    ) -> Decision:
        """Try smaller first moves with fastest feasible later reductions."""
        before: Replay = self.snapshot()
        reply: Decision = super().update(forecast, current, reference_m_s)
        if forecast is None or reply.pwm is None:
            return reply
        low: int = max(current - self.max_step, self.controller.policy.actions[0])
        high: int = reply.pwm
        limit: float = reference_m_s + self.margin_m_s
        x: State = forecast.state
        if self._fits(x, high, limit):
            return reply
        # At most eight bisections. A steep descent can remain infeasible
        # even at maximum reduction. Report this separately from clipping.
        while high > low + 1:
            mid: int = (high + low) // 2
            if self._fits(x, mid, limit):
                low = mid
            else:
                high = mid
        feasible: bool = self._fits(x, low, limit)
        self.controller.integral = (
            before[0] if before[2] == forecast.fix.generation else 0
        )
        return replace(
            reply,
            pwm=low,
            feedback=low - reply.feedforward,
            saturated=True,
            reason="preview limited" if feasible else "preview exceeded",
            replay=self.snapshot(),
        )
