################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Offline finite-action prediction. No timing, admission or dispatch authority."""

from __future__ import annotations

import math
from collections.abc import Callable
from collections.abc import Iterable
from dataclasses import dataclass

from oasis_control.train.longitudinal import Input
from oasis_control.train.longitudinal import Plant
from oasis_control.train.longitudinal import State


@dataclass(frozen=True)
class Scenario:
    """Joint plant, state at exposure and input history through application.

    History contains piecewise constant inputs and durations in seconds,
    including observation age and the proposed command's transport delay.
    """

    plant: Plant
    observed: State
    history: tuple[tuple[Input, float], ...]

    def predicted(self) -> State:
        x: State = self.observed
        for u, seconds in self.history:
            x = self.plant.advance(x, u, seconds)
        return x


def stops(cases: Iterable[Scenario], timeout_s: float) -> tuple[float | None, ...]:
    """One unwrapped stopping point per joint draw. Keep censored outcomes."""
    return tuple(c.plant.coast(c.predicted(), timeout_s) for c in cases)


@dataclass(frozen=True)
class Plan:
    """Speed in m/s by unwrapped m. Positive acceleration limits in m/s².

    Actions are allowed positive counts. Zero always ends the plan.
    Feedback rate is in 1/s, dwell and coast horizon in seconds.
    """

    speed: Callable[[float], float]
    actions: tuple[int, ...]
    dwell: float
    rise: float
    fall: float
    feedback: float
    coast_s: float
    goal: float | None = None

    def __post_init__(self) -> None:
        """Check action ordering, forward PWM counts and timing bounds."""
        if not (
            self.actions
            and tuple(sorted(set(self.actions))) == self.actions
            and all(type(u) is int and 0 < u <= 255 for u in self.actions)
            and all(
                0 < t < math.inf
                for t in (self.dwell, self.rise, self.fall, self.coast_s)
            )
            and 0 <= self.feedback < math.inf
            and (self.goal is None or math.isfinite(self.goal))
        ):
            raise ValueError("invalid plan")

    def target(self, x: State) -> float:
        """One dwell ahead with a backward braking envelope from the goal."""
        want: float = self.speed(x.s + self.dwell * x.v)
        if not 0 <= want < math.inf:
            raise ValueError("invalid speed")
        if self.goal is not None:
            # v² <= 2 a d for the planned deceleration
            want = min(want, math.sqrt(2 * self.fall * max(0, self.goal - x.s)))
        return max(
            x.v - self.fall * self.dwell, min(x.v + self.rise * self.dwell, want)
        )

    def feedforward(self, plant: Plant, x: State) -> int:
        """Invert local force at target speed, adding proportional correction."""
        v: float = self.target(x)
        if v == 0:
            return 0
        reference: State = State(x.s + x.v * self.dwell / 2, v)
        low: int = self.actions[0]
        high: int = self.actions[-1]
        a: float = plant.acceleration(reference, Input(low))
        span: float = plant.acceleration(reference, Input(high)) - a
        if span <= 0:
            return low
        request: float = low + (high - low) * (self.feedback * (v - x.v) - a) / span
        return min(self.actions, key=lambda c: abs(c - request))

    def choose(self, case: Scenario, *, predictive: bool) -> int:
        """At a visit boundary, choose a count or irrevocable coast (zero).

        Track speed over two dwells. Near the goal, search for a terminal
        coast after one or two dwells, retaining the minimum visit time.
        """
        plant: Plant = case.plant
        x: State = case.predicted()
        base: int = self.feedforward(plant, x)
        if not base or (self.goal is not None and x.s >= self.goal):
            return 0
        if self.goal is not None:
            coast: float | None = plant.coast(x, self.coast_s)
            if coast is None or coast >= self.goal:
                return 0
            # Compare withdrawing now with the shortest positive visit
            near: State = plant.advance(x, Input(self.actions[0]), self.dwell)
            after: float | None = plant.coast(near, self.coast_s)
            if after is None or self.goal - coast <= after - self.goal:
                return 0
            if after >= self.goal:
                # Withdrawal would fall farther short, and even the minimum
                # powered dwell reaches the goal. Do not return to cruise.
                return self.actions[0]
        if not predictive:
            return base
        if self.goal is not None:
            terminal: int | None = self._terminal(plant, x, self.goal)
            if terminal is not None:
                return terminal
        candidates: set[int] = {base, self.actions[0], self.actions[-1]}
        for i in range(1, 4):
            candidates.add(self.actions[len(self.actions) * i // 4])
        best: float = math.inf
        choice: int = base
        for pwm in sorted(candidates):
            state: State = x
            cost: float = 0.0
            command: int = pwm
            for _ in range(2):
                target: float = self.target(state)
                state = plant.advance(state, Input(command), self.dwell)
                cost += (state.v - target) ** 2
                command = self.feedforward(plant, state)
                if not command:
                    break
            if cost < best:
                best, choice = cost, pwm
        return choice

    def _terminal(self, plant: Plant, x: State, goal: float) -> int | None:
        """Find a reachable stopping position in the last two dwells.

        Bracket count on the local monotone branch. Re-evaluate both
        discrete neighbors. Abrupt changes of grade can break monotonicity,
        so this is a bounded search without a global optimality guarantee.
        """
        low: int = self.actions[0]
        high: int = self.actions[-1]
        # The second visit can use any allowed count. Test the shortest
        # tail first so the final dwell can still correct a prediction error
        previous: float | None = None
        for tail in (None, low, high):

            def endpoint(pwm: int) -> float:
                end: State = plant.advance(x, Input(pwm), self.dwell)
                if tail is not None:
                    end = plant.advance(end, Input(tail), self.dwell)
                stop: float | None = plant.coast(end, self.coast_s)
                return stop if stop is not None else math.inf

            left: float = endpoint(low)
            right: float = endpoint(high)
            if previous is not None and previous < goal < left < math.inf:
                # The goal falls in a gap between attainable stop ranges.
                # Compare the longest previous visit with the shortest next.
                return high if goal - previous <= left - goal else low
            previous = right
            if left <= goal <= right < math.inf:
                a: int = 0
                b: int = len(self.actions) - 1
                while b - a > 1:
                    i: int = (a + b) // 2
                    if endpoint(self.actions[i]) < goal:
                        a = i
                    else:
                        b = i
                return min(
                    (self.actions[a], self.actions[b]),
                    key=lambda p: abs(endpoint(p) - goal),
                )
        return None
