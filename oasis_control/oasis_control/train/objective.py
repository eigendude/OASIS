################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Single-start objectives on the same supervised writer as the flying study."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import replace

from oasis_control.train.control import PERIOD
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Limits
from oasis_control.train.control import Motion
from oasis_control.train.estimate import BATCH
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import Pose
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane


@dataclass
class Objective:
    motion: Motion
    mode: str = "check"
    amount: float = 0
    delay: float = 0
    fastest: float = 0
    slowest: float = 0
    clearance: float = 0
    visible: float = 0
    loss: float = 0
    # Measured rear at the qualified rest, positive right of center.
    origin: float | None = None
    detector: Passages | None = None
    circuits: int = 0
    last_edge: float | None = None

    def tick(self, i: Inputs) -> Decision:
        m: Motion = self.motion
        l: Limits = m.limits
        t: float = i.now
        if i.history:
            i = replace(i, views=(i.history[-BATCH:] + i.views)[-BATCH:])
        parking: bool = self.mode == "park" and m.departed
        d: Decision = m.step(i, l.start, parking)
        p: Pose = m.pose
        if d.reason == "parking outside tolerance" and self.mode in (
            "move",
            "accelerate",
        ):
            return m.stop(t, "distance outside tolerance", terminal=True)
        if m.retry or d.phase == "recover":
            return m.stop(t, d.reason or "interrupted objective", terminal=True)
        if not d.pwm:
            if d.phase == "parked" and self.mode in ("move", "accelerate"):
                return m.stop(t, "distance verified", terminal=True)
            return d
        if self.origin is None:
            if p.x is None:
                return m.stop(t, "unobserved start", terminal=True)
            self.origin = p.x
            if self.mode == "lap":
                if not 0 < p.x < 105 - 2 * NOISE_MM:
                    return m.stop(t, "unresolved circuit origin", terminal=True)
                self.detector = Passages(
                    Plane(p.x - 2 * NOISE_MM, 105, 120), lag=self.delay
                )
            if self.mode in ("move", "accelerate"):
                goal: float = p.x - self.amount
                if (
                    goal - l.tolerance - 2 * NOISE_MM < self.visible
                    or p.x > 105
                    or goal - self.clearance
                    < l.model.speeds[l.start]
                    * (self.delay + self.loss + l.model.brake + l.model.coast_spread)
                ):
                    return m.stop(
                        t, "insufficient visible or clear distance", terminal=True
                    )
                m.limits = replace(l, goal=goal)
        if self.mode in ("check", "return"):
            if p.armed_at >= m.started and p.forward >= p.armed_at:
                return m.stop(t, "observed return", terminal=True)
            if m.departed and m.steady:
                return m.output(t, l.approach)
        elif self.mode == "drive" and t - m.started >= self.amount:
            return m.stop(
                t,
                "duration reached" if m.steady else "unverified response",
                terminal=True,
            )
        elif self.mode == "park" and t - m.started >= l.approach_budget:
            return m.stop(t, "unverified approach", terminal=True)
        elif self.detector:
            frames = i.views + ((i.view,) if i.view else ())
            edge = self.detector.update(t, m.started, frames)
            elapsed: float = (edge if edge is not None else t - self.delay) - (
                self.last_edge or m.started
            )
            if elapsed > self.slowest or (edge is not None and elapsed < self.fastest):
                return m.stop(t, "ambiguous circuit count", terminal=True)
            if edge is not None:
                self.last_edge = edge
                self.circuits += 1
                if self.circuits == self.amount:
                    d = m.stop(t, "circuit complete", terminal=True)
            return replace(d, crossing=edge)
        elif self.mode in ("move", "accelerate"):
            return self.position(t, d, p)
        return d

    def position(self, t: float, d: Decision, p: Pose) -> Decision:
        m: Motion = self.motion
        l: Limits = m.limits
        age: float = t - p.time
        if not p.covered or p.conflict or p.x is None or age > self.delay:
            return m.stop(t, "lost positioning feedback", terminal=True)
        speed: float = max(0, -(p.velocity or 0))
        upper: float = l.model.speeds[l.start]
        # Reserve a missed observation, the next decision, loss of command
        # servicing and worst measured braking to the independent clear edge.
        if speed > upper or p.x - NOISE_MM - self.clearance < upper * (
            age + self.loss + l.model.coast_spread + l.model.brake
        ):
            return m.stop(t, "stopping clearance", terminal=True)
        # The secant is centered half an exposure interval behind the rear.
        # Use the local acceleration fit only once motion is visible.
        horizon: float = age + PERIOD / 2
        if speed and p.time > m.started:
            accel: float = (upper - speed) / l.model.acceleration
            speed += accel * (p.baseline + horizon) / 2
        if p.x - l.goal <= speed * (horizon + l.model.brake):
            m.phase = "brake"
            return m.output(t, 0)
        return d
