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
from oasis_control.train.observations import TRACK_GAP
from oasis_control.train.observations import Pose
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane


# Separate the return witness from the parking goal and flying timing plane
RETURN = Plane(70, 105, 120)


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
    through: bool = False

    def plan(self, x: float) -> float:
        """Return seconds of cruise before the final approach."""
        l: Limits = self.motion.limits
        if not 0 < x < 105 - 2 * NOISE_MM:
            raise ValueError("unresolved circuit origin")
        speed: float = l.model.speeds[l.start]
        crawl: float = l.model.speeds[l.crawl]
        # Allow four response constants and travel from calibrated entry
        # before the earliest return. Bound the remaining slow traversal
        cruise: float = (
            self.fastest
            - 4 * l.model.acceleration
            - (RETURN.entry - RETURN.position) / speed
        )
        if not self.through:
            if l.start in l.transition:
                cruise = self.fastest - l.lead(l.start, RETURN.entry - RETURN.position)
            if (
                x < l.goal - 2 * NOISE_MM
                or max(x, l.goal + l.tolerance) + NOISE_MM >= RETURN.position
                or l.goal - l.tolerance <= 0
            ):
                raise ValueError("no forward finish in parking band")
            l.approach_seconds(l.start, self.slowest - cruise)
            if cruise <= self.delay + 1:
                raise ValueError("insufficient final approach budget")
            if (
                NOISE_MM
                + crawl * (l.model.drift * self.delay + l.model.coast_spread + PERIOD)
                > l.tolerance
            ):
                raise ValueError("insufficient braking precision")
        return cruise

    def tick(self, i: Inputs) -> Decision:
        return self.commit(i.now, self.propose(i))

    def commit(self, now: float, d: Decision) -> Decision:
        if d.pwm and self.origin is None:
            m = self.motion
            x = m.pose.x
            assert x is not None
            self.origin = x
            if self.mode == "lap":
                self.detector = Passages(
                    Plane(x, 105, 120) if self.through else RETURN,
                    lag=self.delay,
                    spatial=True,
                )
                if not self.through:
                    m.final_return = True
                    m.approach_start = now + self.plan(x)
            elif self.mode in ("move", "accelerate"):
                m.limits = replace(m.limits, goal=x - self.amount)
        return self.motion.commit(now, d)

    def propose(self, i: Inputs) -> Decision:
        m: Motion = self.motion
        l: Limits = m.limits
        t: float = i.now
        if i.history:
            i = replace(i, views=(i.history[-BATCH:] + i.views)[-BATCH:])
        parking: bool = self.mode == "park" and m.departed
        final: bool = (
            self.detector is not None
            and self.circuits >= self.amount - 1
            and not self.through
        )
        if final and m.approach_start is not None and t >= m.approach_start:
            parking = True
            m.slow = True
        d: Decision = m.propose(i, l.start, parking)
        p: Pose = m.pose
        if d.reason == "parking outside tolerance" and self.mode in (
            "move",
            "accelerate",
        ):
            return m.stop(t, "distance outside tolerance", terminal=True)
        if m.retry or d.phase == "recover":
            return m.stop(t, d.reason or "interrupted objective", terminal=True)
        if self.detector is not None:
            return self.circuit(i, d)
        if not d.pwm:
            if d.phase == "parked" and self.mode in ("move", "accelerate"):
                return m.stop(t, "distance verified", terminal=True)
            return d
        # A timed first probe stays in continuous view. The historical
        # reorder window is longer than live panel correspondence.
        if (
            self.mode == "check"
            and self.amount
            and (not p.covered or t - p.time > TRACK_GAP)
        ):
            return m.stop(t, "lost check visibility", terminal=True)
        if self.origin is None:
            if p.x is None:
                return m.stop(t, "unobserved start", terminal=True)
            if self.mode == "lap":
                try:
                    self.plan(p.x)
                except ValueError as exc:
                    return m.stop(t, str(exc), terminal=True)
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
            return d
        if self.mode == "check" and self.amount and t - m.started >= self.amount:
            return m.stop(
                t,
                "check window complete" if m.steady else "unverified response",
                terminal=True,
            )
        if self.mode in ("check", "return"):
            if p.armed_at >= m.started and p.forward >= p.armed_at:
                return m.stop(t, "observed return", terminal=True)
            if m.departed and m.steady:
                return m.output(l.approach)
        elif self.mode == "drive" and t - m.started >= self.amount:
            return m.stop(
                t,
                "duration reached" if m.steady else "unverified response",
                terminal=True,
            )
        elif self.mode == "park" and t - m.started >= l.approach_budget:
            return m.stop(t, "unverified approach", terminal=True)
        elif self.mode in ("move", "accelerate"):
            return self.position(t, d, p)
        return d

    def circuit(self, i: Inputs, d: Decision) -> Decision:
        """Ordered travel evidence continues during decay and rest."""
        m: Motion = self.motion
        l: Limits = m.limits
        assert self.detector and self.origin is not None
        frames = i.views + ((i.view,) if i.view else ())
        edge: float | None = self.detector.update(i.now, m.started, frames)
        start: float = self.last_edge or m.started
        limit: float = start + self.slowest
        if m.approach_start is not None and self.circuits == self.amount - 1:
            # Only the terminal leg slows down. This deadline cannot earn
            # credit. Require an observed signed bracket even at crawl
            ratio: float = l.model.speeds[l.start] / l.model.speeds[l.crawl]
            limit = m.approach_start + (limit - m.approach_start) * ratio
        if d.phase == "hold":
            return d
        if (
            d.pwm
            and d.phase in ("approach", "dock")
            and m.pose.armed_at >= m.started
            and m.pose.forward >= m.pose.armed_at
            and (not m.pose.covered or i.now - m.pose.time > self.delay + PERIOD)
        ):
            return m.stop(i.now, "lost final approach", terminal=True)
        if self.circuits < self.amount and (
            (edge or self.detector.watermark) > limit
            or (edge is not None and edge - start < self.fastest)
        ):
            return m.stop(i.now, "ambiguous circuit count", terminal=True)
        if edge is not None:
            self.last_edge = edge
            self.circuits += 1
            if self.circuits == self.amount:
                if self.through:
                    d = m.stop(i.now, "circuit complete", terminal=True)
            elif m.approach_start is not None:
                m.approach_start = edge + self.plan(self.origin)
        if d.phase == "parked":
            if m.pose.x is None or m.pose.x > self.origin + 2 * NOISE_MM:
                return m.stop(i.now, "incomplete circuit at rest", terminal=True)
            if self.circuits != self.amount:
                if m.zero is not None and self.detector.watermark < m.zero + l.verify:
                    m.phase = "brake"
                    return m.output(0)
                return m.stop(i.now, "missing final crossing", terminal=True)
            try:
                self.plan(m.pose.x)
            except ValueError:
                return m.stop(i.now, "rest outside repeatable range", terminal=True)
            d = replace(d, reason="circuit complete")
        elif (
            d.pwm
            and self.circuits >= self.amount
            and (
                self.circuits > self.amount
                or not m.pose.covered
                or (
                    m.approach_start is not None
                    and i.now - m.approach_start > l.approach_budget
                )
            )
        ):
            return m.stop(i.now, "missed parking window", terminal=True)
        return replace(d, crossing=edge)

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
            return m.output(0)
        return d
