################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Deterministic, positive-direction motion control. No actuator or clock access."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from math import isfinite

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import FRAME_GAP
from oasis_control.train.observations import REST
from oasis_control.train.observations import Channel
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View


# One opportunity per existing Station refresh. Same-host bridge and Uno limits
PERIOD: float = 0.05
WATCHDOG: float = 0.25
DISPATCH: float = 0.1
# Four differential tap time constants reach 98% of a step
SETTLE: float = 4 * 0.07353
# Allow one missed 10 Hz pair plus a decision period
FEED_AGE: float = 2 / 10 + PERIOD
# Three nominal Station frames plus two periods for image delivery
VIEW_AGE: float = FRAME_GAP + 2 * PERIOD


@dataclass(frozen=True)
class Inputs:
    """Times in local seconds. Safety signals are levels, independent of vision."""

    now: float
    rail: Sample[Rail] | None = None
    feed: Sample[Feed] | None = None
    view: Sample[View] | None = None
    endpoint: bool = False
    authority: bool = False
    # Independently established forward corridor and safe stopping clearance
    clear: bool = False
    # Affirmative external findings only. Any nonempty indication latches
    stop: str = ""


@dataclass(frozen=True)
class Limits:
    """For one motor, consist, direction and layout. No physical defaults."""

    start: int
    loaded: int
    approach: int
    max_volts: float
    max_amps: float
    suspect_a: float
    # Exponential braking time (s), observed rear goal and acceptance band (mm)
    brake: float
    goal: float
    tolerance: float
    # Measured start envelope (s), cumulative suspect stall seconds and
    # recovery budget in normalized duty-squared seconds, not joules
    breakaway: float
    exposure: float
    retry_budget: float
    # Conservative upper speed (mm/s) and allowed unwitnessed travel (s)
    speed: float
    unseen: float


@dataclass(frozen=True)
class Decision:
    pwm: int
    phase: str
    reason: str
    crossing: float | None = None
    evidence: float | None = None


@dataclass
class Motion:
    limits: Limits
    pose: Pose = field(default_factory=Pose)
    rail: Channel[Rail] = field(default_factory=Channel)
    feed: Channel[Feed] = field(default_factory=Channel)
    camera: Channel[View] = field(default_factory=Channel)
    phase: str = "acquire"
    reason: str = ""
    last: float | None = None
    pwm: int = 0
    previous: int = 0
    changed: float = 0
    zero: float | None = None
    started: float = 0
    witnessed: float = 0
    departed: bool = False
    retry: bool = False
    insufficient: int = 0
    suspect: float = 0
    energy: float = 0
    coast: float = 0
    last_velocity: float | None = None
    applied: float | None = None
    fresh_rail: bool = False
    fresh_feed: bool = False
    crossing: float | None = None
    evidence: float | None = None
    anomaly: float | None = None
    mismatch: float | None = None
    unseen_restart: bool = False

    def output(self, now: float, count: int) -> Decision:
        if count != self.pwm:
            self.previous, self.pwm = self.pwm, count
            self.changed = now
            self.mismatch = None
            self.anomaly = None
            self.applied = None
            self.zero = None
        return Decision(count, self.phase, self.reason, self.crossing, self.evidence)

    def stop(
        self,
        now: float,
        reason: str,
        *,
        terminal: bool = False,
        since: float | None = None,
    ) -> Decision:
        if self.phase in ("brake", "dock"):
            terminal = True
        if self.pwm:
            self.last_velocity = self.pose.velocity if self.pose.covered else None
            self.coast = max(0, -(self.last_velocity or 0)) * self.limits.brake
            self.retry = True
        self.reason = reason
        self.evidence = since
        self.phase = "hold" if terminal else "recover" if self.retry else "acquire"
        return self.output(now, 0)

    def observe(self, i: Inputs) -> None:
        self.fresh_rail = self.rail.accept(i.rail, i.now, WATCHDOG)
        self.fresh_feed = self.feed.accept(i.feed, i.now, FEED_AGE)
        self.crossing = self.evidence = None
        if self.camera.accept(i.view, i.now, VIEW_AGE) and i.view:
            self.crossing = self.pose.observe(i.view)
        if self.fresh_rail and i.rail:
            r: Rail = i.rail.value
            # The historical under-load differential is about 92% of request.
            # Broad simulator tolerance includes sag and ADC quantization
            target: float = center_mv(self.pwm) / 1000
            if (
                self.pwm
                and r.count == self.pwm
                and 0.8 * target <= r.volts <= 1.1 * target
                and i.rail.source >= self.changed
            ):
                self.mismatch = None
                if self.applied is None:
                    self.applied = i.rail.source
            else:
                if self.pwm and self.mismatch is None:
                    self.mismatch = i.rail.source
                self.applied = None
            if (
                not self.pwm
                and r.count == 0
                and abs(r.volts) <= 0.05
                and i.rail.source >= self.changed
            ):
                if self.zero is None:
                    self.zero = i.rail.source
            else:
                self.zero = None

    def step(self, i: Inputs, target: int, parking: bool = False) -> Decision:
        """One bounded update. Positive D5 demand is a proposal, never a write."""
        t: float = i.now
        dt: float = 0 if self.last is None else t - self.last
        if dt < 0 or not isfinite(t) or t < 0:
            raise ValueError("Decision clock regression")
        self.last = t
        self.observe(i)
        l: Limits = self.limits
        p: Pose = self.pose
        if self.phase in ("hold", "parked"):
            return self.output(t, 0)
        if i.stop:
            return self.stop(t, i.stop, terminal=True)
        if i.feed and i.feed.value.alarm:
            return self.stop(t, "overcurrent", terminal=True)
        if self.pwm and self.retry:
            self.energy += min(dt, WATCHDOG) * (self.pwm / 255) ** 2
        if self.energy >= l.retry_budget or self.suspect >= l.exposure:
            return self.stop(t, "exposure", terminal=True)
        if dt >= WATCHDOG:
            self.zero = None
        if self.pwm and dt >= WATCHDOG:
            return self.stop(t, "scheduler", since=t - dt + WATCHDOG)
        if not i.authority or not i.endpoint:
            return self.stop(t, "authority" if not i.authority else "endpoint")
        if not self.rail.last or self.rail.age(t) >= WATCHDOG:
            self.zero = None
            return self.stop(
                t, "feedback", since=self.rail.last.source if self.rail.last else t
            )
        rail: Rail = self.rail.last.value
        if (
            not isfinite(rail.volts)
            or not -0.05 <= rail.volts <= l.max_volts
            or rail.count is None
            or not 0 <= rail.count <= 255
        ):
            return self.stop(t, "rail fault", terminal=True)
        if not self.feed.last or self.feed.age(t) > FEED_AGE:
            return self.stop(
                t, "feed", since=self.feed.last.source if self.feed.last else t
            )
        feed: Feed = self.feed.last.value
        if not all(0 <= a <= l.max_amps for a in (feed.station, feed.far)):
            return self.stop(t, "current fault", terminal=True)
        if not self.pwm:
            if self.zero is None or self.zero > self.rail.last.source - REST:
                if rail.count and t - self.changed > WATCHDOG:
                    return self.stop(t, "unexpected output", terminal=True)
                return self.output(t, 0)
            if self.phase == "brake":
                if p.resting(t) and p.time >= self.changed + REST and p.x is not None:
                    if abs(p.x - l.goal) > l.tolerance:
                        return self.stop(t, "parking outside tolerance", terminal=True)
                    self.phase = "parked"
                elif t - self.zero > l.unseen:
                    return self.stop(t, "unverified rest", terminal=True)
                return self.output(t, 0)
            if (
                not i.clear
                or p.conflict
                or not (p.resting(t) or self.retry and self.departed and not p.covered)
            ):
                return self.output(t, 0)
            self.phase, self.reason = "launch", ""
            self.unseen_restart = not p.resting(t)
            self.started = self.witnessed = t
            self.pose.armed = False
            self.pose.advances = 0
            self.departed = False
            return self.output(
                t, max(target, l.loaded if self.insufficient else l.start)
            )
        if not i.clear:
            return self.stop(t, "clearance", terminal=True)
        if (
            self.mismatch is not None
            and t - self.mismatch >= WATCHDOG
            and t - self.changed > SETTLE + WATCHDOG
        ):
            return self.stop(t, "response", terminal=True, since=self.mismatch)
        if self.crossing is not None:
            self.witnessed = self.crossing
        if t - self.witnessed > l.unseen:
            return self.stop(t, "unresolved", terminal=True, since=self.witnessed)
        if p.covered and t - p.time <= VIEW_AGE and p.forward >= self.started:
            self.departed = True
        if self.phase == "launch":
            if not self.departed and t - p.time > VIEW_AGE and not self.unseen_restart:
                return self.stop(t, "launch vision")
            # Hold loaded drive until a witnessed return, including the grade
            if self.crossing is not None:
                self.phase = "rolling"
                self.departed = True
                self.retry = False
        # Sustained electrical anomalies outside the view cannot identify a
        # stall. Bound exposure without demanding any particular spatial share
        if self.applied is not None and (
            not feed.loaded() or max(feed.station, feed.far) >= l.suspect_a
        ):
            if self.anomaly is None:
                self.anomaly = self.feed.last.source
            if t - self.anomaly >= l.breakaway and not p.resting(t):
                return self.stop(
                    t, "unresolved load", terminal=True, since=self.anomaly
                )
        else:
            self.anomaly = None
        if self.applied is not None and p.resting(t):
            self.suspect += min(dt, WATCHDOG)
            stall: float = max(self.applied, p.since)
            if t - stall >= (REST if self.departed else l.breakaway):
                if not feed.loaded():
                    return self.stop(t, "pickup suspect", terminal=True, since=stall)
                self.insufficient = max(self.insufficient, self.pwm)
                return self.stop(
                    t,
                    "loaded stall" if self.departed else "loaded start",
                    terminal=self.pwm >= l.loaded,
                    since=stall,
                )
        if parking:
            if self.phase != "dock":
                self.phase = "approach"
            if p.covered and p.armed and p.x is not None:
                self.phase = "dock"
            if self.phase == "dock":
                if p.conflict or not p.covered or t - p.time > FRAME_GAP or p.x is None:
                    return self.stop(t, "dock vision", terminal=True)
                if p.uncertainty(t, l.speed) > l.tolerance or (p.velocity or 0) > 0:
                    return self.stop(t, "dock uncertainty", terminal=True, since=p.time)
                speed: float = max(0, -(p.velocity or 0))
                self.coast = speed * l.brake
                if p.x - speed * (t - p.time + PERIOD) - self.coast <= l.goal:
                    self.phase = "brake"
                    return self.output(t, 0)
            return self.output(t, l.approach)
        return self.output(t, self.pwm if self.phase == "launch" else target)


@dataclass
class Controller:
    motion: Motion
    study: Study

    def tick(self, i: Inputs) -> Decision:
        m: Motion = self.motion
        s: Study = self.study
        if s.stage == "hold":
            return m.stop(i.now, "insufficient margin", terminal=True)
        d: Decision = m.step(i, s.target.pwm, s.stage == "park")
        if s.stage == "park":
            return d
        if (
            m.pose.conflict
            or d.pwm != s.target.pwm
            or d.phase != "rolling"
            or m.applied is None
            or i.now - m.applied < SETTLE
        ):
            s.break_chain()
        else:
            s.window.add(
                i.rail.value.volts if i.rail and m.fresh_rail else None,
                i.feed.value if i.feed and m.fresh_feed else None,
            )
            if d.crossing is not None and d.crossing >= m.applied + SETTLE:
                s.cross(d.crossing)
        return d
