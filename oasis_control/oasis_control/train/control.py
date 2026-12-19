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
from dataclasses import replace
from math import isfinite

from oasis_control.train.electrical import MAX_AGE
from oasis_control.train.electrical import SETTLE as SETTLE
from oasis_control.train.electrical import History
from oasis_control.train.electrical import ResponseBand
from oasis_control.train.estimate import BATCH
from oasis_control.train.estimate import LAG
from oasis_control.train.estimate import Dynamics
from oasis_control.train.estimate import Estimate
from oasis_control.train.estimate import Response
from oasis_control.train.estimate import Timeline
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import NOISE_MM
from oasis_control.train.observations import REST
from oasis_control.train.observations import Channel
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Pose
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.observations import View
from oasis_control.train.passages import EXTENDED
from oasis_control.train.passages import HISTORY
from oasis_control.train.passages import SPAN
from oasis_control.train.passages import Passages
from oasis_control.train.passages import Plane
from oasis_control.train.passages import Progress


# One opportunity per existing Station refresh. Same-host bridge and Uno limits
PERIOD: float = 0.05
WATCHDOG: float = MAX_AGE
DISPATCH: float = 0.1
RESERVE: float = PERIOD + 2 * DISPATCH + WATCHDOG
# Allow one missed 10 Hz pair plus a decision period
FEED_AGE: float = MAX_AGE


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
    views: tuple[Sample[View], ...] = ()
    # Additional registered exposures, independent of the live callback
    history: tuple[Sample[View], ...] = ()
    # Most recent native block RMS relative to digital full scale
    audio: Sample[float] | None = None
    # All completed acquisitions since the last decision, including late
    # evidence. Only the latest complete snapshot governs live freshness
    feeds: tuple[Sample[Feed], ...] = ()
    rails: tuple[Sample[Rail], ...] = ()

    def electrical(self) -> tuple[Sample[Feed] | Sample[Rail] | None, ...]:
        return (*self.feeds, *self.rails, self.feed, self.rail)


@dataclass(frozen=True)
class Limits:
    """For one motor, consist, direction and layout. No physical defaults."""

    start: int
    loaded: int
    approach: int
    max_volts: float
    max_amps: float
    suspect_a: float | None
    # Separate qualified slow roll and observed rear goal and tolerance (mm)
    crawl: int
    model: Dynamics
    goal: float
    tolerance: float
    # Measured start envelope (s), cumulative suspect stall seconds and
    # recovery budget in normalized duty-squared seconds, not joules
    breakaway: float
    exposure: float
    retry_budget: float
    # Deadline for reporting unverified parking while already at zero (s)
    verify: float
    # Explicit maximum approach duration in seconds and permission to
    # resume reference drive after a witnessed, missed docking pass
    approach_budget: float
    return_drive: bool = False
    # Per incoming count, minimum speed through the entry (mm/s)
    # and upper distance to settled crawl after a change (mm)
    transition: dict[int, tuple[float, float]] = field(default_factory=dict)
    loss: float = RESERVE

    def approach_cruise(self, count: int, earliest: float, plane: Plane) -> float:
        """Cruise left after the last flying crossing, in seconds."""
        if count in self.transition and isfinite(plane.entry):
            return earliest - self.lead(count, plane.entry - plane.position)
        # Fallback allows four response constants and two goal offsets
        speed: float = self.model.speeds[
            self.approach if self.return_drive else self.crawl
        ]
        return earliest - 4 * self.model.acceleration - 2 * self.goal / speed

    def approach_seconds(self, count: int, remainder: float) -> float:
        """Allow the whole uncertain final distance at measured crawl."""
        ratio: float = self.model.speeds[count] / self.model.speeds[self.crawl]
        seconds: float = remainder * ratio
        if ratio < 1 or remainder <= 0 or seconds > self.approach_budget:
            raise ValueError("insufficient final approach budget")
        return seconds

    def lead(self, count: int, gap: float) -> float:
        """Cruise seconds to reserve before the earliest registered return."""
        floor, distance = self.transition[count]
        # Allow the full loss interval at cruise, then the measured
        # change distance, registration error at both ends and entry gap
        return self.loss + (distance + gap + 2 * NOISE_MM) / floor


@dataclass(frozen=True)
class Decision:
    pwm: int
    phase: str
    reason: str
    crossing: float | None = None
    evidence: float | None = None
    proposed: int | None = None
    sent_at: float | None = None


@dataclass
class Motion:
    limits: Limits
    timeline: Timeline = field(default_factory=Timeline)

    @property
    def pose(self) -> Pose:
        return self.timeline.pose

    rail: Channel[Rail] = field(default_factory=Channel)
    feed: Channel[Feed] = field(default_factory=Channel)
    phase: str = "acquire"
    reason: str = ""
    last: float | None = None
    pwm: int = 0
    previous: int = 0
    changed: float = 0
    zero: float | None = None
    started: float = 0
    departed: bool = False
    retry: bool = False
    insufficient: int = 0
    suspect: float = 0
    accounted: float = 0
    energy: float = 0
    coast: float = 0
    last_velocity: float | None = None
    response: ResponseBand = field(default_factory=ResponseBand)

    @property
    def response_since(self) -> float | None:
        return self.response.since

    @property
    def steady(self) -> bool:
        return self.response.steady

    fresh_rail: bool = False
    crossing: float | None = None
    evidence: float | None = None
    anomaly: float | None = None
    mismatch: float | None = None
    # Onset of compatible live samples. Scoring still requires source continuity
    onset: float | None = None
    slow: bool = False
    approach_start: float | None = None
    final_return: bool = False

    def output(self, count: int) -> Decision:
        return Decision(count, self.phase, self.reason, self.crossing, self.evidence)

    def commit(self, now: float, decision: Decision) -> Decision:
        """Record the accepted command. Only independent samples prove response."""
        count: int = decision.pwm
        if count and not self.pwm:
            self.phase, self.reason = "launch", ""
            self.started = now
            self.departed = False
        if count != self.pwm:
            self.response.change(count, self.pwm)
            self.previous, self.pwm = self.pwm, count
            self.changed = now
            self.onset = None
            self.mismatch = None
            self.anomaly = None
            self.zero = None
        return decision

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
            state: Estimate | None = self.timeline.estimate
            self.last_velocity = state.v if state else None
            self.coast = max(0, -(self.last_velocity or 0)) * self.limits.model.brake
            self.retry = True
        self.reason = reason
        self.evidence = since
        self.phase = "hold" if terminal else "recover" if self.retry else "acquire"
        return self.output(0)

    def observe(self, i: Inputs) -> None:
        self.fresh_rail = self.rail.accept(i.rail, i.now, WATCHDOG)
        self.feed.accept(i.feed, i.now, FEED_AGE)
        self.crossing = self.evidence = None
        feedback: Rail | None = (
            self.rail.last.value
            if self.rail.last and self.rail.age(i.now) < WATCHDOG
            else None
        )
        response: Response = Response(
            i.now,
            self.pwm,
            feedback.count if feedback else None,
            feedback.volts if feedback else None,
        )
        frames: tuple[Sample[View], ...] = i.views
        if i.view:
            self.timeline.dropped += max(0, len(frames) + 1 - BATCH)
            frames = frames[1 - BATCH :] + (i.view,)
        self.crossing = self.timeline.update(response, frames, self.limits.model)
        # A pre-launch clear pair cannot turn departure into a return
        if (
            self.crossing is not None
            and self.timeline.committed.crossed_from < self.started
        ):
            self.crossing = None
        if self.fresh_rail and i.rail:
            r: Rail = i.rail.value
            consistent: bool = i.rail.source >= self.changed and self.response.observe(
                i.rail.source, r, self.pwm
            )
            if consistent:
                self.mismatch = None
                if self.onset is None:
                    self.onset = i.rail.source
            else:
                self.onset = None
                if self.pwm and self.mismatch is None:
                    self.mismatch = i.rail.source
            if not self.pwm and consistent:
                if self.zero is None:
                    self.zero = i.rail.source
            else:
                self.zero = None

    def step(self, i: Inputs, target: int) -> Decision:
        """Standalone model with immediate, reliable dispatch."""
        return self.commit(i.now, self.propose(i, target))

    def propose(
        self,
        i: Inputs,
        target: int,
        parking: bool = False,
        margin: float = float("inf"),
    ) -> Decision:
        """One bounded update. Positive D5 demand is a proposal, never a write."""
        t: float = i.now
        dt: float = 0 if self.last is None else t - self.last
        if (self.last is not None and dt <= 0) or not isfinite(t) or t < 0:
            raise ValueError("Decision clock regression")
        self.last = t
        self.observe(i)
        l: Limits = self.limits
        p: Pose = self.pose
        if self.phase in ("hold", "parked"):
            return self.output(0)
        if i.stop:
            return self.stop(t, i.stop, terminal=True)
        # A later good sample must never hide a queued trip
        for sample in i.feeds:
            if sample.value.alarm:
                return self.stop(t, "overcurrent", terminal=True)
            if not all(
                0 <= a <= l.max_amps for a in (sample.value.station, sample.value.far)
            ):
                return self.stop(t, "current fault", terminal=True)
        if any(not -0.05 <= r.value.volts <= l.max_volts for r in i.rails):
            return self.stop(t, "rail fault", terminal=True)
        if i.feed and i.feed.value.alarm:
            return self.stop(t, "overcurrent", terminal=True)
        if self.pwm and self.retry:
            self.energy += min(dt, WATCHDOG) * (self.pwm / 255) ** 2
        if (self.retry and self.energy >= l.retry_budget) or self.suspect >= l.exposure:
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
            or (rail.count is not None and not 0 <= rail.count <= 255)
        ):
            return self.stop(t, "rail fault", terminal=True)
        if not self.feed.last or self.feed.age(t) >= FEED_AGE:
            return self.stop(
                t, "feed", since=self.feed.last.source if self.feed.last else t
            )
        feed: Feed = self.feed.last.value
        if not all(0 <= a <= l.max_amps for a in (feed.station, feed.far)):
            return self.stop(t, "current fault", terminal=True)
        if not self.pwm:
            if self.zero is None or self.zero > self.rail.last.source - REST:
                if (rail.count and t - self.changed > WATCHDOG) or (
                    abs(rail.volts) > 0.05 and t - self.changed > SETTLE + WATCHDOG
                ):
                    return self.stop(t, "unexpected output", terminal=True)
                return self.output(0)
            # Rest at exposure remains evidence through an uninterrupted
            # measured zero. Never accept pre-brake or pre-recovery frames
            rest: bool = p.still() and p.time >= self.zero + REST and t - p.time < LAG
            if self.phase == "brake":
                # Require both optical rest and decay through six measured
                # braking constants, even when the stripe already looks still
                if rest and p.x is not None and t - self.changed >= 6 * l.model.brake:
                    if abs(p.x - l.goal) > l.tolerance:
                        return self.stop(t, "parking outside tolerance", terminal=True)
                    self.phase = "parked"
                elif t - self.zero > l.verify:
                    return self.stop(t, "unverified rest", terminal=True)
                return self.output(0)
            if (
                not i.clear
                or p.conflict
                or not (rest or self.retry and self.departed and not p.covered)
            ):
                return self.output(0)
            # An earlier pair can finish while stopped. Recover at the
            # prior setting before admitting any newly earned increase
            if self.retry and self.previous:
                target = min(target, self.previous)
            return Decision(
                max(target, l.loaded if self.insufficient else l.start), "launch", ""
            )
        if not i.clear:
            return self.stop(t, "clearance", terminal=True)
        if (
            self.mismatch is not None
            and t - self.mismatch >= WATCHDOG
            and t - self.changed > SETTLE + WATCHDOG
        ):
            return self.stop(t, "response", terminal=True, since=self.mismatch)
        # A source gap can straddle two fresh decisions. If response began
        # on time and remained compatible, allow one settling interval to
        # rebuild the strict band. Never move either deadline on another gap
        if (
            self.response.step.pwm
            and not self.response.qualified
            and t - self.changed > 2 * SETTLE + WATCHDOG
            and (
                self.onset is None
                or self.response_since == self.onset
                or self.onset - self.changed > SETTLE + WATCHDOG
                or t - self.changed > 3 * SETTLE + WATCHDOG
            )
        ):
            return self.stop(t, "unsettled response", terminal=True, since=self.changed)
        if p.forward >= self.started:
            self.departed = True
        # Charge the retry until an observed return, independently of
        # the additional holdback for ordering and scoring the interval
        if p.crossed_from >= self.started:
            self.retry = False
        if self.phase == "launch":
            # Hold loaded drive until a witnessed return, including the grade
            if self.crossing is not None:
                self.phase = "rolling"
                self.departed = True
                self.retry = False
        # Sustained electrical anomalies outside the view cannot identify a
        # stall. Bound exposure without demanding any particular spatial share
        still: bool = (
            self.response_since is not None
            and p.still()
            and p.time >= self.response_since + REST
            # A newly occluded edge can stay fixed until the rear enters
            # the frame. Require correspondence before diagnosing a stall
            and (p.armed_at < self.started or p.forward >= p.armed_at)
        )
        if self.response_since is not None and (
            not feed.loaded()
            or (l.suspect_a is not None and max(feed.station, feed.far) >= l.suspect_a)
        ):
            if self.anomaly is None:
                self.anomaly = self.feed.last.source
            if t - self.anomaly >= l.breakaway and not still:
                return self.stop(
                    t, "unresolved load", terminal=True, since=self.anomaly
                )
        else:
            self.anomaly = None
        if self.response_since is not None and still:
            stall: float = max(self.response_since, p.since)
            # Charge each witnessed stationary span once. Do not keep
            # accruing stall time by rereading one frozen image
            self.suspect += max(0, p.time - max(self.accounted, stall))
            self.accounted = max(p.time, self.accounted)
            sustained: bool = (
                self.anomaly is not None and t - self.anomaly >= l.breakaway
            )
            if self.suspect >= l.exposure:
                return self.stop(t, "exposure", terminal=True)
            if sustained or p.time - stall >= (REST if self.departed else l.breakaway):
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
            return self.park(t, target)
        # A completed historical pair cannot authorize a live increase
        if self.phase == "launch" or (target != self.pwm and not self.steady):
            target = self.pwm
        elif target > self.pwm and (
            self.anomaly is not None
            or not feed.loaded()
            or l.suspect_a is None
            or max(feed.station, feed.far) >= min(l.suspect_a, margin)
            or i.rail is None
            or i.rail.source != self.rail.last.source
            or i.feed is None
            or i.feed.source != self.feed.last.source
        ):
            target = self.pwm
        return self.output(target)

    def reserve(self, crossing: float, earliest: float, plane: Plane) -> None:
        """Schedule from measured passage time, never declare a timed arrival."""
        l: Limits = self.limits
        self.approach_start = crossing + l.approach_cruise(self.pwm, earliest, plane)
        if self.pwm in l.transition and isfinite(plane.entry):
            self.slow = True

    def park(self, t: float, reference: int) -> Decision:
        """Keep the through route open until a stop fits inside the band."""
        l: Limits = self.limits
        p: Pose = self.pose
        self.phase = "approach"
        if self.approach_start is not None and t < self.approach_start:
            return self.output(reference)
        if self.crossing is not None:
            self.slow = True
        # Reserve the entire stopping error, including one tick and coast
        # variability. Choose the slower profile before entering the view
        if not self.slow:
            delay: float = (
                t - self.timeline.frames[-1].source if self.timeline.frames else LAG
            )
            speed: float = l.model.speeds[l.approach]
            if (
                NOISE_MM
                + speed * (l.model.drift * delay + l.model.coast_spread + PERIOD)
                > l.tolerance
            ):
                self.slow = True
        count: int = l.crawl if self.slow else l.approach
        if self.pwm != count and self.response.step.pwm and not self.steady:
            return self.output(self.pwm)
        state: Estimate | None = self.timeline.estimate
        if (
            state
            and p.armed
            and p.armed_at >= self.started
            and p.advances >= 2
            and state.v < 0
            and self.pwm == count
            and self.response_since is not None
            and state.source >= self.response_since + SETTLE
        ):
            self.phase = "dock"
            self.coast = -state.v * l.model.brake
            predicted: float = state.x - self.coast
            radius: float = state.radius - state.v * l.model.coast_spread
            goal: float = l.goal
            if self.final_return:
                # Once aligned, waiting for a narrower prediction would
                # drive past the only exit. Brake on the live estimate.
                # Actual rest and circuit evidence decide success
                if radius > l.tolerance or predicted + radius < l.goal - l.tolerance:
                    return self.stop(t, "missed parking window", terminal=True)
            if (
                abs(predicted - l.goal) + radius <= l.tolerance or self.final_return
            ) and predicted + state.v * (
                PERIOD / 2 if self.final_return else PERIOD
            ) <= goal:
                self.phase = "brake"
                return self.output(0)
        return self.output(count)


@dataclass
class Measurements:
    """No writer, actuator, deadline, clock access or recovery state."""

    study: Study
    passages: Passages
    max_amps: float
    history: History = field(default_factory=History)

    def observe(self, i: Inputs, pwm: int, start: float) -> float | None:
        """Drain delayed evidence without deciding, renewing or owning drive."""
        s: Study = self.study
        overflow: bool = (
            len(i.history) > BATCH or len(i.views) + int(i.view is not None) > BATCH
        )
        live: tuple[Sample[View], ...] = i.views[-BATCH:]
        if i.view:
            live = live[1 - BATCH :] + (i.view,)
        # A physical decision is already made. Only an ordered historical
        # bracket may advance the study or change its target on the next tick
        edge: float | None = None
        if overflow:
            self.passages.lost["ingress"] += 1
            self.passages.invalidate(i.now)
        else:
            edge = self.passages.update(i.now, start, live + i.history)
        cut: float = edge if edge is not None else self.passages.watermark - SPAN
        h: History = self.history
        if not h.collect(i.now, pwm, i.rail, i.feed, i.rails, i.feeds):
            self.passages.reject("electrical history overflow")
            self.history = History(cut=i.now)
            s.break_chain()
            return edge
        while h.pending and h.pending[0][0] <= cut:
            stamp, value = h.pending.pop(0)
            h.consume(s, stamp, value, self.max_amps)
        h.cut = max(h.cut, cut)
        if edge is not None:
            h.cross(s, edge, self.passages.radius or 0)
        return edge


class Controller:
    def __init__(self, motion: Motion, study: Study, passages: Passages) -> None:
        self.motion: Motion = motion
        self.measurements: Measurements = Measurements(
            study, passages, motion.limits.max_amps
        )
        self.progress: Progress = Progress()

    @property
    def study(self) -> Study:
        return self.measurements.study

    @property
    def passages(self) -> Passages:
        return self.measurements.passages

    def tick(self, i: Inputs) -> Decision:
        return self.commit(i.now, self.propose(i))

    def commit(self, now: float, d: Decision) -> Decision:
        if self.motion.pwm != d.pwm:
            self.measurements.history.collect(now, d.pwm, None, None)
        return self.motion.commit(now, d)

    def propose(self, i: Inputs) -> Decision:
        m: Motion = self.motion
        s: Study = self.study
        if s.stage == "hold":
            return m.stop(i.now, "insufficient margin", terminal=True)
        park: bool = s.stage == "park"
        dt: float = i.now - m.last if m.last is not None else 0
        speed: float = m.limits.model.speeds.get(m.pwm, 0)
        original: Inputs = i
        # On an overdue milestone or approach, let the live estimator use
        # fresh parallel observations too. Historical ones stay ledger-only
        if (park or self.progress.focus) and i.history:
            extra: tuple[Sample[View], ...] = tuple(
                f for f in i.history[-BATCH:] if i.now - LAG < f.source <= i.now
            )
            if extra:
                i = replace(i, views=(extra + i.views[-BATCH:])[-BATCH:])
        d: Decision = m.propose(i, s.target.pwm, park, s.target.max_a)
        if not m.started or (not d.pwm and park):
            return d
        if park:
            if d.crossing is not None and m.limits.return_drive:
                m.reserve(d.crossing, s.target.fastest, self.passages.plane)
            return self.check(i.now, dt, speed, d)
        prior: tuple[str, int] = (s.stage, s.index)
        edge: float | None = self.measure(original)
        d = replace(d, crossing=edge)
        if d.pwm and edge is not None and edge >= m.started and m.phase == "launch":
            m.phase = "rolling"
            m.retry = False
            m.departed = True
        if prior != (s.stage, s.index):
            self.progress = Progress()
            if s.stage == "park" and edge is not None:
                m.reserve(edge, s.target.fastest, self.passages.plane)
            return d
        return self.check(i.now, dt, speed, d) if d.pwm else d

    def measure(self, i: Inputs) -> float | None:
        self.measurements.passages.lag = EXTENDED if self.progress.focus else HISTORY
        return self.measurements.observe(i, self.motion.pwm, self.motion.started)

    def check(self, now: float, dt: float, speed: float, d: Decision) -> Decision:
        s: Study = self.study
        park: bool = s.stage == "park"
        rank: int = 0 if s.window.start is None else 1 + s.streak
        bound: float = self.motion.limits.approach_budget if park else s.target.slowest
        if self.progress.step(now, dt, speed, bound, rank, park):
            why: str = self.passages.last_rejection or "no resolved passage"
            last: float | None = self.passages.last_observed
            if last is None or now - last > bound + EXTENDED:
                why = "no recent observations"
            if park:
                why = "no supported braking window"
            elif not self.passages.reliable and self.passages.lost["late"]:
                why = "outside scoring history"
            return self.motion.stop(
                now, f"progress: {self.progress.needed}, {why}", terminal=True
            )
        return d
