################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Delayed scoring of measured response, independent of live protection."""

from __future__ import annotations

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
from dataclasses import field
from math import isfinite
from operator import itemgetter
from statistics import median

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.observations import Sample
from oasis_control.train.passages import DEPTH


# Preserve the established observation window (formerly four 73.53 ms
# time constants). Faster analog settling does not increase scan rate
SETTLE: float = 0.29412
# Same source freshness for scoring and live rail and feeder feedback
MAX_AGE: float = 0.25


@dataclass(frozen=True)
class Step:
    """Requested count, preceding request and settled baseline in volts."""

    pwm: int = 0
    old: int = 0
    baseline: float | None = None

    def matches(self, r: Rail, pwm: int) -> bool:
        if not r.matches(pwm):
            return False
        if r.count is not None or not self.old or not pwm:
            return True
        if self.baseline is None:
            return False
        # Fixed-drive median shifts reached four 13.435 mV bins.
        # Require five and at least half the nominal loaded change
        delta: float = 0.92 * (center_mv(pwm) - center_mv(self.old)) / 1000
        shift: float = r.volts - self.baseline
        return (shift if delta > 0 else -shift) >= max(5 * 0.013435, abs(delta) / 2)


@dataclass
class ResponseBand:
    """One step response. Fold once for protection and once in source order."""

    step: Step = Step()
    recent: deque[float] = field(default_factory=lambda: deque(maxlen=9))
    since: float | None = None
    last: float = -1
    qualified: bool = False

    @property
    def steady(self) -> bool:
        return (
            self.since is not None
            and len(self.recent) >= 3
            and self.last - self.since >= SETTLE
        )

    def change(self, pwm: int, old: int) -> None:
        self.step = Step(pwm, old, median(self.recent) if self.recent else None)
        self.recent.clear()
        self.since = None
        self.qualified = False

    def observe(self, t: float, r: Rail, pwm: int) -> bool:
        matches: bool = self.step.matches(r, pwm)
        if not matches or not pwm or t - self.last >= MAX_AGE:
            self.recent.clear()
            self.since = None
        self.last = t
        if matches and pwm:
            self.recent.append(r.volts)
            if self.since is None:
                self.since = t
            self.qualified |= self.steady
        return matches


Event = Rail | Feed | int


@dataclass
class History:
    """Source-time fold. A command is a boundary, never a confirmation."""

    pending: list[tuple[float, Event]] = field(default_factory=list)
    cut: float = -1
    demand: int = 0
    response: ResponseBand = field(default_factory=ResponseBand)
    load: float = -1
    valid: bool = False

    def add(self, t: float, value: Event) -> None:
        if t <= self.cut:
            return
        n: int = bisect_left(self.pending, t, key=itemgetter(0))
        while n < len(self.pending) and self.pending[n][0] == t:
            other: Event = self.pending[n][1]
            if type(value) is type(other):
                if value != other:
                    self.pending[n] = t, conflict(value)
                return
            # Feedback at the decision instant preceded dispatch.
            if isinstance(other, int):
                break
            n += 1
        self.pending.insert(n, (t, value))

    def collect(
        self,
        now: float,
        pwm: int,
        rail: Sample[Rail] | None,
        feed: Sample[Feed] | None,
        rails: tuple[Sample[Rail], ...] = (),
        feeds: tuple[Sample[Feed], ...] = (),
    ) -> bool:
        for sample in (*rails, *feeds, rail, feed):
            if (
                sample
                and sample.done is not None
                and 0 <= sample.source <= sample.received <= sample.done <= now
            ):
                self.add(sample.source, sample.value)
        if pwm != self.demand:
            self.add(now, pwm)
            self.demand = pwm
        return len(self.pending) <= 2 * DEPTH

    def consume(self, s: Study, stamp: float, value: Event, cap: float) -> None:
        band: ResponseBand = self.response
        if isinstance(value, int):
            band.change(value, band.step.pwm)
            self.valid = False
        elif isinstance(value, Rail):
            if stamp - band.last >= MAX_AGE:
                s.break_chain()
            count: int = band.step.pwm
            self.valid = (
                band.observe(stamp, value, count)
                and band.qualified
                and count == s.target.pwm
            )
            if self.valid:
                s.window.add(value.volts, None)
        else:
            if value.alarm or not all(
                isfinite(a) and 0 <= a <= cap for a in (value.station, value.far)
            ):
                self.load = -1
                s.break_chain()
                return
            if stamp - self.load >= MAX_AGE:
                s.break_chain()
            self.load = stamp
            s.window.add(None, value)
        if not self.valid and s.window.start is not None:
            s.break_chain()

    def cross(self, s: Study, edge: float, radius: float) -> None:
        if (
            self.valid
            and self.response.step.pwm == s.target.pwm
            and edge - min(self.response.last, self.load) < MAX_AGE
        ):
            s.cross(edge, radius)
        else:
            s.break_chain()


def conflict(value: Event) -> Event:
    if isinstance(value, Feed):
        return Feed(0, 0, True)
    return 0 if isinstance(value, int) else Rail(None, float("nan"))
