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
from dataclasses import dataclass
from dataclasses import field
from math import isfinite
from operator import itemgetter
from typing import TYPE_CHECKING

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.motor01 import Study
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.passages import DEPTH


if TYPE_CHECKING:
    from oasis_control.train.control import Inputs
    from oasis_control.train.control import Motion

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
class History:
    """Order command boundaries and both source clocks up to the optical cut."""

    pending: list[tuple[float, Rail | Feed | Step]] = field(default_factory=list)
    cut: float = -1
    changed: float = -1
    confirmed: bool = False
    setting: Step = Step()
    volts: float = -1
    load: float = -1
    valid: bool = False

    def add(self, t: float, value: Rail | Feed | Step) -> None:
        if t <= self.cut:
            return
        n: int = bisect_left(self.pending, t, key=itemgetter(0))
        while n < len(self.pending) and self.pending[n][0] == t:
            other: Rail | Feed | Step = self.pending[n][1]
            if type(value) is type(other):
                if value != other:
                    # Conflicting reports invalidate this stamp
                    self.pending[n] = (
                        t,
                        (
                            Feed(0, 0, True)
                            if isinstance(value, Feed)
                            else Rail(None, float("nan"))
                        ),
                    )
                return
            n += 1
        self.pending.insert(n, (t, value))

    def score(
        self,
        s: Study,
        i: Inputs,
        m: Motion,
        cut: float,
        edge: float | None,
        radius: float | None,
    ) -> bool:
        if m.changed != self.changed:
            self.changed = m.changed
            self.confirmed = False
            self.add(m.changed, Step())
        if m.qualified and not self.confirmed:
            self.confirmed = True
            self.add(i.now, m.transition)
        for sample in (i.rail, i.feed):
            if (
                sample
                and sample.done is not None
                and 0 <= sample.source <= sample.received <= sample.done <= i.now
            ):
                self.add(sample.source, sample.value)
        # Two sensor streams plus rare changes. Never silently evict data
        if len(self.pending) > 2 * DEPTH:
            self.pending.clear()
            self.cut = i.now
            self.valid = self.confirmed = False
            self.setting = Step()
            s.break_chain()
            return False
        while self.pending and self.pending[0][0] <= cut:
            stamp, value = self.pending.pop(0)
            if isinstance(value, Step):
                self.setting = value
                self.valid = False
            elif isinstance(value, Rail):
                if stamp - self.volts >= MAX_AGE:
                    s.break_chain()
                self.volts = stamp
                self.valid = self.setting.pwm == s.target.pwm and self.setting.matches(
                    value, s.target.pwm
                )
                if self.valid:
                    s.window.add(value.volts, None)
            else:
                if value.alarm or not all(
                    isfinite(a) and 0 <= a <= m.limits.max_amps
                    for a in (value.station, value.far)
                ):
                    self.load = -1
                    s.break_chain()
                    continue
                if stamp - self.load >= MAX_AGE:
                    s.break_chain()
                self.load = stamp
                s.window.add(None, value)
            if not self.valid and s.window.start is not None:
                s.break_chain()
        self.cut = max(self.cut, cut)
        if edge is not None:
            if self.valid and edge - min(self.volts, self.load) < MAX_AGE:
                s.cross(edge, radius or 0)
            else:
                s.break_chain()
        return True
