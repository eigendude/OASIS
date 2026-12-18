################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Compare measured rail and feeder observations against explicit demand."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from oasis_control.train.incidents import MS
from oasis_control.train.incidents import Conditions
from oasis_control.train.incidents import Thresholds


@dataclass(frozen=True)
class Pair:
    """Simultaneous RMS magnitudes in amperes, with a common header in ns."""

    stamp: int
    station: float
    far: float

    @property
    def share(self) -> float:
        # Relative index only. RMS magnitudes do not add as waveforms
        return self.station / (self.station + self.far)


class Electrical:
    """Evaluate each new voltage or complete feeder pair at most once."""

    def __init__(self, limits: Thresholds, events: Conditions) -> None:
        self.cfg: Thresholds = limits
        self.events: Conditions = events
        self.voltage: tuple[int, float] | None = None
        self._drive_start: int | None = None
        self._transition: int = 0
        self._direction: int = 0
        self._last_pair: int | None = None
        self._pairs: deque[Pair] = deque()
        self._targets: deque[tuple[int, float]] = deque()
        self._low: deque[int] = deque(maxlen=limits.contact_pairs * 2)

    def break_pairs(self, reason: str) -> None:
        self._pairs.clear()
        self._low.clear()
        self._last_pair = None
        for name in ("contact_loss", "share_shift"):
            self.events.end((name, "feeders"), reason)

    def lose_voltage(self) -> None:
        self.break_pairs("evidence_lost")
        self.events.end(("voltage_loss", "rail"), "evidence_lost")
        self.voltage = None

    def reset(self) -> None:
        self.lose_voltage()
        self._drive_start = None
        self._targets.clear()
        self.events.phase = "unknown"
        self._direction = 0

    def command(self, stamp: int, target: float, mode: str, inhibited: bool) -> None:
        e: Conditions = self.events
        old: float = e.target
        threshold: float = self.cfg.demand_v
        sign: int = 1 if target > 0 else -1 if target < 0 else 0
        settled: bool = stamp - self._transition >= self.cfg.settle_ms * MS
        if mode != e.mode or inhibited:
            self.break_pairs("mode_change")
            self._targets.clear()
            self._drive_start = None
        if inhibited:
            e.phase = "inhibited"
        elif target == 0:
            if old != 0:
                self._transition = stamp
            if old != 0 or (not settled and e.phase == "braking"):
                e.phase = "braking"
            else:
                e.phase = "stationary"
                self._direction = 0
        elif self._direction and sign != self._direction:
            e.phase = "reversing"
            self._transition = stamp
        elif old == 0 or e.phase in ("inhibited", "unknown"):
            e.phase = "accelerating"
            self._transition = stamp
        elif abs(target) - abs(old) > self.cfg.target_span_v:
            e.phase = "accelerating"
            self._transition = stamp
        elif abs(old) - abs(target) > self.cfg.target_span_v:
            e.phase = "braking"
            self._transition = stamp
        elif settled:
            e.phase = "forward" if sign > 0 else "reverse"

        if sign:
            self._direction = sign
        if inhibited or abs(target) < threshold or old * target <= 0:
            self._drive_start = None
            e.end(("voltage_loss", "rail"), "demand_changed")
            self._pairs.clear()
            e.end(("share_shift", "feeders"), "demand_changed")
        if not inhibited and abs(target) >= threshold and self._drive_start is None:
            self._drive_start = stamp
        e.target = target
        e.mode = mode
        self._targets.append((stamp, target))
        # Keep one command preceding the comparison window
        cutoff: int = stamp - (self.cfg.share_window_ms + self.cfg.continuity_ms) * MS
        while len(self._targets) > 1 and self._targets[1][0] < cutoff:
            self._targets.popleft()

    def rail(self, stamp: int, measured: float) -> None:
        e: Conditions = self.events
        if self.voltage and stamp - self.voltage[0] > self.cfg.continuity_ms * MS:
            e.end(("voltage_loss", "rail"), "evidence_lost")
            self.break_pairs("evidence_lost")
        self.voltage = (stamp, measured)
        if (
            self._drive_start is None
            or stamp - self._drive_start < self.cfg.settle_ms * MS
        ):
            return
        aligned: float = measured if e.target > 0 else -measured
        e.check(
            "voltage_loss",
            "rail",
            aligned < self.cfg.low_v,
            stamp,
            count=self.cfg.low_voltage_samples,
            rail_v=measured,
        )

    def pair(self, pair: Pair) -> None:
        stamp: int = pair.stamp
        cfg: Thresholds = self.cfg
        e: Conditions = self.events
        if (
            self._last_pair is not None
            and stamp - self._last_pair > cfg.continuity_ms * MS
        ):
            self.break_pairs("evidence_lost")
        self._last_pair = stamp
        if (
            self.voltage is None
            or abs(stamp - self.voltage[0]) > cfg.alignment_ms * MS
            or not self._targets
            or abs(stamp - self._targets[-1][0]) > cfg.alignment_ms * MS
            or e.phase == "inhibited"
        ):
            self.break_pairs("evidence_lost")
            return
        rail: float = self.voltage[1]
        idle: bool = pair.station < cfg.station_idle_a and pair.far < cfg.far_idle_a
        driven: bool = abs(rail) >= cfg.driven_v and abs(e.target) >= cfg.demand_v
        if idle:
            # A sustained open load may persist through rapid attempts in
            # both directions. Never count a release as new drive evidence
            self._low.append(stamp if driven else 0)
        else:
            self._low.clear()
        evidence: list[int] = [ts for ts in self._low if ts]
        # End on a measured return of load, or after a full window
        # without drive. Brief direction changes cannot prove recovery
        sustained: bool = bool(evidence) and ("contact_loss", "feeders") in e.active
        e.check(
            "contact_loss",
            "feeders",
            sustained or (driven and len(evidence) >= cfg.contact_pairs),
            evidence[0] if evidence else stamp,
            station_a=pair.station,
            far_a=pair.far,
            rail_v=rail,
            resolution="load_returned" if not idle else "demand_changed",
        )
        self._share(pair, rail, driven)

    def _share(self, pair: Pair, rail: float, driven: bool) -> None:
        cfg: Thresholds = self.cfg
        stamp: int = pair.stamp
        # For 10 Hz samples use the nearest prior reading to the window,
        # allowing up to half a nominal sampling period of jitter
        cutoff: int = stamp - cfg.share_window_ms * MS
        tolerance: int = min(50 * MS, cfg.share_window_ms * MS // 2)
        while self._pairs and self._pairs[0].stamp < cutoff - tolerance:
            self._pairs.popleft()
        if not driven or self.events.target * rail <= 0 or pair.station + pair.far <= 0:
            self._pairs.clear()
        previous: Pair | None = min(
            self._pairs, key=lambda p: abs(p.stamp - cutoff), default=None
        )
        if driven and self.events.target * rail > 0 and pair.station + pair.far > 0:
            self._pairs.append(pair)
        if previous is None or abs(previous.stamp - cutoff) > tolerance:
            self.events.end(("share_shift", "feeders"), "window_ended")
            return
        targets: list[float] = [v for ts, v in self._targets if ts >= previous.stamp]
        targets.append(
            next(
                (v for ts, v in reversed(self._targets) if ts <= previous.stamp),
                self.events.target,
            )
        )
        change: float = pair.share - previous.share
        before: float = previous.far if change > 0 else previous.station
        after: float = pair.far if change > 0 else pair.station
        shifted: bool = (
            abs(change) >= cfg.share_step
            and before > 0
            and after <= before * (1 - cfg.current_drop)
            and max(targets) - min(targets) <= cfg.target_span_v
        )
        self.events.check(
            "share_shift",
            "feeders",
            shifted,
            stamp,
            severity="review",
            count=cfg.share_samples,
            reference_ns=previous.stamp,
            station_fraction=pair.share,
            change=change,
            station_a=pair.station,
            far_a=pair.far,
            previous_station_a=previous.station,
            previous_far_a=previous.far,
            rail_v=rail,
        )
