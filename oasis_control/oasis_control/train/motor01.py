################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fixed-count flying lap study. The caller supplies the qualified ladder."""

from __future__ import annotations

from collections import Counter
from collections import deque
from dataclasses import dataclass
from dataclasses import field
from statistics import mean

from oasis_control.measurement.electrical import center_mv
from oasis_control.train.observations import Feed


TARGET_S: float = 20.0


@dataclass(frozen=True)
class Setting:
    """Prequalified D5 count with single-lap time bounds and max feeder RMS A."""

    pwm: int
    fastest: float
    slowest: float
    max_a: float

    def __post_init__(self) -> None:
        """Exclude two laps that could be mistaken for one."""
        if not (
            0 < self.pwm <= 255
            and 0 < self.fastest < self.slowest < 2 * self.fastest
            and self.max_a > 0
        ):
            raise ValueError("Need a non-aliasing single-lap envelope")


@dataclass(frozen=True)
class Lap:
    """Witnessed rear-to-rear lap. Electrical means are sample averages."""

    stage: str
    pwm: int
    seconds: float
    request_mv: int
    volts: float
    station_a: float
    far_a: float
    peak_a: float
    direction: int = 1
    # Sum of the two empirical timestamp allowances in seconds
    uncertainty: float = 0


@dataclass
class Window:
    start: float | None = None
    radius: float = 0
    voltage: float = 0
    readings: int = 0
    station: float = 0
    far: float = 0
    pairs: int = 0
    peak: float = 0

    def add(self, volts: float | None, feed: Feed | None) -> None:
        if volts is not None:
            self.voltage += volts
            self.readings += 1
        if feed:
            self.pairs += 1
            self.station += feed.station
            self.far += feed.far
            self.peak = max(self.peak, feed.station, feed.far)


@dataclass
class Study:
    """Reference first in the configuration, run last after a separate repeat."""

    settings: tuple[Setting, ...]
    stage: str = "search"
    index: int = 1
    winner: int = 1
    best: float = float("inf")
    # The decision path needs only a consecutive pair. Report owns the archive
    laps: deque[Lap] = field(default_factory=lambda: deque(maxlen=2))
    scored: int = 0
    window: Window = field(default_factory=Window)
    streak: int = 0
    excluded: int = 0
    exclusions: Counter[str] = field(default_factory=Counter)

    def __post_init__(self) -> None:
        """Validate the required prefix without qualifying new counts."""
        counts: list[int] = [s.pwm for s in self.settings]
        if counts == [59]:
            self.index = self.winner = 0
            return
        if (
            counts[:2] != [55, 59]
            or counts != sorted(set(counts))
            or counts[:4] != [55, 59, 64, 68][: len(counts[:4])]
        ):
            raise ValueError("Expected qualified reference and ascending search ladder")

    @property
    def target(self) -> Setting:
        return self.settings[self.index]

    def break_chain(self) -> None:
        if self.window.start is not None:
            self.excluded += 1
            self.exclusions["drive interruption"] += 1
        self.window = Window()
        self.streak = 0

    def progress(self, stamp: float) -> tuple[float, float] | None:
        """Elapsed lap fractions conditional on uninterrupted steady running."""
        if self.window.start is None:
            return None
        elapsed: float = stamp - self.window.start
        return elapsed / self.target.slowest, elapsed / self.target.fastest

    def cross(self, stamp: float, radius: float = 0) -> None:
        """Count only adjacent steady crossings. A missed lap cannot alias one."""
        w: Window = self.window
        s: Setting = self.target
        self.window = Window(stamp, radius)
        if w.start is None:
            return
        dt: float = stamp - w.start
        error: float = w.radius + radius
        single: bool = s.fastest <= dt - error and dt + error <= s.slowest
        if not single or not w.readings or not w.pairs:
            self.excluded += 1
            self.exclusions[
                "outside single lap" if not single else "missing electrical"
            ] += 1
            self.streak = 0
            return
        self.laps.append(
            Lap(
                self.stage,
                s.pwm,
                dt,
                center_mv(s.pwm),
                w.voltage / w.readings,
                w.station / w.pairs,
                w.far / w.pairs,
                w.peak,
                uncertainty=error,
            )
        )
        self.scored += 1
        self.streak += 1
        if self.streak == 2:
            self.select()

    def select(self) -> None:
        """Choose the next qualified request from a completed pair."""
        s: Setting = self.target
        pair: deque[Lap] = self.laps
        pace: float = mean(l.seconds for l in pair)
        # Require headroom for another entire observed repeat spread
        spread: float = abs(pair[0].seconds - pair[1].seconds)
        margin: bool = (
            s.fastest + spread < pace < s.slowest - spread
            and max(l.peak_a for l in pair) < s.max_a
        )
        self.window = Window()
        self.streak = 0
        if len(self.settings) == 1:
            self.stage = "park"
        elif not margin and self.stage != "search":
            self.stage = "hold"
        elif self.stage == "search":
            improved: bool = pace < self.best
            if improved and margin:
                self.winner, self.best = self.index, pace
            if (
                margin
                and improved
                and pace > TARGET_S
                and self.index + 1 < len(self.settings)
            ):
                self.index += 1
            elif self.best == float("inf"):
                self.stage = "hold"
            else:
                self.stage = "separate"
                self.index = self.winner - 1
        elif self.stage == "separate":
            self.stage, self.index = "repeat", self.winner
        elif self.stage == "repeat":
            self.stage, self.index = "reference", 0
        else:
            self.stage = "park"
