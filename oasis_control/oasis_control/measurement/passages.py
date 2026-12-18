################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Debounce a binary visibility stream without inferring vehicle geometry."""

from __future__ import annotations

from dataclasses import dataclass


# A single contrary frame at the station camera rate is often transient
DEFAULT_DEBOUNCE: int = 2

# Maximum tolerated observation gap or transport age in nanoseconds
DEFAULT_GAP_NS: int = 500_000_000


@dataclass(frozen=True)
class Transition:
    """First matching observation and later confirmation, in Unix nanoseconds."""

    kind: str
    source_ns: int | None
    received_ns: int


@dataclass(frozen=True)
class Passage:
    """A bounded occlusion or a fragment. Times are original source ns."""

    obscured_ns: int | None
    visible_ns: int | None
    status: str

    @property
    def duration_ns(self) -> int | None:
        if self.obscured_ns is None or self.visible_ns is None:
            return None
        return self.visible_ns - self.obscured_ns


class PassageDetector:
    """Only pair confirmed edges within one uninterrupted observation window."""

    def __init__(
        self, debounce: int = DEFAULT_DEBOUNCE, gap_ns: int = DEFAULT_GAP_NS
    ) -> None:
        if debounce < 1 or gap_ns <= 0:
            raise ValueError("Debounce and maximum gap must be positive")
        self.debounce: int = debounce
        self.gap_ns: int = gap_ns
        self.passages: list[Passage] = []
        self._last_ns: int | None = None
        self._receipt_ns: int | None = None
        self._visible: bool | None = None
        self._obscured_ns: int | None = None
        self._candidate: bool | None = None
        self._first_ns: int | None = None
        self._count: int = 0

    def interrupt(self, reason: str, received_ns: int) -> Transition:
        """Break continuity on loss, stale data or a change of publisher."""
        if self._visible is False:
            self.passages.append(Passage(self._obscured_ns, None, reason))
        self._visible = self._candidate = None
        self._obscured_ns = self._first_ns = None
        self._count = 0
        return Transition(reason, self._last_ns, received_ns)

    def observe(
        self, visible: bool | None, source_ns: int | None, received_ns: int
    ) -> list[Transition]:
        events: list[Transition] = []
        if type(visible) is not bool:
            return [self.interrupt("invalid_observation", received_ns)]
        if source_ns is None or source_ns <= 0:
            return [self.interrupt("missing_stamp", received_ns)]
        if self._last_ns is not None and source_ns <= self._last_ns:
            return [self.interrupt("nonmonotonic_stamp", received_ns)]
        if abs(received_ns - source_ns) > self.gap_ns:
            return [self.interrupt("stale_or_clock_skew", received_ns)]
        if self._receipt_ns is not None and received_ns < self._receipt_ns:
            events.append(self.interrupt("receipt_clock_jump", received_ns))
        elif (
            self._last_ns is not None and source_ns - self._last_ns > self.gap_ns
        ) or (
            self._receipt_ns is not None
            and received_ns - self._receipt_ns > self.gap_ns
        ):
            events.append(self.interrupt("gap", received_ns))
        self._last_ns = source_ns
        self._receipt_ns = received_ns

        if self._candidate is not None and visible != self._candidate:
            events.append(Transition("debounced", self._first_ns, received_ns))
            self._candidate = None
            self._count = 0
        if visible == self._visible:
            return events
        if self._candidate is None:
            self._candidate = visible
            self._first_ns = source_ns
        self._count += 1
        if self._count < self.debounce:
            return events

        edge_ns: int | None = self._first_ns
        if self._visible is None:
            kind: str = "initial_visible" if visible else "initial_obscured"
        elif visible:
            kind = "visible"
            status: str = (
                "initial_occlusion" if self._obscured_ns is None else "complete"
            )
            self.passages.append(Passage(self._obscured_ns, edge_ns, status))
            self._obscured_ns = None
        else:
            kind = "obscured"
            self._obscured_ns = edge_ns
        self._visible = visible
        self._candidate = None
        self._count = 0
        events.append(Transition(kind, edge_ns, received_ns))
        return events

    def finish(self, end_ns: int) -> list[Transition]:
        if self._receipt_ns is None:
            return [self.interrupt("missing", end_ns)]
        if end_ns - self._receipt_ns > self.gap_ns:
            return [self.interrupt("stale", end_ns)]
        if self._visible is False or self._candidate is not None:
            return [self.interrupt("incomplete", end_ns)]
        return []


@dataclass(frozen=True)
class Crossing:
    """Witnessed landmark in a given direction, including its exposure time."""

    stamp_ns: int
    edge: str
    direction: int


def intervals(crossings: list[Crossing | None]) -> list[float | None]:
    """Adjacent equivalent edges in seconds. Explicit unknowns break the chain."""
    return [
        (
            (b.stamp_ns - a.stamp_ns) / 1e9
            if a
            and b
            and a.edge
            and a.edge == b.edge
            and a.direction == b.direction
            and a.direction in (-1, 1)
            and 0 < a.stamp_ns < b.stamp_ns
            else None
        )
        for a, b in zip(crossings, crossings[1:])
    ]
