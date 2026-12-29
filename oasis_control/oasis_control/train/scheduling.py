# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Optional Linux thread placement and bounded idle timing observations."""

from __future__ import annotations

import os
import sys
from collections import deque
from collections.abc import Callable

from oasis_control.measurement.support import Row


def place(cpu: int, allowed: set[int], *, observer: bool) -> set[int]:
    """Keep the owner and optical worker on disjoint eligible CPUs."""
    if cpu not in allowed or len(allowed) < 2:
        raise ValueError("Station needs an eligible owner and observer CPU")
    return allowed - {cpu} if observer else {cpu}


def bind(allowed: set[int], *, observer: bool) -> None:
    """Change only the calling thread. New observer threads inherit its mask."""
    value: str | None = os.environ.get("OASIS_STATION_OWNER_CPU")
    if sys.platform == "linux" and value is not None:
        mask: set[int] = place(int(value), allowed, observer=observer)
        os.sched_setaffinity(0, mask)
        if os.sched_getaffinity(0) != mask:
            raise RuntimeError("Station CPU placement changed")


class Cadence:
    """One monotonic deadline, no queued expirations or catch-up calls."""

    def __init__(self, period_s: float) -> None:
        self.period_ns: int = round(period_s * 1_000_000_000)
        if self.period_ns <= 0:
            raise ValueError("Need a positive input period")
        self.due_ns: int = 0

    def wait(self, clock: Callable[[], int], run: Callable[[], None]) -> float:
        now: int = clock()
        if not self.due_ns:
            self.due_ns = now + self.period_ns
        elif now >= self.due_ns:
            self.due_ns = now + self.period_ns
            run()
            now = clock()
            # Skip elapsed deadlines. Always allow pending input and fault
            # callbacks to run before another turn.
            if now >= self.due_ns:
                self.due_ns += (
                    1 + (now - self.due_ns) // self.period_ns
                ) * self.period_ns
        return (self.due_ns - now) / 1_000_000_000


class Schedule:
    """Idle diagnostics only. No I/O, waits, commands or measurement ownership."""

    def __init__(self) -> None:
        # Two seconds at 20 Hz and 30 Hz with margin for the read interval.
        # Limit the serialized diagnostic portion of a local status datagram.
        self.cycles: deque[tuple[int, ...]] = deque(maxlen=48)
        self.frames: deque[tuple[int | None, ...]] = deque(maxlen=72)
        self.ticks: int = 0
        self.results: int = 0

    def frame(self, timing: Row, valid: bool, direct: bool) -> None:
        self.results += 1
        self.frames.append(
            (
                self.results,
                timing["source"],
                timing["sequence"],
                timing["callback"],
                timing["publish"],
                timing["receipt"],
                timing["entry"],
                timing["decoded_ns"],
                timing["pixels_ns"],
                timing["detected_ns"],
                timing["done"],
                timing["owner_rx_ns"],
                timing["owner"],
                timing.get("cpu_ns"),
                int(valid),
                int(direct),
            )
        )

    def cycle(
        self,
        wall: int,
        start: tuple[int, ...],
        polled: tuple[int, ...],
        views: tuple[int, ...],
        end: tuple[int, ...],
        source: int,
    ) -> None:
        self.ticks += 1
        self.cycles.append(
            (
                self.ticks,
                wall,
                source,
                *start[:4],
                *polled[:2],
                *views[:2],
                *end[:4],
            )
        )

    def snapshot(self) -> Row:
        return {"cycles": list(self.cycles), "frames": list(self.frames)}
