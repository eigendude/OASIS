################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""One dynamic owner with one bounded, ordered local evidence writer."""

from __future__ import annotations

import json
from collections import deque
from concurrent.futures import Future
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from pathlib import Path

from .archive import Record
from .archive import encode
from .archive import positive
from .fusion import Fusion
from .journal import Journal
from .retention import History
from .smoothing import Trajectory


class Stream:
    """Observation-time intake and caller-scheduled ticks, with no ROS I/O.

    Only the association owner calls public methods. Give it an exclusive
    directory. Source retention and query retention have separate budgets.
    Completion and overrun counters refer to local jobs, never exposures.
    """

    def __init__(
        self,
        tracker: Fusion,
        directory: Path,
        *,
        max_entries: int,
        max_bytes: int,
        max_age_ns: int,
        source_capacity: int,
        source_bytes: int,
    ) -> None:
        positive(max_entries, max_bytes, max_age_ns, source_capacity, source_bytes)
        self.tracker = tracker
        self.max_age_ns = max_age_ns
        self.capacity = source_capacity
        self.source_bytes = source_bytes
        self.busy = 0
        self.stale = 0
        self.committed = 0
        self.rejected_sources = 0
        self._last = 0
        self._jobs: deque[Future[str]] = deque()
        self._pending: tuple[Future[Record], Trajectory, int, int] | None = None
        self._worker = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="world-store"
        )
        self._stack = ExitStack()
        self._failed = False
        self._closed = False

        # Open and close on the SQLite thread, outside the running loop
        def open_stores() -> tuple[History, Journal]:
            try:
                receipts = self._stack.enter_context(
                    History(directory, max_entries=max_entries, max_bytes=source_bytes)
                )
                journal = self._stack.enter_context(
                    Journal(directory, max_entries=max_entries, max_bytes=max_bytes)
                )
                return receipts, journal
            except BaseException:
                self._stack.close()
                raise

        try:
            self._receipts, self._journal = self._worker.submit(open_stores).result()
        except BaseException:
            self._worker.shutdown()
            raise

    def __enter__(self) -> Stream:
        return self

    def __exit__(self, *args: object) -> None:
        self.close()

    def _check(self) -> None:
        if self._failed or self._closed:
            raise RuntimeError("World writer unavailable")

    def _receipt(self, raw: bytes) -> str:
        return self._receipts.save(json.loads(raw))

    def save(self, record: Record) -> None:
        """Optional StationObserver sink. Only receipts() returns durable IDs."""
        self._check()
        if len(self._jobs) >= self.capacity:
            self.rejected_sources += 1
            raise BufferError("Undrained source evidence")
        raw = encode(record)
        if len(raw) > self.source_bytes:
            self.rejected_sources += 1
            raise BufferError("Oversized source evidence")
        self._jobs.append(self._worker.submit(self._receipt, raw))

    def receipts(self) -> list[str]:
        """Drain committed source digests in submission order without waiting."""
        self._check()
        done: list[str] = []
        while self._jobs and self._jobs[0].done():
            try:
                done.append(self._jobs.popleft().result())
            except Exception:
                self._failed = True
                self.tracker.cut("station")
                raise
        return done

    def _write(self, full: Record, solution: Trajectory) -> Record:
        # A private query copy and frozen row tuple, no access to the window
        return self._journal.commit(self._journal.builder.prepare(full, solution))

    def tick(self, now: int) -> bool:
        """Request one output at the actual ns. No queue of missed ticks."""
        self._check()
        self.tracker._guard(now)
        if self._last == now or self._pending is not None:
            self.busy += 1
            return False
        self._last = now
        full = self.tracker.query(now)
        if full is None:
            return False
        sol = self.tracker.solve(now)
        if sol is None:
            raise ValueError("Lost query support")
        self._pending = (
            self._worker.submit(self._write, full, sol),
            sol,
            now,
            self.tracker.window.withdrawals,
        )
        return True

    @property
    def ready(self) -> bool:
        """True if poll can consume a completed query or its error."""
        return self._pending is not None and self._pending[0].done()

    def poll(self, now: int) -> Record | None:
        """Recheck expiry and provenance even on silence and late commits."""
        self._check()
        self.tracker._guard(now)
        if self._pending is None or not self._pending[0].done():
            return None
        job, solution, submitted, generation = self._pending
        self._pending = None
        try:
            receipt = job.result()
            # A failed earlier receipt cannot be bypassed by a later commit
            for source in self._jobs:
                if source.done() and source.exception() is not None:
                    self.tracker.cut("station")
                    source.result()
        except Exception:
            self._failed = True
            raise
        self.committed += 1
        # A later ordinary receipt does not invalidate an as-of snapshot.
        # Any explicit withdrawal, registration cut or aged support does.
        window = self.tracker.window
        if (
            now - submitted >= self.max_age_ns
            or window.withdrawals != generation
            or now - solution.times[0] > window.policy.lag_ns
            or now - solution.observed_ns > window.policy.forecast_ns
            or now - solution.anchor_ns > window.policy.blind_ns
        ):
            self.stale += 1
            return None
        return receipt

    def close(self) -> None:
        """Drain once during teardown. Never publish late completions."""
        if self._closed:
            return
        self._closed = True
        try:
            self._worker.submit(self._stack.close).result()
            for job in self._jobs:
                job.result()
            if self._pending:
                self._pending[0].result()
                self.stale += 1
                self.committed += 1
        finally:
            self._worker.shutdown()
