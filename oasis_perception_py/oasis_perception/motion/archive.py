################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Ordered file output without putting storage in the perception callback."""

from __future__ import annotations

from collections.abc import Callable
from queue import Full
from queue import Queue
from threading import Thread
from types import TracebackType


class Archive:
    """Single producer, single writer. Failure terminates the observation."""

    def __init__(self) -> None:
        # Two jobs per exposure at 15 Hz. Absorb brief filesystem jitter,
        # then fail instead of silently skipping frames or growing memory.
        self.pending: Queue[Callable[[], None] | None] = Queue(8)
        self.failure: Exception | None = None
        self.thread: Thread = Thread(target=self._run, name="camera-archive")

    def __enter__(self) -> Archive:
        """Start the writer."""
        self.thread.start()
        return self

    def _run(self) -> None:
        while (work := self.pending.get()) is not None:
            try:
                work()
            except Exception as exc:
                self.failure = self.failure or exc

    def check(self) -> None:
        if self.failure is not None:
            raise RuntimeError("Camera archive write failed") from self.failure

    def submit(self, work: Callable[[], None]) -> None:
        self.check()
        try:
            self.pending.put_nowait(work)
        except Full as exc:
            raise RuntimeError("Camera archive backlog exceeded capacity") from exc

    def __exit__(
        self,
        kind: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        """Drain pending jobs and propagate any write failure."""
        self.pending.put(None)
        self.thread.join()
        if exc is None:
            self.check()
