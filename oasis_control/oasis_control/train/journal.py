# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Finite ordered journal with explicit writer progress and bounded shutdown."""

from __future__ import annotations

import json
import time
from queue import Full
from queue import Queue
from threading import Thread
from typing import TextIO

from oasis_control.measurement.support import Row
from oasis_control.train.experiment import LEASE
from oasis_control.train.failures import Cleanup


class Journal:
    """Hand off immutable owner batches. Only the worker writes or closes."""

    def __init__(
        self, stream: TextIO, capacity: int = 256, *, drive: bool = False
    ) -> None:
        self.drive: bool = drive
        if capacity < 1:
            raise ValueError("Invalid journal capacity")
        self.stream: TextIO = stream
        self.closing: bool = False
        self.pending: Queue[Row | None] = Queue(capacity)
        self.peak: int = 0
        self.written: int = 0
        self.bytes_written: int = 0
        self.offered: int = 0
        self.progress: float = time.monotonic_ns() / 1e9
        self.error: BaseException | None = None
        self.worker: Thread = Thread(target=self.consume, daemon=True)
        self.worker.start()

    def consume(self) -> None:
        try:
            try:
                while (row := self.pending.get()) is not None:
                    # ASCII JSON plus a single LF on Station
                    line: str = (
                        json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n"
                    )
                    if self.stream.write(line) != len(line):
                        raise OSError("Incomplete owner record")
                    self.bytes_written += len(line)
                    self.written += 1
                    self.progress = time.monotonic_ns() / 1e9
                    if self.closing and self.pending.empty():
                        break
            finally:
                cleanup: Cleanup = Cleanup()
                with cleanup.attempt("owner file close"):
                    self.stream.close()
                cleanup.finish()
        except BaseException as exc:
            self.error = exc

    def check(self) -> None:
        if self.error is not None:
            raise RuntimeError(f"Owner journal: {self.error!r}") from self.error
        # Drive feedback uses the source clocks, independently of file I/O.
        # A slow writer can consume the bounded queue, never delay a renewal.
        if (
            not self.drive
            and self.offered > self.written
            and time.monotonic_ns() / 1e9 - self.progress >= LEASE
        ):
            raise TimeoutError("Owner journal stalled")

    def offer(self, row: Row) -> None:
        self.check()
        try:
            self.pending.put_nowait(row)
        except Full as exc:
            raise BufferError("Owner journal full") from exc
        self.offered += 1
        self.peak = max(self.peak, self.pending.qsize())

    def close(self) -> None:
        try:
            if self.worker.is_alive():
                self.pending.put(None, timeout=LEASE)
        except Full as exc:
            self.closing = True
            raise TimeoutError("Owner journal drain full") from exc
        self.worker.join(LEASE)
        if self.worker.is_alive():
            raise TimeoutError("Owner journal closure stalled")
        self.check()
        if self.written != self.offered:
            raise RuntimeError("Incomplete owner journal")
