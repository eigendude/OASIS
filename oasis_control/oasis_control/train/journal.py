# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Finite ordered journal with explicit writer progress and bounded shutdown."""

from __future__ import annotations

import json
import os
import time
from collections.abc import Iterator
from pathlib import Path
from queue import Full
from queue import Queue
from threading import Thread
from typing import TextIO

from oasis_control.measurement.support import Row
from oasis_control.train.experiment import LEASE
from oasis_control.train.failures import Cleanup


# Session 1798151574338520855 produced about 150 KiB/s. Bound queued
# ASCII to 8 MiB (about 54 s at that rate) and cap small records separately.
DRIVE_BYTES: int = 8 * 1024 * 1024
DRIVE_ROWS: int = 2048


class Journal:
    """Hand off immutable owner batches. Only the worker writes or closes."""

    def __init__(
        self, stream: TextIO | Path, capacity: int = 256, *, drive: bool = False
    ) -> None:
        self.drive: bool = drive
        if capacity < 1:
            raise ValueError("Invalid journal capacity")
        self.stream: TextIO | Path = stream
        self.closing: bool = False
        self.pending: Queue[Row | None] = Queue(capacity)
        self.peak: int = 0
        self.written: int = 0
        self.bytes_written: int = 0
        self.offered: int = 0
        self.progress: float = time.monotonic_ns() / 1e9
        self.error: BaseException | None = None
        self.encoded: Queue[str | None] | None = None
        self.encoder: Thread | None = None
        if drive:
            # Reserve one entry for shutdown even at the backlog limit
            self.encoded = Queue(DRIVE_ROWS + 1)
            self.encoder = Thread(target=self.encode, daemon=True)
            self.encoder.start()
        self.worker: Thread = Thread(target=self.consume, daemon=True)
        self.worker.start()

    def lines(self) -> Iterator[str]:
        while (row := self.pending.get()) is not None:
            # ASCII JSON plus a single LF on Station
            yield json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n"
            if self.closing and self.pending.empty():
                break

    def encode(self) -> None:
        """Keep draining drive receipts even while the file write is blocked."""
        assert self.encoded is not None
        total: int = 0
        try:
            for line in self.lines():
                if self.error is not None:
                    break
                total += len(line)
                # One producer. Only a completed write returns byte credit.
                if (
                    total - self.bytes_written > DRIVE_BYTES
                    or self.encoded.qsize() >= DRIVE_ROWS
                ):
                    raise BufferError("Drive journal storage backlog full")
                self.encoded.put_nowait(line)
        except BaseException as exc:
            self.error = exc
        finally:
            self.encoded.put_nowait(None)

    def consume(self) -> None:
        try:
            # A drive's diagnostic file is opened only by the writer
            stream: TextIO = (
                self.stream.open("x") if isinstance(self.stream, Path) else self.stream
            )
            try:
                source: Iterator[str] = (
                    self.lines()
                    if self.encoded is None
                    else iter(self.encoded.get, None)
                )
                for line in source:
                    if isinstance(self.stream, Path) and self.written % 20 == 0:
                        # Check once per nominal second on the writer. Leave
                        # one full backlog of space for essential records.
                        disk: os.statvfs_result = os.fstatvfs(stream.fileno())
                        if disk.f_bavail * disk.f_frsize < DRIVE_BYTES:
                            raise OSError("Diagnostic disk reserve reached")
                    if stream.write(line) != len(line):
                        raise OSError("Incomplete owner record")
                    self.bytes_written += len(line)
                    self.written += 1
                    self.progress = time.monotonic_ns() / 1e9
            finally:
                cleanup: Cleanup = Cleanup()
                with cleanup.attempt("owner file close"):
                    stream.close()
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
            if (self.encoder or self.worker).is_alive():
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
