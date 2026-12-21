################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################


"""Single producer, bounded storage backlog with ordered final drain."""

from __future__ import annotations

from collections.abc import Callable
from queue import Full
from queue import Queue
from threading import Thread
from types import TracebackType
from typing import Generic
from typing import TypeVar


T = TypeVar("T")


class Drain(Generic[T]):
    """Offer immutable records without waiting on storage. Join on close."""

    def __init__(self, write: Callable[[T], None], capacity: int) -> None:
        if capacity < 1:
            raise ValueError("Expected finite queue")
        self.pending: Queue[tuple[T] | None] = Queue(capacity)
        self.error: BaseException | None = None
        self.write: Callable[[T], None] = write
        self.worker: Thread = Thread(target=self.consume)
        self.peak: int = 0
        self.written: int = 0

    def consume(self) -> None:
        try:
            while (item := self.pending.get()) is not None:
                self.write(item[0])
                self.written += 1
        except BaseException as exc:
            self.error = exc

    def offer(self, value: T) -> None:
        if self.error is not None:
            raise self.error
        try:
            self.pending.put_nowait((value,))
        except Full as exc:
            raise BufferError("Recording queue exhausted") from exc
        self.peak = max(self.peak, self.pending.qsize())

    def __enter__(self) -> Drain[T]:
        """Open the writer before accepting data."""
        self.worker.start()
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        """Drain queued records and surface write errors before file close."""
        while self.worker.is_alive():
            try:
                self.pending.put(None, timeout=0.1)
                break
            except Full:
                continue
        self.worker.join()
        if self.error is not None and error is None:
            raise self.error
