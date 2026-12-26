# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Ordered, bounded handoff for derived display messages."""

from collections.abc import Callable
from queue import Full
from queue import Queue
from threading import Thread


class Diagnostics:
    """One producer, one publisher. Never substitute an old or synthetic row."""

    def __init__(self) -> None:
        # Less than a second of joint batches and voltage summaries
        self.queue: Queue[Callable[[], None] | None] = Queue(32)
        self.dropped: int = 0
        self.failed: int = 0
        self.error: str = ""
        self.thread: Thread = Thread(target=self.consume, daemon=True)
        self.thread.start()

    def submit(self, publish: Callable[[], None]) -> None:
        try:
            self.queue.put_nowait(publish)
        except Full:
            self.dropped += 1

    def consume(self) -> None:
        while (publish := self.queue.get()) is not None:
            try:
                publish()
            except Exception as error:
                self.failed += 1
                self.error = repr(error)[:256]

    def close(self) -> None:
        try:
            self.queue.put(None, timeout=0.25)
        except Full:
            return
        self.thread.join(0.25)
