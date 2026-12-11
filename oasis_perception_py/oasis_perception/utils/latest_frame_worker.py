# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0

from collections.abc import Callable
from threading import Condition
from threading import Thread
from typing import Generic
from typing import TypeVar


Frame = TypeVar("Frame")


class LatestFrameWorker(Generic[Frame]):
    """Render one frame at a time and replace any frame still waiting."""

    def __init__(self, render: Callable[[Frame], None]) -> None:
        self._render = render
        self._condition: Condition = Condition()
        self._pending: Frame | None = None
        self._stopped: bool = False
        self._thread: Thread = Thread(target=self._run, name="depth-render")
        self._thread.start()

    def submit(self, frame: Frame) -> None:
        with self._condition:
            if not self._stopped:
                self._pending = frame
                self._condition.notify()

    def stop(self) -> None:
        with self._condition:
            self._stopped = True
            self._pending = None
            self._condition.notify()
        self._thread.join()

    def _run(self) -> None:
        while True:
            with self._condition:
                while self._pending is None and not self._stopped:
                    self._condition.wait()
                if self._pending is None:
                    return
                frame: Frame = self._pending
                self._pending = None
            self._render(frame)
            del frame
