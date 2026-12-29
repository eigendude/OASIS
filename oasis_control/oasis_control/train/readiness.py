# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Native socket notification for the one serialized Station owner."""

from __future__ import annotations

import ctypes
import socket
import threading
import time
from collections.abc import Callable
from pathlib import Path


class Readiness:
    """Coalesce level notifications until the owner drains its original socket."""

    def __init__(
        self, path: Path, commands: socket.socket, wake: Callable[[], None]
    ) -> None:
        self.wait = ctypes.CDLL(str(path)).station_request
        self.wait.argtypes = [ctypes.c_int, ctypes.c_int]
        self.wait.restype = ctypes.c_int64
        self.rx, self.tx = socket.socketpair()
        self.commands = commands
        self.wake = wake
        self.stop = threading.Event()
        self.rearm = threading.Event()
        self.pending: tuple[int, int] | None = None
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.thread.start()

    def watch(self) -> None:
        while not self.stop.is_set():
            seen: int = self.wait(self.rx.fileno(), self.commands.fileno())
            if seen <= 0 or self.stop.is_set():
                return
            self.pending = (seen, time.monotonic_ns())
            try:
                self.wake()
            except (RuntimeError, ValueError):
                # The original deadline path also handles executor teardown.
                return
            self.rearm.wait()
            self.rearm.clear()

    def drained(self) -> tuple[int, int] | None:
        stamp = self.pending
        if stamp:
            self.pending = None
            self.rearm.set()
        return stamp

    def close(self) -> None:
        self.stop.set()
        self.tx.close()
        self.rearm.set()
        self.thread.join()
        self.rx.close()


def opportunity(now: int, previous: int, due: int) -> int:
    """Preserve the existing periodic turn and bound extra input work.

    A continuously readable socket gets at most one extra pass between
    ordinary 50 ms ticks. No timer is moved by an opportunistic pass.
    """
    return min(due, max(now, previous + 25_000_000))
