# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Native socket notification for the one serialized Station owner."""

from __future__ import annotations

import ctypes
import json
import math
import os
import socket
import struct
import threading
import time
from collections.abc import Callable
from pathlib import Path

from oasis_control.train.experiment import DISPATCH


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


def _resident_head(
    commands: socket.socket, worker: int, session: int, final: int | None, now: int
) -> bool:
    """Peek once, without removing, answering or granting a command.

    Match a terminal decision or, after release, a plain status query.
    The normal receive, authorization and collision checks still run on
    the original datagrams, including any stop queued behind this one.
    """
    credential: int | None = getattr(socket, "SCM_CREDENTIALS", None)
    if (
        credential is None
        or worker <= 0
        or session <= 0
        or (final is not None and final <= 0)
    ):
        return False
    try:
        data, control, flags, _ = commands.recvmsg(
            16384,
            socket.CMSG_SPACE(12),
            socket.MSG_PEEK
            | socket.MSG_DONTWAIT
            | getattr(socket, "MSG_CMSG_CLOEXEC", 0),
        )
        # A peek can duplicate file descriptors even for a rejected packet.
        for level, kind, value in control:
            if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
                for (fd,) in struct.iter_unpack("i", value):
                    os.close(fd)
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(control) != 1:
            return False
        level, kind, value = control[0]
        if (level, kind) != (socket.SOL_SOCKET, credential) or len(value) != 12:
            return False
        if struct.unpack("3i", value)[0] != worker:
            return False
        msg: object = json.loads(data)
        if not isinstance(msg, dict):
            return False
        sent: object = msg.get("sent")
        if not (
            type(msg.get("session")) is int
            and msg["session"] == session
            and type(sent) is float
            and math.isfinite(sent)
            and sent <= now / 1e9 < sent + DISPATCH
        ):
            return False
        if final is None:
            return (
                msg.keys() == {"action", "session", "sent"}
                and msg["action"] == "status"
            )
        return bool(
            msg.get("action") == "renew"
            and type(msg.get("index")) is int
            and 0 <= msg["index"] <= final
            and "failure_kind" not in msg
            and (
                (
                    "requested" not in msg
                    and isinstance(msg.get("withdraw"), str)
                    and msg["withdraw"]
                )
                or (
                    "withdraw" not in msg
                    and msg["index"] == final
                    and type(msg.get("requested")) is int
                    and msg["requested"] == 0
                )
            )
        )
    except (OSError, ValueError, RecursionError, struct.error):
        return False


class WithdrawalWake:
    """One advanced cut and at most one unleased status check before the tick."""

    def __init__(self) -> None:
        self.checked: tuple[int, int] | None = None
        self.consumed: int = 0
        self.expected: tuple[int, int] | None = None

    def next_turn(
        self,
        now: int,
        normal: int,
        due: int,
        notice: tuple[int, int],
        commands: socket.socket,
        worker: int,
        session: int,
        final: int,
    ) -> int:
        if self.consumed == due:
            return due
        if now < normal < due and self.checked != notice:
            self.checked = notice
            if _resident_head(commands, worker, session, final, now):
                self.consumed = due
                self.expected = (worker, session)
                return now
        return normal

    def verification(
        self,
        now: int,
        normal: int,
        due: int,
        notice: tuple[int, int],
        commands: socket.socket,
        worker: int,
        session: int,
    ) -> int:
        # Only the first matching query can use the usual 25 ms spacing.
        # Preserve the next periodic poll, including after a rejected peek.
        if self.consumed != due or self.expected != (worker, session) or normal >= due:
            return due
        if now < normal:
            return normal
        self.expected = None
        if self.checked != notice and _resident_head(
            commands, worker, session, None, now
        ):
            return now
        return due
