# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Bounded owner-thread CPU totals for opt-in, idle Station diagnostics."""

from __future__ import annotations

import gc
import sys
import threading
import time
from collections.abc import Callable
from types import CodeType
from typing import Any


class OwnerProfile:
    """Count selected Python boundaries without a global call trace.

    Exclusive CPU and wall totals exclude nested selected calls. Dispatch,
    message conversion before callback entry and unselected work stay in
    the residual. No payloads or unbounded event queues are retained.
    """

    def __init__(self, targets: dict[str, Callable[..., object]]) -> None:
        self.owner = threading.get_ident()
        self.targets = {f.__code__: name for name, f in targets.items()}
        if not targets or len(self.targets) != len(targets):
            raise ValueError("Each stage needs a distinct code object")
        self.stats = {name: [0] * 5 for name in targets}
        self.stack: list[tuple[CodeType, int, int]] = []
        self.api: Any = getattr(sys, "monitoring", None)
        self.tool: int | None = None
        self.error = ""
        self.start: tuple[int, ...] = ()
        self.end: tuple[int, ...] = ()

    @staticmethod
    def counters() -> tuple[int, ...]:
        return (
            time.monotonic_ns(),
            time.thread_time_ns(),
            sys.getallocatedblocks(),
            *(g["collections"] for g in gc.get_stats()),
        )

    def begin(self) -> None:
        if self.start or self.error:
            return
        api = self.api
        if not api or threading.get_ident() != self.owner:
            self.error = "unavailable"
            return
        # Never displace a debugger, profiler or another monitoring tool.
        try:
            api.use_tool_id(api.PROFILER_ID, "station-idle")
            self.tool = api.PROFILER_ID
            api.register_callback(self.tool, api.events.PY_START, self.enter)
            api.register_callback(self.tool, api.events.PY_RETURN, self.leave)
            self.start = self.counters()
            for code in self.targets:
                api.set_local_events(
                    self.tool, code, api.events.PY_START | api.events.PY_RETURN
                )
        except Exception:
            self.close("unavailable")

    def enter(self, code: CodeType, offset: int) -> None:
        if self.tool is None or threading.get_ident() != self.owner:
            return
        now: int = time.monotonic_ns()
        if now - self.start[0] >= 30_000_000_000:
            self.close()
            return
        if len(self.stack) >= 16:
            self.close("depth")
            return
        self.stack.append((code, now, time.thread_time_ns()))

    def leave(self, code: CodeType, offset: int, value: object) -> None:
        if self.tool is None or threading.get_ident() != self.owner:
            return
        if not self.stack or self.stack[-1][0] is not code:
            # An exceptional exit is not a completed sample. Do not install
            # global exception hooks just to observe unrelated exceptions.
            self.close("unbalanced")
            return
        _, wall, cpu = self.stack.pop()
        wall = time.monotonic_ns() - wall
        cpu = time.thread_time_ns() - cpu
        row = self.stats[self.targets[code]]
        row[0] += 1
        row[1] += wall
        row[2] += cpu
        row[3] = max(row[3], wall)
        row[4] = max(row[4], cpu)
        if self.stack:
            parent = self.stats[self.targets[self.stack[-1][0]]]
            parent[1] -= wall
            parent[2] -= cpu

    def close(self, error: str = "") -> None:
        if error:
            self.error = error
        tool, self.tool = self.tool, None
        if tool is None:
            return
        self.end = self.counters()
        if self.stack:
            self.error = self.error or "incomplete"
            self.stack.clear()
        api = self.api
        try:
            for code in self.targets:
                api.set_local_events(tool, code, 0)
            for event in (api.events.PY_START, api.events.PY_RETURN):
                api.register_callback(tool, event, None)
            api.free_tool_id(tool)
        except Exception:
            self.error = "cleanup"

    def checkpoint(self, idle: bool) -> None:
        """Call only between monitored functions, on the owner thread."""
        if self.tool is None:
            return
        if not idle:
            self.close("left idle")
        elif self.stack:
            self.close("incomplete")
        elif time.monotonic_ns() - self.start[0] >= 30_000_000_000:
            self.close()

    def snapshot(self) -> dict[str, object]:
        self.checkpoint(True)
        return {
            "complete": bool(self.end and not self.error),
            "start": self.start,
            "end": self.end or self.counters(),
            "running": self.tool is not None,
            "error": self.error,
            "depth": len(self.stack),
            "calls_wall_cpu_max_wall_max_cpu_ns": {
                k: tuple(v) for k, v in self.stats.items() if not self.error
            },
        }
