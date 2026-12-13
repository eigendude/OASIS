################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Trigger a native train bag without blocking either traction writer on disk."""

from __future__ import annotations

import multiprocessing as mp
import os
import signal
import time
from collections import deque
from multiprocessing.context import SpawnProcess
from multiprocessing.queues import Queue
from multiprocessing.synchronize import Event
from pathlib import Path
from queue import Full
from typing import Any

from rclpy.subscription import MessageInfo

from oasis_control.ros.train_bag import TrainBag
from oasis_control.ros.train_bag import read_bag
from oasis_control.ros.train_topics import capture_topics
from oasis_control.train import session
from oasis_control.train.analysis import derive
from oasis_control.train.clear import COMMAND
from oasis_control.train.clear import MOVE_NS
from oasis_control.train.clear import TARGET
from oasis_control.train.incidents import Thresholds
from oasis_control.train.passages import DEFAULT_DEBOUNCE
from oasis_control.train.passages import DEFAULT_GAP_NS
from oasis_control.train.record import encode
from oasis_control.train.watch import replay


# Five seconds of recent data before READY or a terminal event
PRE_NS: int = 5_000_000_000
# Four seconds of post-stop data, covering multiple voltage sensor RC constants
POST_NS: int = 4_000_000_000
# Bound backlog even if storage stalls at the normal sub-kHz observation rate
# Stay below the macOS semaphore limit of 32,767 for a spawned queue
CAPACITY: int = 16384
Sample = tuple[str, bytes, MessageInfo, int]


def _write(path: Path, queue: Queue[Sample | None], ready: Event) -> None:
    """Keep SQLite sync writes and ROS serialization off the control interpreter."""
    # Let DDS and Station run first while this process flushes the prehistory
    os.nice(10)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    bag: TrainBag = TrainBag(path / "telemetry", experiment=True)
    try:
        ready.set()
        # The longest authorized positioning period is five minutes
        while (item := queue.get(timeout=360)) is not None:
            bag.write(*item)
    finally:
        bag.close()


class ClearRecording:
    """Single producer, one bag writer and a sparse journal for the idle wait."""

    def __init__(self, path: Path, metadata: dict[str, Any]) -> None:
        self.path: Path = path
        self.settings: dict[str, Any] = session.manifest(
            path, DEFAULT_DEBOUNCE, DEFAULT_GAP_NS, metadata
        )
        self.settings.update(
            topics={**capture_topics(), COMMAND: "oasis_msgs/msg/TractionCommand"},
            target_v=TARGET,
            movement_limit_ns=MOVE_NS,
            physical_rest="unobserved",
        )
        session.save(path, self.settings)
        self.buffer: deque[Sample] = deque()
        # Spawn a clean interpreter without inheriting live DDS threads
        ctx = mp.get_context("spawn")
        self.queue: Queue[Sample | None] = ctx.Queue(CAPACITY)
        ready: Event = ctx.Event()
        self.triggered: bool = False
        self.error: str = ""
        self.sent: int = 0
        self.writer: SpawnProcess = ctx.Process(
            target=_write, args=(path, self.queue, ready), daemon=True
        )
        self.writer.start()
        # Bound initialization to 30 s before there are any experiment writers
        if not ready.wait(30):
            self.writer.terminate()
            self.writer.join()
            self.queue.close()
            raise RuntimeError("Native recording worker failed to start")

    def event(self, kind: str, **values: Any) -> None:
        row: dict[str, Any] = {"received_ns": time.time_ns(), "event": kind, **values}
        with (self.path / "experiment.jsonl").open("a") as out:
            out.write(encode(row) + "\n")
        print(encode(row), flush=True)

    def _enqueue(self, item: Sample) -> None:
        try:
            self.queue.put_nowait(item)
            self.sent += 1
        except Full:
            self.error = "Recorder backlog exceeded capacity"

    def observe(self, topic: str, raw: bytes, info: MessageInfo, received: int) -> None:
        item: Sample = (topic, raw, info, received)
        if self.triggered:
            self._enqueue(item)
            return
        while self.buffer and received - self.buffer[0][3] > PRE_NS:
            self.buffer.popleft()
        if len(self.buffer) >= CAPACITY:
            self.error = "Pre-trigger buffer exceeded capacity"
            return
        self.buffer.append(item)

    def trigger(self) -> None:
        if self.triggered:
            return
        self.triggered = True
        self.settings["trigger_ns"] = time.time_ns()
        if self.buffer:
            self.settings["started_ns"] = self.buffer[0][3]
        while self.buffer:
            self._enqueue(self.buffer.popleft())

    def finish(self, reason: str) -> None:
        self.trigger()
        end: int = time.time_ns()
        while self.writer.is_alive():
            try:
                self.queue.put(None, timeout=0.1)
                break
            except Full:
                continue
        self.writer.join()
        self.queue.cancel_join_thread()
        self.queue.close()
        if self.writer.exitcode:
            self.error = f"Native recorder exited with {self.writer.exitcode}"
        self.settings.update(
            ended_ns=end,
            state="interrupted" if self.error else "closed",
            stop_reason=reason,
            recording_error=self.error,
        )
        session.save(self.path, self.settings)
        if self.error:
            raise RuntimeError(self.error)
        summary: dict[str, Any] = derive(
            read_bag(self.path / "telemetry"),
            self.path,
            DEFAULT_DEBOUNCE,
            DEFAULT_GAP_NS,
            end,
        )
        if sum(summary["samples"].values()) != self.sent:
            self.settings.update(state="interrupted", recording_error="Lost samples")
            session.save(self.path, self.settings)
            raise RuntimeError("Native sample count did not match capture")
        shadow: Path = self.path / "shadow"
        shadow.mkdir()
        replay(self.path, shadow, Thresholds(), 0, 0)
