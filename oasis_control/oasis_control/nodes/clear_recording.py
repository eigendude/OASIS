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

import time
from collections import deque
from pathlib import Path
from queue import Full
from queue import Queue
from threading import Thread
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
CAPACITY: int = 32768
Sample = tuple[str, bytes, MessageInfo, int]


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
        self.queue: Queue[Sample | None] = Queue(CAPACITY)
        self.triggered: bool = False
        self.error: str = ""
        self.thread: Thread = Thread(target=self._write)
        self.thread.start()

    def event(self, kind: str, **values: Any) -> None:
        row: dict[str, Any] = {"received_ns": time.time_ns(), "event": kind, **values}
        with (self.path / "experiment.jsonl").open("a") as out:
            out.write(encode(row) + "\n")
        print(encode(row), flush=True)

    def _write(self) -> None:
        try:
            bag: TrainBag = TrainBag(self.path / "telemetry", experiment=True)
            try:
                while (item := self.queue.get()) is not None:
                    bag.write(*item)
            finally:
                bag.close()
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__

    def _enqueue(self, item: Sample) -> None:
        try:
            self.queue.put_nowait(item)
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
        while self.thread.is_alive():
            try:
                self.queue.put(None, timeout=0.1)
                break
            except Full:
                continue
        self.thread.join()
        self.settings.update(
            ended_ns=end,
            state="interrupted" if self.error else "closed",
            stop_reason=reason,
            recording_error=self.error,
        )
        session.save(self.path, self.settings)
        if self.error:
            raise RuntimeError(self.error)
        derive(
            read_bag(self.path / "telemetry"),
            self.path,
            DEFAULT_DEBOUNCE,
            DEFAULT_GAP_NS,
            end,
        )
        shadow: Path = self.path / "shadow"
        shadow.mkdir()
        replay(self.path, shadow, Thresholds(), 0, 0)
