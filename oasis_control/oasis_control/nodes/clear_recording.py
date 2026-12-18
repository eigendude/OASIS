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
import sqlite3
import time
from collections import deque
from contextlib import closing
from multiprocessing.context import SpawnProcess
from multiprocessing.queues import Queue
from multiprocessing.synchronize import Event
from pathlib import Path
from queue import Full
from typing import Any
from typing import cast

from rclpy.subscription import MessageInfo

from oasis_control.acoustics.session import Microphone
from oasis_control.ros.train_bag import TrainBag
from oasis_control.ros.train_bag import read_bag
from oasis_control.ros.train_topics import capture_topics
from oasis_control.train import session
from oasis_control.train.analysis import derive
from oasis_control.train.bridge_load import COVERED_NS
from oasis_control.train.bridge_load import EFFECTIVE_V
from oasis_control.train.bridge_load import WINDOW_NS
from oasis_control.train.bridge_load import profile
from oasis_control.train.campaign import CRUISE
from oasis_control.train.campaign import LAUNCH
from oasis_control.train.clear import COMMAND
from oasis_control.train.clear import MOVE_NS
from oasis_control.train.clear import TARGET
from oasis_control.train.falcon import FALCON
from oasis_control.train.flying import RETURNS
from oasis_control.train.incidents import Thresholds
from oasis_control.train.initialization import CAMPAIGN_STANDBY_NS
from oasis_control.train.lap import BREAKAWAY_NS
from oasis_control.train.lap import LAP_NS
from oasis_control.train.lap import LEFT_DOCK_V
from oasis_control.train.lap import RUN_V
from oasis_control.train.lap import TAPER_MM
from oasis_control.train.outcome import outcome
from oasis_control.train.passages import DEFAULT_DEBOUNCE
from oasis_control.train.passages import DEFAULT_GAP_NS
from oasis_control.train.record import encode
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import LEG_NS
from oasis_control.train.reposition import MOTION
from oasis_control.train.reposition import REVERSE
from oasis_control.train.wall import RETURN_NS
from oasis_control.train.wall import WALL
from oasis_control.train.watch import replay


# Five seconds of recent data before READY or a terminal event
PRE_NS: int = 5_000_000_000
# Four seconds of post-stop data, covering multiple voltage sensor RC constants
POST_NS: int = 4_000_000_000
# Bound backlog even if storage stalls at the normal sub-kHz observation rate
# Stay below the macOS semaphore limit of 32,767 for a spawned queue
CAPACITY: int = 16384
# Avoid queueing five seconds of history from inside the READY callback.
# Give the bag writer at most 32 samples per 30 ms while leases are active.
BATCH_SIZE: int = 32
BATCH_NS: int = 30_000_000
Sample = tuple[str, bytes, MessageInfo, int]


def _write(
    path: Path,
    queue: Queue[list[Sample] | None],
    ready: Event,
    motion: bool,
    defer: bool = False,
) -> None:
    """Keep SQLite sync writes and ROS serialization off the control interpreter."""
    # Let DDS and Station run first while this process flushes the prehistory
    os.nice(10)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    # Bound the time-critical part to one durable SQLite transaction per
    # batch. Serializing every receipt and syncing twice per sample while
    # the train is running competes with the Pi's independent lease writers.
    spool: Path = path / "capture.sqlite3"
    spool.touch(mode=0o600, exist_ok=False)
    with closing(sqlite3.connect(spool)) as db:
        db.execute("PRAGMA journal_mode=WAL")
        db.execute("PRAGMA synchronous=FULL")
        db.execute(
            "CREATE TABLE samples(topic TEXT, payload BLOB, received INTEGER, "
            "source INTEGER, arrival INTEGER, publisher BLOB, sequence TEXT)"
        )
        ready.set()
        idle = 360 + CAMPAIGN_STANDBY_NS / 1e9
        while (batch := queue.get(timeout=idle)) is not None:
            with db:
                db.executemany(
                    "INSERT INTO samples VALUES(?,?,?,?,?,?,?)",
                    (_sample(*item) for item in batch),
                )
    # Convert only after stop and post-roll. Preserve the spool on every
    # interruption, including failed conversion or a sample count mismatch.
    if not defer:
        materialize(spool, path / "telemetry", motion)


def _sample(
    topic: str, raw: bytes, info: MessageInfo, received: int
) -> tuple[Any, ...]:
    gid: Any = info.get("publisher_gid")
    return (
        topic,
        raw,
        received,
        info.get("source_timestamp"),
        info.get("received_timestamp"),
        bytes(gid["data"]) if gid else None,
        info.get("publication_sequence_number"),
    )


def materialize(spool: Path, destination: Path, motion: bool) -> None:
    """Convert committed raw batches to the native bag without any publishers."""
    with closing(
        sqlite3.connect(spool.resolve().as_uri() + "?mode=ro", uri=True)
    ) as source_db:
        wall = (
            source_db.execute(
                "SELECT 1 FROM samples WHERE topic=? LIMIT 1", (WALL,)
            ).fetchone()
            is not None
        )
        falcon = (
            source_db.execute(
                "SELECT 1 FROM samples WHERE topic=? LIMIT 1", (FALCON,)
            ).fetchone()
            is not None
        )
    bag: TrainBag = TrainBag(
        destination, experiment=True, motion=motion, wall=wall, falcon=falcon
    )
    try:
        with closing(
            sqlite3.connect(spool.resolve().as_uri() + "?mode=ro", uri=True)
        ) as db:
            for topic, payload, received, source, arrival, gid, sequence in db.execute(
                "SELECT * FROM samples ORDER BY rowid"
            ):
                info: MessageInfo = cast(
                    MessageInfo,
                    {
                        "source_timestamp": source,
                        "received_timestamp": arrival,
                        "publisher_gid": {"data": gid} if gid is not None else None,
                        "publication_sequence_number": (
                            int(sequence) if sequence is not None else None
                        ),
                    },
                )
                bag.write(topic, payload, info, received)
    finally:
        bag.close()


class ClearRecording:
    """Single producer, one bag writer and a sparse journal for the idle wait."""

    def __init__(
        self, path: Path, metadata: dict[str, Any], *, defer: bool = False
    ) -> None:
        self.defer: bool = defer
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
        motion: bool = metadata["purpose"] in (
            "reposition",
            "lap",
            "dock_left",
            "wall_return",
            "covered_step",
            "flyby",
            "flying",
        )
        if motion:
            self.settings["topics"][MOTION] = "std_msgs/msg/String"
            if metadata["purpose"] in ("wall_return", "flying"):
                self.settings["topics"][FALCON] = "std_msgs/msg/String"
            self.settings.update(
                target_v=FORWARD, reverse_v=REVERSE, movement_limit_ns=LEG_NS
            )
        if metadata["purpose"] == "wall_return":
            self.settings["topics"][WALL] = "std_msgs/msg/String"
            del self.settings["reverse_v"]
            self.settings.update(
                approach_only=True, movement_limit_ns=RETURN_NS, cruise_v=RUN_V
            )
        elif metadata["purpose"] == "covered_step":
            del self.settings["reverse_v"]
            self.settings.update(approach_only=True, travel_limit_mm=75)
        elif metadata["purpose"] == "dock_left":
            self.settings.update(
                approach_only=True,
                target_v=LEFT_DOCK_V,
                reverse_v=LEFT_DOCK_V,
                cruise_v=-CRUISE,
                taper_mm=TAPER_MM,
                breakaway_ns=BREAKAWAY_NS,
                effective_voltage=EFFECTIVE_V,
                effective_window_ns=WINDOW_NS,
                bridge_profile=profile(),
            )
        elif metadata["purpose"] in ("flyby", "flying"):
            del self.settings["reverse_v"]
            single: bool = metadata["purpose"] == "flyby"
            self.settings.update(
                movement_limit_ns=LAP_NS,
                limit_scope="per_circuit",
                cruise_v=RUN_V,
                moving_returns=metadata.get("park_after") or (1 if single else RETURNS),
            )
        elif metadata["purpose"] == "lap":
            del self.settings["reverse_v"]
            if metadata.get("campaign_start") == "clear":
                self.settings.update(approach_only=True)
            else:
                self.settings.update(movement_limit_ns=LAP_NS, cruise_v=RUN_V)
        elif metadata.get("campaign_start"):
            self.settings.update(
                reverse_search_v=[-v for v in LAUNCH],
                cruise_v=-CRUISE,
                initial_recovery=metadata["campaign_start"] == "clear",
            )
        if metadata["purpose"] == "covered_step" or (
            metadata["purpose"] == "lap" and metadata.get("campaign_start") == "clear"
        ):
            self.settings.update(
                near_bridge_v=abs(LEFT_DOCK_V),
                bridge_profile=profile(),
                breakaway_ns=BREAKAWAY_NS,
                effective_voltage=EFFECTIVE_V,
                effective_window_ns=(
                    COVERED_NS if metadata["purpose"] == "covered_step" else WINDOW_NS
                ),
            )
        # An uncatchable exit leaves the original session intact with a
        # conservative result. The recorder lock distinguishes a live run.
        self.settings.update(
            stop_reason="missing_final_report",
            **outcome("missing_final_report", verified=False),
        )
        session.save(path, self.settings)
        self.buffer: deque[Sample] = deque()
        # Spawn a clean interpreter without inheriting live DDS threads
        ctx = mp.get_context("spawn")
        self.queue: Queue[list[Sample] | None] = ctx.Queue(CAPACITY // BATCH_SIZE)
        ready: Event = ctx.Event()
        self.triggered: bool = False
        self.error: str = ""
        self.sent: int = 0
        self.next_batch: int = 0
        self.writer: SpawnProcess = ctx.Process(
            target=_write, args=(path, self.queue, ready, motion, defer), daemon=True
        )
        self.writer.start()
        # Bound initialization to 30 s before there are any experiment writers
        if not ready.wait(30):
            self.writer.terminate()
            self.writer.join()
            self.queue.close()
            raise RuntimeError("Native recording worker failed to start")

        self.microphone: Microphone = Microphone(path)

    def event(self, kind: str, **values: Any) -> None:
        row: dict[str, Any] = {"received_ns": time.time_ns(), "event": kind, **values}
        with (self.path / "experiment.jsonl").open("a") as out:
            out.write(encode(row) + "\n")
        print(encode(row), flush=True)
        if kind == "approved":
            self.microphone.approve()

    def _flush_batch(self) -> None:
        batch: list[Sample] = [
            self.buffer.popleft() for _ in range(min(len(self.buffer), BATCH_SIZE))
        ]
        try:
            self.queue.put_nowait(batch)
            self.sent += len(batch)
        except Full:
            self.buffer.extendleft(reversed(batch))
            self.error = "Recorder backlog exceeded capacity"

    def observe(self, topic: str, raw: bytes, info: MessageInfo, received: int) -> None:
        if not self.triggered:
            while self.buffer and received - self.buffer[0][3] > PRE_NS:
                self.buffer.popleft()
        if len(self.buffer) >= CAPACITY:
            self.error = "Recorder buffer exceeded capacity"
            return
        self.buffer.append((topic, raw, info, received))
        if self.triggered and (now := time.monotonic_ns()) >= self.next_batch:
            self.next_batch = now + BATCH_NS
            self._flush_batch()

    def trigger(self) -> None:
        if self.triggered:
            return
        self.triggered = True
        self.settings["trigger_ns"] = time.time_ns()
        if self.buffer:
            self.settings["started_ns"] = self.buffer[0][3]

    def finish(self, reason: str) -> None:
        self.trigger()
        end: int = time.time_ns()
        self.microphone.finish()
        # Shutdown is outside the control interval. Preserve a partial batch
        # or the whole prehistory if the recording ended before READY.
        while self.writer.is_alive():
            try:
                if self.buffer:
                    self._flush_batch()
                    if self.error:
                        time.sleep(0.01)
                    continue
                self.queue.put(None, timeout=0.1)
                break
            except Full:
                continue
        self.writer.join()
        self.queue.cancel_join_thread()
        self.queue.close()
        if self.writer.exitcode:
            self.error = f"Native recorder exited with {self.writer.exitcode}"
        if self.defer and not self.error:
            with closing(
                sqlite3.connect(
                    (self.path / "capture.sqlite3").resolve().as_uri() + "?mode=ro",
                    uri=True,
                )
            ) as db:
                if (
                    db.execute("SELECT count(*) FROM samples").fetchone()[0]
                    != self.sent
                ):
                    self.error = "Committed sample count did not match capture"
            self.settings.update(deferred_samples=self.sent)
        self.settings.update(
            ended_ns=end,
            state=(
                "interrupted"
                if self.error
                else ("captured" if self.defer else "closed")
            ),
            stop_reason=reason,
            **outcome(
                reason,
                verified=bool(self.settings.get("verified_stop")),
                recording_error=self.error,
            ),
            recording_error=self.error,
        )
        session.save(self.path, self.settings)
        if self.error:
            raise RuntimeError(self.error)
        if self.defer:
            return
        summary: dict[str, Any] = derive(
            read_bag(self.path / "telemetry"),
            self.path,
            DEFAULT_DEBOUNCE,
            DEFAULT_GAP_NS,
            end,
        )
        if sum(summary["samples"].values()) != self.sent:
            self.settings.update(
                state="interrupted",
                recording_error="Lost samples",
                outcome="failure",
                failure_class="technical",
            )
            session.save(self.path, self.settings)
            raise RuntimeError("Native sample count did not match capture")
        shadow: Path = self.path / "shadow"
        shadow.mkdir()
        replay(self.path, shadow, Thresholds(), 0, 0)
        (self.path / "capture.sqlite3").unlink()
