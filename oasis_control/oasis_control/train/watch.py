################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Shadow incident log shared by passive live observation and local replay."""

from __future__ import annotations

import json
from collections import Counter
from dataclasses import asdict
from pathlib import Path
from typing import Any
from typing import TextIO

from oasis_control.train import session
from oasis_control.train import topics
from oasis_control.train.clips import Clips
from oasis_control.train.incidents import Incident
from oasis_control.train.incidents import Thresholds
from oasis_control.train.placement import PROMPTS
from oasis_control.train.record import Record
from oasis_control.train.record import encode
from oasis_control.train.supervision import TrainDetector


SECOND: int = 1_000_000_000


class Watch:
    """Write incident edges immediately and save periodic aggregate snapshots."""

    def __init__(
        self,
        directory: Path,
        start_ns: int,
        limits: Thresholds,
        pre_seconds: int = 45,
        post_seconds: int = 15,
        source: str = "live",
    ) -> None:
        if pre_seconds < 0 or post_seconds < 0:
            raise ValueError("Clip durations must be nonnegative")
        self.directory: Path = directory
        self.detector: TrainDetector = TrainDetector(start_ns, limits)
        self.clips: Clips = Clips(
            directory, pre_seconds * SECOND, post_seconds * SECOND
        )
        self._meta: dict[str, Any] = {
            "schema": 1,
            "shadow": True,
            "source": source,
            "revision": session.revision(),
            "started_ns": start_ns,
            "thresholds": asdict(limits),
            "pre_seconds": pre_seconds,
            "post_seconds": post_seconds,
        }
        self._phase: str = "idle"
        self._counts: Counter[str] = Counter()
        self._incidents: Counter[str] = Counter()
        self._annotations: int = 0
        self._events: TextIO = (directory / "incidents.jsonl").open("x", buffering=1)

    def _emit(self, updates: list[Incident]) -> None:
        for event in updates:
            now: int = (
                event.closed_ns if event.closed_ns is not None else event.detected_ns
            )
            if event.closed_ns is None:
                self._incidents[event.kind] += 1
            clip: str | None = self.clips.trigger(now)
            line: str = encode({**asdict(event), "clip": clip})
            self._events.write(line + "\n")
            if self._meta["source"] == "live":
                print(line, flush=True)

    def sample(self, record: Record, raw_line: str | None = None) -> None:
        updates: list[Incident] = self.detector.update(record)
        self._counts[record.topic] += 1
        if record.topic == topics.TRACTION_EVENT:
            with (self.directory / "transitions.jsonl").open("a") as stream:
                stream.write(encode(vars(record)) + "\n")
        if record.topic == topics.STATUS and self._meta["source"] == "live":
            phase: str = str(record.message.get("phase", "idle"))
            if phase != self._phase and phase in PROMPTS:
                print(PROMPTS[phase], flush=True)
            self._phase = phase
        self.clips.sample(record.received_ns, raw_line or encode(vars(record)) + "\n")
        self._emit(updates)

    def advance(self, now: int) -> None:
        self._emit(self.detector.advance(now))
        self.clips.advance(now)

    def mark(self, stamp: int, note: str) -> None:
        """Keep human observations separate from automatic classifications."""
        now: int = self.detector.state.now
        self._events.write(
            encode(
                {
                    "kind": "operator_note",
                    "operator_ns": stamp,
                    "received_ns": now,
                    "note": note,
                    "clip": self.clips.trigger(now),
                }
            )
            + "\n"
        )
        self._annotations += 1

    def snapshot(self, status: str = "watching") -> None:
        d: TrainDetector = self.detector
        payload: dict[str, Any] = {
            **self._meta,
            "status": status,
            "updated_ns": d.state.now,
            "samples": self._counts,
            "openings": self._incidents,
            "annotations": self._annotations,
            "phase": d.state.phase,
            "mode": d.state.mode,
            "pairs": d.pairs,
            "supply_adc_clipped": d.saturated,
            "active": [asdict(e) for e in d.state.active.values()],
            "completed_clips": self.clips.count,
            "clips_paused": self.clips.paused,
        }
        temp: Path = self.directory / ".report.tmp"
        temp.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")
        temp.replace(self.directory / "report.json")

    def finish(self, status: str = "complete") -> None:
        self._events.close()
        self.clips.finish(self.detector.state.now)
        self.snapshot(status)


def replay(
    path: Path, output: Path, limits: Thresholds, pre: int = 45, post: int = 15
) -> None:
    """Read the original export in receipt order. Never import a ROS runtime."""
    manifest: dict[str, Any] = json.loads((path / session.MANIFEST).read_text())
    if manifest.get("state") != "closed" or not manifest.get("ended_ns"):
        raise ValueError("Replay requires a closed train recording")
    watch: Watch = Watch(output, manifest["started_ns"], limits, pre, post, str(path))
    status: str = "interrupted"
    try:
        with (path / "samples.jsonl").open() as samples:
            for line in samples:
                watch.sample(Record(**json.loads(line)), line.rstrip("\n") + "\n")
        watch.advance(manifest["ended_ns"])
        status = "complete"
    finally:
        watch.finish(status)
