################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded camera writes with an explicit close receipt."""

from __future__ import annotations

import csv
import hashlib
import json
import time
from collections.abc import Callable
from pathlib import Path
from queue import Full
from queue import Queue
from threading import Thread
from types import TracebackType
from typing import Any


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


class Archive:
    """Submit without blocking the observer. Drain only after capture."""

    def __init__(self, capacity: int = 32) -> None:
        if capacity <= 0:
            raise ValueError("A finite backlog is required")
        self.pending: Queue[Callable[[], None] | None] = Queue(capacity)
        self.failure: str | None = None
        self.failed: int = 0
        self.dropped: int = 0
        self.written: int = 0
        self.thread: Thread = Thread(target=self._run, name="camera-archive")

    def __enter__(self) -> Archive:
        """Start the archive worker."""
        self.thread.start()
        return self

    def _run(self) -> None:
        while (work := self.pending.get()) is not None:
            try:
                work()
            except Exception as exc:
                self.failed += 1
                self.failure = repr(exc)
            else:
                self.written += 1

    def submit(self, work: Callable[[], None]) -> bool:
        try:
            self.pending.put_nowait(work)
        except Full:
            self.dropped += 1
            return False
        return True

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        """Drain scheduled writes."""
        self.pending.put(None)
        self.thread.join()


# Each callback records its own timestamps. Only the writer touches files.
class Clip:
    def __init__(self, root: Path) -> None:
        self.root: Path = root
        self.archive: Archive = Archive()
        self.received: int = 0
        self.rejected: int = 0
        self.duplicates: int = 0
        self.reordered: int = 0
        self.images: int = 0
        self.observations: int = 0
        self.error: str | None = None

    def __enter__(self) -> Clip:
        """Create a new recording directory."""
        self.root.mkdir(mode=0o700, parents=True)
        self.archive.__enter__()
        return self

    def store(self, filename: str, data: dict[str, Any]) -> None:
        def write() -> None:
            (self.root / filename).write_text(json.dumps(data, allow_nan=False))

        self.archive.submit(write)

    def append(self, filename: str, row: dict[str, Any]) -> None:
        line: str = json.dumps(row, allow_nan=False)
        with (self.root / filename).open("a") as stream:
            stream.write(line + "\n")

    def save(
        self,
        timing: dict[str, Any],
        payload: bytes | None = None,
        motion: str | None = None,
        board: dict[str, Any] | None = None,
    ) -> None:
        self.received += 1
        number: int = self.received
        timing["queued"] = self.archive.pending.qsize()

        def write() -> None:
            stamp: int = timing["exposure_ns"]
            if board is not None:
                self.append("checkerboard.jsonl", board)
                self.observations += 1
            if payload is not None:
                name: str = (
                    f"{stamp}.jpg"
                    if timing["order"] != "duplicate"
                    else f"{stamp}-{number}.duplicate.jpg"
                )
                with (self.root / name).open("xb") as image:
                    if image.write(payload) != len(payload):
                        raise OSError("Short JPEG write")
                if timing["order"] != "duplicate":
                    self.csv_row(
                        "frames.csv",
                        {"camera_ns": stamp, "received_ns": timing["dispatch_ns"]},
                    )
                timing["file"] = name
                timing["sha256"] = hashlib.sha256(payload).hexdigest()
                self.images += 1
            if motion:
                self.append("motion.jsonl", json.loads(motion))
            timing["archived_ns"] = time.time_ns()
            self.csv_row("delivery.csv", timing)

        self.archive.submit(write)

    def csv_row(self, name: str, row: dict[str, Any]) -> None:
        with (self.root / name).open("a", newline="") as stream:
            out: Any = csv.writer(stream)
            if not stream.tell():
                out.writerow(row.keys())
            out.writerow(row.values())

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        """Seal the indexes only after the writer finishes."""
        writer: Archive = self.archive
        writer.__exit__(kind, error, tb)
        stats: dict[str, Any] = {
            "callbacks": self.received,
            "images": self.images,
            "board_results": self.observations,
            "dropped": writer.dropped,
            "write_failures": writer.failed,
            "last_failure": writer.failure,
            "rejected": self.rejected,
            "last_rejection": self.error,
            "duplicates": self.duplicates,
            "reordered": self.reordered,
            "stored_all_callbacks": kind is None
            and self.images > 0
            and not (writer.dropped or writer.failed or self.rejected),
            "files": {
                p.name: digest(p)
                for p in self.root.iterdir()
                if p.suffix in {".csv", ".json", ".jsonl"}
            },
        }
        (self.root / "archive.json").write_text(json.dumps(stats, indent=2))


def verify(root: Path) -> dict[str, Any]:
    """Verify a closed clip, including reordered exposures and all indexes."""
    stats: dict[str, Any] = json.loads((root / "archive.json").read_text())
    for name, expected in stats["files"].items():
        if digest(root / name) != expected:
            raise ValueError(f"Changed clip metadata {name}")
    if not stats["stored_all_callbacks"]:
        raise ValueError(f"Incomplete clip {stats}")
    with (root / "delivery.csv").open() as stream:
        rows: list[dict[str, str]] = list(csv.DictReader(stream))
    images: list[dict[str, str]] = [r for r in rows if r["channel"] == "image"]
    if (
        len(rows) != stats["callbacks"]
        or len(images) != stats["images"]
        or "intrinsics.json" not in stats["files"]
    ):
        raise ValueError("Incomplete delivery index")
    for row in images:
        if digest(root / row["file"]) != row["sha256"]:
            raise ValueError(f"Changed image at {row['exposure_ns']}")
    stamps: list[int] = sorted({int(r["exposure_ns"]) for r in images})
    boards: set[int] = {int(r["exposure_ns"]) for r in rows if r["channel"] == "board"}
    stats["unmatched_exposures"] = len(set(stamps) - boards)
    stats["max_gap_ns"] = max((b - a for a, b in zip(stamps, stamps[1:])), default=None)
    return stats
