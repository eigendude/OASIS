################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exclusive session directories and local, file-based capture management."""

from __future__ import annotations

import fcntl
import json
import subprocess
import time
import uuid
from collections.abc import Iterator
from contextlib import contextmanager
from datetime import datetime
from datetime import timezone
from pathlib import Path
from typing import Any

from oasis_control.train.topics import TOPICS


LOCK: str = ".observer.lock"
WATCH_LOCK: str = ".watch.lock"
STOP: str = ".stop"
MANIFEST: str = "manifest.yaml"


def prepare(root: Path) -> None:
    if any((parent / ".git").exists() for parent in (root, *root.parents)):
        raise ValueError("Choose a train-data directory outside source control")
    for name in ("sessions", "motors", "loads", "reports"):
        (root / name).mkdir(parents=True, exist_ok=True)


def destination(root: Path, watch: bool) -> Path:
    return root / "reports" / "watch" if watch else root / "sessions"


def active(root: Path, *, watch: bool = False) -> Path | None:
    """Treat an unlocked file as stale, including after a killed recorder."""
    lock: Path = root / (WATCH_LOCK if watch else LOCK)
    if not lock.exists():
        return None
    with lock.open() as file:
        try:
            fcntl.flock(file, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            name: str = file.read().strip()
            if not name or Path(name).name != name or name == "..":
                raise RuntimeError("Recorder starting")
            return destination(root, watch) / name
    return None


@contextmanager
def recording(root: Path, *, watch: bool = False) -> Iterator[Path]:
    prepare(root)
    lock: Path = root / (WATCH_LOCK if watch else LOCK)
    with lock.open("a+") as file:
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            task: str = "watch" if watch else "recording"
            raise RuntimeError(f"A {task} is already active in {root}") from exc
        name: str = (
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
            + "-"
            + uuid.uuid4().hex[:8]
        )
        session: Path = destination(root, watch) / name
        session.mkdir(parents=True)
        file.truncate(0)
        file.write(name)
        file.flush()
        try:
            yield session
        finally:
            (session / STOP).unlink(missing_ok=True)
            file.truncate(0)


def revision() -> str | None:
    command: list[str] = ["git", "-C", str(Path(__file__).parent), "rev-parse", "HEAD"]
    try:
        return subprocess.check_output(
            command, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        return None


def manifest(
    session: Path, debounce: int, gap_ns: int, metadata: dict[str, Any]
) -> dict[str, Any]:
    return {
        "schema": 1,
        "session_id": session.name,
        "started_ns": time.time_ns(),
        "ended_ns": None,
        "state": "recording",
        "recorder_revision": revision(),
        "metadata": metadata,
        "debounce_frames": debounce,
        "maximum_gap_ns": gap_ns,
        "topics": TOPICS,
    }


def save(session: Path, data: dict[str, Any]) -> None:
    """JSON is a YAML 1.2 subset. Replace only our own session metadata."""
    temp: Path = session / ".manifest.tmp"
    temp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    temp.replace(session / MANIFEST)
