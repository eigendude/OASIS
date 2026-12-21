################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Optional bounded JSON lines sidecar. No image payloads."""

from __future__ import annotations

import json
from pathlib import Path
from queue import Empty
from queue import Full
from queue import Queue
from threading import Event
from threading import Thread
from typing import Any

import numpy as np

from .flow import Fix


Trace = dict[str, Any]


def encode(value: Any) -> Any:
    if isinstance(value, Fix):
        return vars(value)
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


class Sidecar:
    """Single producer, bounded memory and file size. Never overwrite a run."""

    def __init__(self, path: Path, limit: int = 256 * 1024**2) -> None:
        # Hold at most a few seconds of metadata through a writer stall
        self.queue: Queue[Trace] = Queue(maxsize=256)
        self.stop: Event = Event()
        self.lost: int = 0
        self.error: str = ""
        self.thread: Thread = Thread(
            target=self._write, args=(path, limit), daemon=True
        )
        self.thread.start()

    def emit(self, kind: str, camera: str, ns: int, **fields: Any) -> None:
        if self.stop.is_set():
            self.lost += 1
            return
        try:
            self.queue.put_nowait(
                {"event": kind, "camera": camera, "ns": ns, "lost": self.lost, **fields}
            )
        except Full:
            self.lost += 1

    def _write(self, path: Path, limit: int) -> None:
        size: int = 0
        try:
            with path.open("xb") as stream:
                while not self.stop.is_set() or not self.queue.empty():
                    try:
                        entry = self.queue.get(timeout=0.1)
                    except Empty:
                        stream.flush()
                        continue
                    try:
                        line: bytes = (
                            json.dumps(
                                entry,
                                default=encode,
                                separators=(",", ":"),
                                allow_nan=False,
                            )
                            + "\n"
                        ).encode()
                    except (TypeError, ValueError):
                        line = (
                            json.dumps(
                                {
                                    "event": "encoding failure",
                                    "ns": entry["ns"],
                                    "camera": entry["camera"],
                                }
                            )
                            + "\n"
                        ).encode()
                    size += len(line)
                    if size > limit:
                        self.error = "Sidecar byte budget exhausted"
                        self.stop.set()
                        return
                    stream.write(line)
        except OSError as error:
            self.error = str(error)
            self.stop.set()

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            self.error = "Sidecar drain timed out"
