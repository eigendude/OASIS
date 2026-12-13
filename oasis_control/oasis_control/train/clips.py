################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded context capture for shadow incidents and operator annotations."""

from __future__ import annotations

import gzip
import shutil
from collections import deque
from pathlib import Path
from typing import TextIO

from oasis_control.train.record import encode


# Limit the ring to roughly twice the expected 45 s at 250 messages/s
MAX_ROWS: int = 24000
# Preserve at least 1 GiB for the recorder and limit compressed clips per run
RESERVE: int = 1024**3
CLIP_BUDGET: int = 512 * 1024**2


class Clips:
    """Retain pre/post windows in ns. Merge triggers while a clip is open."""

    def __init__(self, directory: Path, pre_ns: int, post_ns: int) -> None:
        self.directory: Path = directory
        self.pre: int = pre_ns
        self.post: int = post_ns
        self._ring: deque[tuple[int, str]] = deque(maxlen=MAX_ROWS)
        self._until: int = 0
        self._file: TextIO | None = None
        self._name: str = ""
        self._first: int | None = None
        self._last: int | None = None
        self._rows: int = 0
        self._used: int = 0
        self._last_check: int | None = None
        self._evicted: int | None = None
        self._short: bool = False
        self.count: int = 0
        self.paused: bool = False

    def advance(self, now: int) -> None:
        while self._ring and self._ring[0][0] < now - self.pre:
            self._ring.popleft()
        if self._file and now > self._until:
            self.finish(now)
        # Check the compressed file size and available space once per second
        if self._last_check is None or now - self._last_check >= 10**9:
            self._last_check = now
            used: int = self._used
            if self._file:
                used += (self.directory / self._name).stat().st_size
            self.paused = (
                used >= CLIP_BUDGET or shutil.disk_usage(self.directory).free < RESERVE
            )
            if self.paused:
                self.finish(now)

    def sample(self, now: int, line: str) -> None:
        self.advance(now)
        if len(self._ring) == MAX_ROWS:
            self._evicted = self._ring[0][0]
        self._ring.append((now, line))
        if self._file:
            self._append(now, line)

    def _append(self, ts: int, line: str) -> None:
        assert self._file is not None
        self._file.write(line)
        if self._first is None:
            self._first = ts
        self._last = ts
        self._rows += 1

    def trigger(self, now: int) -> str | None:
        self.advance(now)
        if self.paused:
            return None
        if not self._file:
            self._name = f"clip-{self.count + 1:04d}.jsonl.gz"
            self._file = gzip.open(
                self.directory / self._name, "xt", compresslevel=1, encoding="utf-8"
            )
            self._first = self._last = None
            self._rows = 0
            self._short = self._evicted is not None and self._evicted >= now - self.pre
            for ts, line in self._ring:
                self._append(ts, line)
        self._until = now + self.post
        return self._name

    def finish(self, now: int) -> None:
        if self._file:
            self._file.close()
            self._file = None
            self._used += (self.directory / self._name).stat().st_size
            with (self.directory / "clips.jsonl").open("a") as out:
                out.write(
                    encode(
                        {
                            "file": self._name,
                            "first_ns": self._first,
                            "last_ns": self._last,
                            "rows": self._rows,
                            "ring_limit_hit": self._short,
                            "post_incomplete": now < self._until,
                        }
                    )
                    + "\n"
                )
            self.count += 1
