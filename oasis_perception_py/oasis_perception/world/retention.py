################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Bounded immutable local evidence for observational queries."""

from __future__ import annotations

import json
import sqlite3
import zlib
from hashlib import sha256
from pathlib import Path
from typing import TYPE_CHECKING

from .archive import Record
from .archive import encode
from .archive import positive


def _identity(data: bytes) -> str:
    return sha256(data).hexdigest()


if TYPE_CHECKING:
    from .fusion import Fusion


class History:
    """Single-owner, content-addressed FIFO in a dedicated SQLite file.

    Limits apply to distinct snapshots and compressed payload bytes.
    No entry, even after restart, grants a live camera or route binding.
    """

    def __init__(self, directory: Path, *, max_entries: int, max_bytes: int) -> None:
        positive(max_entries, max_bytes)
        self.max_entries = max_entries
        self.max_bytes = max_bytes
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.path = directory / "world-observations-v1.sqlite3"
        self.db = sqlite3.connect(self.path)
        try:
            with self.db:
                self.db.execute("PRAGMA synchronous=FULL")
                self.db.execute(
                    "CREATE TABLE IF NOT EXISTS snapshots ("
                    "id INTEGER PRIMARY KEY, digest TEXT UNIQUE NOT NULL,"
                    "payload BLOB NOT NULL)"
                )
                self._trim()
        except BaseException:
            self.db.close()
            raise

    def __enter__(self) -> History:
        return self

    def __exit__(self, *args: object) -> None:
        self.db.close()

    def usage(self) -> tuple[int, int]:
        """Live record count and compressed bytes, excluding SQLite overhead."""
        count, size = self.db.execute(
            "SELECT count(*), coalesce(sum(length(payload)),0) FROM snapshots"
        ).fetchone()
        return count, size

    def _trim(self) -> None:
        n, size = self.usage()
        if n <= self.max_entries and size <= self.max_bytes:
            return
        rows = self.db.execute("SELECT id,length(payload) FROM snapshots ORDER BY id")
        last = 0
        for last, length in rows:
            n -= 1
            size -= length
            if n <= self.max_entries and size <= self.max_bytes:
                break
        rows.close()
        self.db.execute("DELETE FROM snapshots WHERE id<=?", (last,))

    def save(self, record: Record) -> str:
        """Commit before returning a reference. Duplicate reads never renew age."""
        data = encode(record)
        key = _identity(data)
        payload = zlib.compress(data, level=1)
        if len(payload) > self.max_bytes:
            raise ValueError("Snapshot exceeds the local evidence budget")
        with self.db:
            result = self.db.execute(
                "INSERT INTO snapshots(digest,payload) VALUES(?,?) "
                "ON CONFLICT(digest) DO NOTHING",
                (key, payload),
            )
            if result.rowcount:
                self._trim()
            else:
                if self._bytes(key) != data:
                    raise ValueError("Inconsistent snapshot")
        return key

    def _bytes(self, key: str) -> bytes:
        row = self.db.execute(
            "SELECT payload FROM snapshots WHERE digest=?", (key,)
        ).fetchone()
        if row is None:
            raise KeyError(key)
        try:
            data = zlib.decompress(row[0])
        except zlib.error as exc:
            raise ValueError("Corrupt snapshot") from exc
        if _identity(data) != key:
            raise ValueError("Wrong snapshot digest")
        return data

    def load(self, key: str) -> Record:
        """Read a new copy or fail explicitly after eviction or corruption."""
        result: Record = json.loads(self._bytes(key))
        return result

    def query(self, tracker: Fusion, now: int) -> Record | None:
        """No output without a current supported posterior and durable evidence."""
        full = tracker.query(now)
        return None if full is None else self.compact(full)

    def compact(self, full: Record) -> Record:
        """Retain signed terms and provenance locally. Send only the marginal."""
        if (
            full.get("schema") != "oasis.boxcar/1"
            or "fusion" not in full
            or (
                full.get("current_observation") is not False
                or full["absolute_covariance"] is not None
            )
        ):
            raise ValueError("Expected a conditional observational posterior")
        return summary(full, self.save(full))


def summary(full: Record, key: str, schema: str = "oasis.world.query/1") -> Record:
    """Marginal with a store-specific reference to the complete evidence."""
    result: Record = {
        k: full[k]
        for k in (
            "frame",
            "clock",
            "installation",
            "revision",
            "association",
            "query_ns",
            "observed_ns",
            "anchor_ns",
            "prediction",
            "views",
            "state",
            "xyz_xyzw",
            "current_observation",
            "absolute_covariance",
            "bounds",
        )
    }
    result.update(
        schema=schema,
        conditional_covariance=full["covariance"],
        unresolved=full["unresolved"],
        evidence_sha256=key,
    )
    return result
