################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Transactional dynamic history. Independent of calibration or qualification."""

from __future__ import annotations

import sqlite3
from hashlib import sha256
from pathlib import Path

from .archive import Record
from .archive import positive
from .blocks import Block
from .blocks import Builder
from .blocks import Frame
from .blocks import reconstruct
from .blocks import unpack
from .blocks import verify
from .fusion import Fusion


class Journal:
    """Single writer. Snapshot count and unique stored bytes are hard budgets."""

    def __init__(self, directory: Path, *, max_entries: int, max_bytes: int) -> None:
        positive(max_entries, max_bytes)
        self.max_entries = max_entries
        self.max_bytes = max_bytes
        self.inserted_bytes = 0
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.path = directory / "world-observations-v2.sqlite3"
        self.db = sqlite3.connect(self.path, timeout=0.05)
        self.builder = Builder()
        try:
            with self.db:
                self.db.execute("PRAGMA journal_mode=WAL")
                self.db.execute("PRAGMA synchronous=FULL")
                self.db.execute("PRAGMA wal_autocheckpoint=512")
                self.db.execute("PRAGMA journal_size_limit=4194304")
                self.db.execute(
                    "CREATE TABLE IF NOT EXISTS snapshots (id INTEGER PRIMARY KEY, digest TEXT UNIQUE NOT NULL, payload BLOB NOT NULL)"
                )
                self.db.execute(
                    "CREATE TABLE IF NOT EXISTS blocks (digest TEXT PRIMARY KEY, payload BLOB NOT NULL)"
                )
                self.db.execute(
                    "CREATE TABLE IF NOT EXISTS used (digest TEXT PRIMARY KEY, newest INTEGER NOT NULL)"
                )
                self._trim()
        except BaseException:
            self.db.close()
            raise

    def __enter__(self) -> Journal:
        return self

    def __exit__(self, *args: object) -> None:
        self.db.close()

    def usage(self) -> tuple[int, int]:
        row = self.db.execute(
            "SELECT count(*), coalesce(sum(length(payload)),0) + (SELECT coalesce(sum(length(payload)),0) FROM blocks) FROM snapshots"
        ).fetchone()
        return row[0], row[1]

    def _trim(self) -> None:
        # FIFO implies a block can be freed exactly when its most recent
        # referencing manifest is evicted. Duplicate reads never renew it.
        while True:
            n, size = self.usage()
            if n <= self.max_entries and size <= self.max_bytes:
                break
            oldest = self.db.execute("SELECT min(id) FROM snapshots").fetchone()[0]
            if oldest is None:
                raise ValueError("Orphaned evidence")
            self.db.execute(
                "DELETE FROM blocks WHERE digest IN (SELECT digest FROM used WHERE newest<=?)",
                (oldest,),
            )
            self.db.execute("DELETE FROM used WHERE newest<=?", (oldest,))
            self.db.execute("DELETE FROM snapshots WHERE id=?", (oldest,))

    def _parts(self, keys: list[str]) -> dict[str, bytes]:
        records: dict[str, bytes] = {}
        # Below the SQLite legacy limit of 999 parameters
        for pos in range(0, len(keys), 512):
            group = keys[pos : pos + 512]
            slots = ",".join("?" for _ in group)
            records.update(
                self.db.execute(
                    "SELECT digest,payload FROM blocks WHERE digest IN (" + slots + ")",
                    group,
                )
            )
        return records

    def commit(self, frame: Frame) -> Record:
        """Accept only Builder frames. Commit and verify before exposing a key."""
        if frame.size > self.max_bytes:
            raise ValueError("Snapshot exceeds evidence budget")
        reply = verify(frame)
        root = frame.root
        # Backpressure rather than unlimited WAL growth under pinned readers.
        # Allow two checkpoint spans or one large transaction before retry.
        wal = Path(str(self.path) + "-wal")
        if wal.exists() and wal.stat().st_size > max(8388608, 2 * self.max_bytes):
            if self.db.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()[0]:
                raise ValueError("Reader is blocking the evidence checkpoint")
        if any(sha256(b.data).hexdigest() != b.key for b in frame.parts):
            raise ValueError("Corrupt evidence frame")
        added = 0
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            existing = self.db.execute(
                "SELECT payload FROM snapshots WHERE digest=?", (root.key,)
            ).fetchone()
            blobs = {part.key: part.data for part in frame.parts}
            present = self._parts(list(blobs))
            if any(blobs[k] != v for k, v in present.items()):
                raise ValueError("Corrupt retained block")
            if existing:
                if existing[0] != root.data or len(present) != len(blobs):
                    raise ValueError("Corrupt retained snapshot")
            else:
                fresh = [(k, v) for k, v in blobs.items() if k not in present]
                for pos in range(0, len(fresh), 512):
                    missing = [k for k, _ in fresh[pos : pos + 512]]
                    marks = ",".join("?" for _ in missing)
                    if self.db.execute(
                        "SELECT 1 FROM used WHERE digest IN (" + marks + ")", missing
                    ).fetchone():
                        raise ValueError("Missing retained block")
                self.db.executemany("INSERT INTO blocks VALUES (?,?)", fresh)
                cursor = self.db.execute(
                    "INSERT INTO snapshots(digest,payload) VALUES (?,?)",
                    (root.key, root.data),
                )
                self.db.executemany(
                    "INSERT INTO used VALUES (?,?)",
                    ((k, cursor.lastrowid) for k, _ in fresh),
                )
                keys = list(present)
                for pos in range(0, len(keys), 512):
                    group = keys[pos : pos + 512]
                    slots = ",".join("?" for _ in group)
                    touched = self.db.execute(
                        "UPDATE used SET newest=? WHERE digest IN (" + slots + ")",
                        (cursor.lastrowid, *group),
                    )
                    if touched.rowcount != len(group):
                        raise ValueError("Missing retention metadata")
                added = len(root.data) + sum(len(v) for _, v in fresh)
                self._trim()
                if self.db.execute(
                    "SELECT payload FROM snapshots WHERE digest=?", (root.key,)
                ).fetchone() != (root.data,) or self._parts(
                    [k for k, _ in fresh]
                ) != dict(
                    fresh
                ):
                    raise ValueError("Failed snapshot verification")
        self.inserted_bytes += added
        return reply

    def load(self, key: str) -> Record:
        """Read and verify all bytes on one consistent SQLite snapshot."""
        with self.db:
            self.db.execute("BEGIN")
            row = self.db.execute(
                "SELECT payload FROM snapshots WHERE digest=?", (key,)
            ).fetchone()
            if row is None:
                raise KeyError(key)
            head = unpack(Block(key, row[0]))
            keys = head["rows"] + list(head["sources"].values())
            parts = self._parts(keys)
            if set(keys) != parts.keys():
                raise ValueError("Missing referenced block")
        return reconstruct(head, {k: Block(k, v).raw() for k, v in parts.items()})

    def query(self, tracker: Fusion, now: int) -> Record | None:
        full = tracker.query(now)
        if full is None:
            return None
        solution = tracker.solve(now)
        if solution is None:
            raise ValueError("Lost snapshot")
        return self.commit(self.builder.prepare(full, solution))
