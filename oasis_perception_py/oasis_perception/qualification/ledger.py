################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Private append-only sidecar. A caller retains the last trusted head."""

from __future__ import annotations

import json
import sqlite3
from contextlib import closing
from hashlib import file_digest
from hashlib import sha256
from pathlib import Path

from .codec import Record
from .codec import digest
from .codec import encode
from .geometry import check
from .review import decision


GENESIS: str = "station.ledger/1"


def history(db: sqlite3.Connection, head: str) -> tuple[dict[str, Record], set[str]]:
    """Verify even historical dependencies and apply all current revocations."""
    rows: dict[str, Record] = {}
    revoked: set[str] = set()
    parent: str = GENESIS
    for key, raw in db.execute("SELECT id,body FROM events ORDER BY rowid"):
        row: Record = json.loads(raw)
        deps: list[str] = row["dependencies"]
        check(
            row["parent"] == parent
            and digest(row) == key
            and encode(row) == raw
            and set(deps) <= rows.keys(),
            "Broken evidence chain",
        )
        if row["kind"] == "revoke":
            revoked.update(deps)
        rows[key] = row
        parent = key
    check(parent == head, "Conflicting or truncated history")
    # A later revocation also affects earlier descendants
    for key, row in rows.items():
        if row["kind"] != "revoke" and revoked.intersection(row["dependencies"]):
            revoked.add(key)
    return rows, revoked


def original_files(value: Record, root: Path | None) -> None:
    """Resolve external pins only within an explicitly chosen offline archive."""
    files: Record = value.get("files", {})
    if not files:
        return
    if root is None:
        raise ValueError("Missing evidence archive")
    for name, pin in files.items():
        file: Path = (root / name).resolve(strict=True)
        check(
            file.is_relative_to(root.resolve()) and file.is_file(),
            "Unexpected archive path",
        )
        with file.open("rb") as stream:
            check(
                file_digest(stream, "sha256").hexdigest() == pin,
                "Evidence digest " + name,
            )


class Ledger:
    """Single-file transactions. No saved dynamic estimate is ever returned."""

    def __init__(self, path: Path) -> None:
        self.path: Path = path
        with closing(sqlite3.connect(path)) as db:
            db.execute(
                "CREATE TABLE IF NOT EXISTS events(id TEXT UNIQUE,body BLOB NOT NULL)"
            )

    def append(
        self, head: str, kind: str, value: Record, dependencies: list[str]
    ) -> str:
        """Compare and append once. Repin the returned head externally."""
        check(
            kind
            in {
                "observation",
                "certificate",
                "verification",
                "decision",
                "revoke",
                "rollback",
                "diagnostic",
            }
            and value
            and len(set(dependencies)) == len(dependencies),
            "Event type or dependencies",
        )
        check(kind in {"observation", "diagnostic"} or dependencies, "Missing evidence")
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("PRAGMA synchronous=FULL")
            db.execute("PRAGMA fullfsync=ON")
            db.execute("BEGIN IMMEDIATE")
            rows, revoked = history(db, head)
            check(
                set(dependencies) <= rows.keys()
                and not revoked.intersection(dependencies),
                "Unknown or revoked dependency",
            )
            if kind in {"observation", "verification", "certificate"}:
                check(
                    not any(
                        row["kind"] == kind and digest(row["value"]) == digest(value)
                        for row in rows.values()
                    ),
                    "Repeated or revoked evidence",
                )
            if kind == "certificate":
                check(
                    {
                        digest(rows[d]["value"])
                        for d in dependencies
                        if rows[d]["kind"] == "observation"
                    }
                    == set(value["references"]),
                    "Unbacked original observations",
                )
            if kind == "verification":
                check(
                    not any(
                        row["kind"] == "verification"
                        and (
                            row["value"]["ids"]["epoch"] == value["ids"]["epoch"]
                            or row["value"]["observed_ns"] >= value["from_ns"]
                        )
                        for row in rows.values()
                    ),
                    "Retired epoch or reused evidence window",
                )
                check(
                    any(
                        rows[d]["kind"] == "certificate"
                        and digest(rows[d]["value"]) == value["qualification"]
                        for d in dependencies
                    ),
                    "Unbound qualification",
                )
            if kind == "rollback":
                check(
                    len(dependencies) == 1
                    and rows[dependencies[0]]["kind"] == "certificate",
                    "Rollback needs one historical certificate",
                )
            row: Record = {
                "parent": head,
                "kind": kind,
                "value": value,
                "dependencies": dependencies,
            }
            body: bytes = encode(row)
            key: str = sha256(body).hexdigest()
            db.execute("INSERT INTO events VALUES(?,?)", (key, body))
            return key

    def read(self, head: str) -> tuple[dict[str, Record], set[str]]:
        with closing(sqlite3.connect(self.path)) as db:
            return history(db, head)

    def audit(self, head: str, root: Path) -> int:
        """Reopen every linked original, including historical and retired rows."""
        rows, _ = self.read(head)
        total: int = 0
        for row in rows.values():
            original_files(row["value"], root)
            total += len(row["value"].get("files", {}))
        return total

    def evaluate(
        self,
        head: str,
        now_ns: int,
        start_ns: int,
        epoch: str,
        root: Path | None = None,
    ) -> Record:
        """Use only the latest selection and subsequent verification."""
        try:
            rows, revoked = self.read(head)
            selected: str | None = None
            current: str | None = None
            for key, row in rows.items():
                if row["kind"] in ("certificate", "rollback"):
                    selected = (
                        key if row["kind"] == "certificate" else row["dependencies"][0]
                    )
                    current = None
                if row["kind"] == "verification":
                    current = key
            check(
                selected is not None
                and current is not None
                and selected in rows[current]["dependencies"]
                and not {selected, current} & revoked,
                "No current unrevoked evidence",
            )
            if selected and current:
                pending: list[str] = [current]
                checked: set[str] = set()
                while pending:
                    key = pending.pop()
                    if key not in checked:
                        original_files(rows[key]["value"], root)
                        pending.extend(rows[key]["dependencies"])
                        checked.add(key)
                return decision(
                    rows[selected]["value"],
                    rows[current]["value"],
                    now_ns,
                    start_ns,
                    epoch,
                )
            raise ValueError("Missing evidence")
        except (
            ValueError,
            KeyError,
            TypeError,
            IndexError,
            AttributeError,
            sqlite3.Error,
            OSError,
        ) as exc:
            return {
                "action": "hold",
                "reason": str(exc),
                "release": False,
                "motion": False,
                "dynamic": "expired",
            }
