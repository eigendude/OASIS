################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Lossless capture metadata shared by the recorder and offline processing."""

from __future__ import annotations

import hashlib
import json
import sqlite3
from collections.abc import Iterator
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Record:
    """One unresampled ROS observation. All clocks are integer Unix ns.

    received_ns is local callback entry. DDS fields can be unavailable.
    The native header and any nested stamps stay inside message.
    """

    topic: str
    received_ns: int
    message: dict[str, Any]
    source_ns: int | None = None
    dds_received_ns: int | None = None
    publisher: str | None = None
    sequence: int | None = None


def records(path: Path, sha256: str | None = None) -> Iterator[Record]:
    """Read original callback order without ROS or file mutation."""
    with path.open("rb") as stream:
        if sha256 is not None:
            if hashlib.file_digest(stream, "sha256").hexdigest() != sha256:
                raise ValueError("Recording digest mismatch")
            stream.seek(0)
        for number, line in enumerate(stream, 1):
            row: dict[str, Any] = json.loads(line)
            if (
                not isinstance(row["message"], dict)
                or type(row["received_ns"]) is not int
            ):
                raise ValueError(f"Invalid observation on line {number}")
            yield Record(
                row["topic"],
                row["received_ns"],
                row["message"],
                row.get("source_ns"),
                row.get("dds_received_ns"),
                row.get("publisher"),
                row.get("sequence"),
            )


def verify_receipts(samples: Path, bag: Path) -> int:
    """Match each exported row to its native topic, timestamp and CDR receipt.

    The original recorder alternated samples and std_msgs/String receipts.
    Open only closed SQLite bags. No WAL recovery or DDS support is needed.
    """
    wal: Path = bag.with_name(bag.name + "-wal")
    if wal.exists() and wal.stat().st_size:
        raise ValueError("Uncheckpointed recording")
    query: str = """SELECT name,timestamp,CASE WHEN name='/oasis/observation/receipt'
             THEN data END FROM messages JOIN topics ON topics.id=topic_id
             ORDER BY messages.id"""
    count: int = 0
    with closing(
        sqlite3.connect(bag.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    ) as db:
        rows: sqlite3.Cursor = db.execute(query)
        for count, record in enumerate(records(samples), 1):
            sample: tuple[str, int, None] | None = rows.fetchone()
            receipt: tuple[str, int, bytes] | None = rows.fetchone()
            if (
                sample != (record.topic, record.received_ns, None)
                or not receipt
                or receipt[0] != "/oasis/observation/receipt"
                or receipt[1] != record.received_ns
            ):
                raise ValueError(f"Unpaired native record at {count}")
            data: bytes = receipt[2]
            if (
                data[:4] != b"\x00\x01\x00\x00"
                or int.from_bytes(data[4:8], "little") != len(data) - 8
                or not data.endswith(b"\0")
            ):
                raise ValueError(f"Invalid CDR receipt at {count}")
            expected: dict[str, Any] = {
                "topic": record.topic,
                "publisher": record.publisher,
                "sequence": record.sequence,
                "source_ns": record.source_ns,
                "dds_received_ns": record.dds_received_ns,
            }
            if json.loads(data[8:-1]) != expected:
                raise ValueError(f"Receipt differs at {count}")
        if not count or rows.fetchone():
            raise ValueError("Empty or incomplete sample export")
    return count
