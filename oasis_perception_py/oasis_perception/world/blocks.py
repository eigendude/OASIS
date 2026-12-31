################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exact local representation of conditional world reports, version two."""

from __future__ import annotations

import json
import struct
import zlib
from dataclasses import dataclass
from hashlib import sha256

import numpy as np

from .archive import Record
from .archive import encode
from .retention import summary
from .smoothing import Trajectory
from .travel import Reading


@dataclass(frozen=True)
class Block:
    """Digest covers the exact stored bytes, including the compression tag."""

    key: str
    data: bytes

    @classmethod
    def pack(cls, raw: bytes, level: int) -> Block:
        data = b"z" + zlib.compress(raw, level) if level else b"r" + raw
        return cls(sha256(data).hexdigest(), data)

    def raw(self) -> bytes:
        if sha256(self.data).hexdigest() != self.key:
            raise ValueError("Wrong evidence digest")
        if self.data[:1] == b"r":
            return self.data[1:]
        if self.data[:1] == b"z":
            try:
                return zlib.decompress(self.data[1:])
            except zlib.error as exc:
                raise ValueError("Corrupt evidence block") from exc
        raise ValueError("Unknown block encoding")


@dataclass(frozen=True)
class Frame:
    """Internal immutable bundle. Only the store may release the reply."""

    root: Block
    parts: tuple[Block, ...]
    reply: bytes

    @property
    def size(self) -> int:
        return len(self.root.data) + sum(len(p.data) for p in self.parts)


# Size of canonical metadata in bytes, excluding the binary coefficient tail
_HEADER = struct.Struct("<I")
_SCHEMA = "oasis.world.query/2"


class Builder:
    """Per owner, cache just the previous query's immutable row identities."""

    def __init__(self, level: int = 0) -> None:
        if type(level) is not int or not 0 <= level <= 9:
            raise ValueError("Bad compression level")
        self.level = level
        self._rows: dict[int, tuple[Reading, Block]] = {}
        self._sources: dict[str, Block] = {}

    def prepare(self, full: Record, solution: Trajectory) -> Frame:
        """Freeze one Fusion.query and its matching guarded solve, in one turn."""
        info = full["fusion"].copy()
        if (
            full["schema"] != "oasis.boxcar/1"
            or full["current_observation"] is not False
            or full["absolute_covariance"] is not None
            or full["observed_ns"] != solution.observed_ns
        ):
            raise ValueError("Expected an observational posterior")
        row_cache: dict[int, tuple[Reading, Block]] = {}
        source_cache: dict[str, Block] = {}
        keys: list[str] = []
        gains: list[list[float]] = []
        for row, data in zip(solution.rows, info.pop("observations"), strict=True):
            gains.append(data["signed_state_gain"])
            cached = self._rows.get(id(row))
            if cached is None:
                fixed = data.copy()
                del fixed["signed_state_gain"]
                cached = (row, Block.pack(encode(fixed), 1))
            row_cache[id(row)] = cached
            keys.append(cached[1].key)
        for key, text in info.pop("source_evidence_utf8").items():
            saved = self._sources.get(key)
            if saved is None:
                raw = text.encode("utf-8")
                if sha256(raw).hexdigest() != key:
                    raise ValueError("Invalid source digest")
                saved = Block.pack(raw, 1)
            source_cache[key] = saved
        self._rows, self._sources = row_cache, source_cache
        parts = tuple(b for _, b in row_cache.values()) + tuple(source_cache.values())
        # Only floating-point coefficients use binary. Keep original integer
        # times and all names, signs, unresolved effects and bounds intact.
        binary: list[float] = []
        for name in ("state", "body"):
            record = info[name].copy()
            layout: dict[str, int] = {}
            for factor, values in record.pop("factors").items():
                layout[factor] = len(values[0])
                for vector in values:
                    binary.extend(vector)
            record["layout"] = list(layout.items())
            info[name] = record
        head = encode(
            {
                "version": 2,
                "report": {**full, "fusion": info},
                "rows": keys,
                "gains": gains,
                "sources": {k: b.key for k, b in source_cache.items()},
            }
        )
        packed = np.asarray(binary, dtype="<f8")
        if not np.isfinite(packed).all():
            raise ValueError("Nonfinite factors")
        root = Block.pack(_HEADER.pack(len(head)) + head + packed.tobytes(), self.level)
        return Frame(root, parts, encode(summary(full, root.key, _SCHEMA)))


def verify(frame: Frame) -> Record:
    """Validate a writer handoff, including the exact dependencies and reply."""
    raw = frame.root.raw()
    size = _HEADER.unpack_from(raw)[0]
    header = json.loads(raw[_HEADER.size : _HEADER.size + size])
    if header["version"] != 2 or set(
        header["rows"] + list(header["sources"].values())
    ) != {b.key for b in frame.parts}:
        raise ValueError("Wrong snapshot dependencies")
    reply = summary(header["report"], frame.root.key, _SCHEMA)
    if encode(reply) != frame.reply:
        raise ValueError("Wrong snapshot reply")
    return reply


def unpack(root: Block) -> Record:
    """Verify the manifest and restore IEEE binary64 signed factors."""
    raw = root.raw()
    if len(raw) < _HEADER.size:
        raise ValueError("Missing manifest")
    size = _HEADER.unpack_from(raw)[0]
    offset = _HEADER.size + size
    head: Record = json.loads(raw[_HEADER.size : offset])
    if head["version"] != 2:
        raise ValueError("Unknown snapshot format")
    info = head["report"]["fusion"]
    for name, height in (("state", 2), ("body", 6)):
        record = info[name]
        record["factors"] = {}
        for key, width in record.pop("layout"):
            a = np.frombuffer(raw, dtype="<f8", count=height * width, offset=offset)
            record["factors"][key] = a.reshape(height, width).tolist()
            offset += a.nbytes
    if offset != len(raw):
        raise ValueError("Inconsistent factor layout")
    return head


def reconstruct(head: Record, parts: dict[str, bytes]) -> Record:
    """Require all referenced blocks, never a nearest replacement."""
    report: Record = head["report"]
    info = report["fusion"]
    info["observations"] = [
        {**json.loads(parts[key]), "signed_state_gain": gain}
        for key, gain in zip(head["rows"], head["gains"], strict=True)
    ]
    info["source_evidence_utf8"] = {}
    for digest, key in head["sources"].items():
        if sha256(parts[key]).hexdigest() != digest:
            raise ValueError("Source identity mismatch")
        info["source_evidence_utf8"][digest] = parts[key].decode("utf-8")
    return report
