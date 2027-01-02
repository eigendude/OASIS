# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Private Station optical records. Framing carries evidence, never permission."""

from __future__ import annotations

import json
import math
import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

HEADER = struct.Struct("<4sHHII16s32s32s32s15Q4H")
LIMIT = 65536
RECORD = 512


class State(IntEnum):
    DIRECT = 1
    OCCUPIED = 2
    CLEAR = 3
    MISSING = 4
    AMBIGUOUS = 5
    REJECTED = 6
    CONFLICT = 7
    WITHDRAWN = 8
    PROVISIONAL = 9


@dataclass(frozen=True)
class Stamp:
    generation: int
    ordinal: int
    sequence: int
    delivery: int
    header_ns: int
    sensor_ns: int
    start_mono_ns: int
    done_mono_ns: int
    done_wall_ns: int
    exposure_us: int
    dropped: int
    failed: int
    queue_lost: int
    previous_sensor_ns: int
    previous_header_ns: int


@dataclass(frozen=True)
class Origin:
    instance: bytes
    build: bytes
    calibration: bytes
    registration: bytes

    def check(self) -> None:
        for value, n in zip(vars(self).values(), (16, 32, 32, 32), strict=True):
            if type(value) is not bytes or len(value) != n or not any(value):
                raise ValueError("Invalid optical origin")


def unique(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("Duplicate optical field")
    return result


def number(token: str) -> float:
    f = float(token)
    if not math.isfinite(f):
        raise ValueError("Non-finite optical value")
    return f


@dataclass(frozen=True)
class Packet:
    origin: Origin
    stamp: Stamp
    state: State
    reason: int
    evidence: dict[str, Any]
    observer: bytes = b""

    def encode(self) -> bytes:
        self.origin.check()
        if len(self.observer) not in (0, RECORD):
            raise ValueError("Invalid observer length")
        payload = (
            self.observer
            + json.dumps(self.evidence, allow_nan=False, separators=(",", ":")).encode()
        )
        size = HEADER.size + len(payload)
        if size > LIMIT:
            raise ValueError("Oversized optical record")
        if any(
            type(i) is not int or not 0 <= i < 2**64 for i in vars(self.stamp).values()
        ):
            raise ValueError("Invalid optical stamp")
        if (
            type(self.state) is not State
            or type(self.reason) is not int
            or not 0 <= self.reason <= 65535
        ):
            raise ValueError("Invalid optical status")
        header = HEADER.pack(
            b"STN2",
            2,
            HEADER.size,
            size,
            0,
            *vars(self.origin).values(),
            *vars(self.stamp).values(),
            self.state,
            self.reason,
            bool(self.observer),
            0,
        )
        checksum = zlib.crc32(payload, zlib.crc32(header))
        return header[:12] + struct.pack("<I", checksum) + header[16:] + payload

    @classmethod
    def decode(cls, data: bytes) -> Packet:
        if not HEADER.size < len(data) <= LIMIT:
            raise ValueError("Invalid optical length")
        r = HEADER.unpack_from(data)
        if r[:4] != (b"STN2", 2, HEADER.size, len(data)) or r[-2:] not in (
            (0, 0),
            (1, 0),
        ):
            raise ValueError("Invalid optical header")
        if r[4] != zlib.crc32(data[16:], zlib.crc32(data[:12] + bytes(4))):
            raise ValueError("Damaged optical record")
        end = HEADER.size + r[-2] * RECORD
        if end >= len(data):
            raise ValueError("Truncated optical record")
        origin = Origin(*r[5:9])
        origin.check()
        payload = json.loads(
            data[end:].decode("utf-8"),
            object_pairs_hook=unique,
            parse_constant=number,
            parse_float=number,
        )
        if type(payload) is not dict:
            raise ValueError("Invalid optical evidence")
        return cls(
            origin,
            Stamp(*r[9:24]),
            State(r[24]),
            r[25],
            payload,
            data[HEADER.size : end],
        )
