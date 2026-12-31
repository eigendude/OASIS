# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Offline diagnostic envelope only. A dropped record cuts both endpoint chains."""

from __future__ import annotations

import hashlib
import json
import math
from collections.abc import Callable
from collections.abc import Sequence
from socket import socket
from typing import Any
from typing import Never

import numpy as np


def clean(a: Any) -> Any:
    if isinstance(a, dict):
        return {k: clean(v) for k, v in a.items()}
    if isinstance(a, np.ndarray):
        return clean(a.tolist())
    if isinstance(a, (list, tuple)):
        return [clean(v) for v in a]
    if isinstance(a, np.generic):
        a = a.item()
    if isinstance(a, float) and not math.isfinite(a):
        return None
    return a


# Separate experimental envelope, bounded to the native payload limit
VERSION = "oasis.station.experimental.rail/1"
MAX_SIZE = 32768


def encode(a: Any) -> bytes:
    return json.dumps(
        clean(a), allow_nan=False, separators=(",", ":"), sort_keys=True
    ).encode()


def sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def identity(binding: str, route: str, packet_sha: str, e: Sequence[int]) -> str:
    return sha(encode([binding, route, packet_sha, e[1], e[2], e[3], e[4], e[31]]))


def pack(
    binding: str, route: str, packet_sha: str, e: Sequence[int], details: dict[str, Any]
) -> bytes:
    # No native/1 topic, world-model objects or recurring static matrices.
    key = identity(binding, route, packet_sha, e)
    record = encode(
        dict(
            schema=VERSION,
            id=key,
            binding=binding,
            route=route,
            packet_sha256=packet_sha,
            header=e,
            expires_ns=e[4] + 100000000,
            authority=False,
            measurement=details,
        )
    )
    if len(record) > MAX_SIZE:
        raise ValueError("oversize")
    return record


def deliver(channel: socket, record: bytes, invalidate: Callable[[], None]) -> bool:
    if len(record) <= MAX_SIZE:
        try:
            if channel.send(record) == len(record):
                return True
        except OSError:
            pass
    invalidate()
    return False


class Audit:
    """Fail-closed, single-pass offline reader of a manifest-bound stream."""

    def __init__(self, binding: str, route: str) -> None:
        self.binding, self.route = binding, route
        self.last: tuple[str, list[int], list[float]] | None = None

    def read(self, record: bytes, digest: str) -> dict[str, Any]:
        prev, self.last = self.last, None
        if len(record) > MAX_SIZE or sha(record) != digest:
            raise ValueError("packet")
        row: dict[str, Any] = json.loads(record, parse_constant=self.reject)
        e = row["header"]
        if len(e) != 32 or not all(type(k) is int for k in e):
            raise ValueError("clock")
        key = identity(self.binding, self.route, row["packet_sha256"], e)
        if (
            row["authority"] is not False
            or row["schema"] != VERSION
            or row["route"] != self.route
            or row["binding"] != self.binding
            or row["id"] != key
            or row["expires_ns"] != e[4] + 100000000
        ):
            raise ValueError("binding")
        m = row["measurement"]
        if m["withdrawal"] and (m["endpoint_m"] is not None or m["pair"] is not None):
            raise ValueError("withdrawal")
        if m["endpoint_m"] is not None:
            if (
                not m["use_ns"]
                or not e[4] <= m["use_ns"] < row["expires_ns"]
                or len(m["endpoint_m"]) != 8
                or not all(math.isfinite(v) for v in m["endpoint_m"])
            ):
                raise ValueError("expiry or endpoint")
            if m["pair"] is not None:
                from continuous import consecutive

                if (
                    not prev
                    or m["pair"]["original"] != prev[0]
                    or m["pair"]["current"] != key
                    or m["use_ns"] >= prev[1][4] + 100000000
                    or not consecutive(prev[1], e)
                    or not np.array_equal(
                        np.subtract(m["endpoint_m"], prev[2]), m["pair"]["delta_m"]
                    )
                ):
                    raise ValueError("broken contrast")
            self.last = (key, e, m["endpoint_m"])
        elif m["pair"] is not None or not m["withdrawal"]:
            raise ValueError("unsupported endpoint")
        return row

    @staticmethod
    def reject(x: str) -> Never:
        raise ValueError(x)
