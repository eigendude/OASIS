# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Station source envelope and independent, expiring MegaPegasus intake."""

from __future__ import annotations

import hashlib
import json
import math
import socket
import statistics
import struct
from collections.abc import Callable
from typing import Any

from registration import bound


def canonical(row: Row) -> bytes:
    return json.dumps(
        row, separators=(",", ":"), sort_keys=True, allow_nan=False
    ).encode()


Row = dict[str, Any]
SCHEMA: str = "oasis.station.native/1"
TOPIC: str = "/oasis/station/measurement/optical_v1"
LIMIT: int = 32768
PREFIX: struct.Struct = struct.Struct("!I")


def identity(row: Row) -> str:
    return hashlib.sha256(canonical(row)).hexdigest()


def local_pair() -> tuple[socket.socket, socket.socket]:
    """One-way, nonblocking local handoff. Set capacity before activation.

    Some hosts default to less than a single ordinary motion packet. The
    kernel may reserve additional bytes. This is not a flow control credit.
    """
    writer, reader = socket.socketpair()
    try:
        required: int = LIMIT + PREFIX.size
        for end, key in ((writer, socket.SO_SNDBUF), (reader, socket.SO_RCVBUF)):
            end.setblocking(False)
            end.setsockopt(socket.SOL_SOCKET, key, required)
            if end.getsockopt(socket.SOL_SOCKET, key) < required:
                raise OSError("insufficient optical packet buffer")
        return writer, reader
    except BaseException:
        writer.close()
        reader.close()
        raise


def send_once(link: socket.socket, packet: bytes) -> bool:
    """Worker only. Retire the stream after any partial write."""
    if not 0 < len(packet) <= LIMIT:
        return False
    frame: bytes = PREFIX.pack(len(packet)) + packet
    try:
        if link.send(frame, socket.MSG_DONTWAIT) == len(frame):
            return True
    except BlockingIOError:
        return False
    except OSError:
        pass
    link.close()
    return False


def receive(link: socket.socket) -> bytes:
    """Dedicated relay only. The reader never waits on this connection."""

    def exact(count: int) -> bytes:
        data: bytearray = bytearray()
        while len(data) < count:
            piece: bytes = link.recv(count - len(data))
            if not piece:
                raise EOFError("incomplete Station record")
            data.extend(piece)
        return bytes(data)

    length: int = PREFIX.unpack(exact(PREFIX.size))[0]
    if not 0 < length <= LIMIT:
        raise ValueError("unexpected Station length")
    return exact(length)


def packet(
    basis: Row, current: Row, previous: Row | None, motion: Row | None, reason: str
) -> bytes:
    """Preserve both endpoint receipts, including any negative observation."""
    row: Row = {
        "schema": SCHEMA,
        "basis": basis,
        "to": current,
        "from": previous if motion else None,
        "motion": motion,
        "valid": current["valid"],
        "reason": reason,
        "absolute_covariance": None,
        "motion_authority": False,
    }
    data: bytes = canonical(row)
    if len(data) > LIMIT:
        raise ValueError("Station packet too large")
    return data


def _hex(value: Any, width: int) -> bool:
    return (
        isinstance(value, str)
        and len(value) == width
        and set(value) <= set("0123456789abcdef")
        and value != "0" * width
    )


def _finite(x: Any) -> bool:
    return type(x) in (int, float) and math.isfinite(x)


def _pair(a: Row, b: Row, m: Row) -> bool:
    period: int = max(a["frame_us"], b["frame_us"])
    ticks: int = b["sensor_ns"] - a["sensor_ns"]
    delta: int = b["header_ns"] - a["header_ns"]
    key: str
    for key in ("ordinal", "sequence", "publisher_sequence"):
        if b[key] - a[key] != 1:
            return False
    for key in ("crop_x", "crop_y", "crop_w", "crop_h", "failed", "dropped"):
        if b[key] != a[key]:
            return False
    if not all(
        period * 500 < t < period * 1500 and t <= 100000000 for t in (ticks, delta)
    ):
        return False
    dt: float = ticks * 1e-9
    ds: float = m["displacement_m"]
    tracks: list[list[float]] = m["features"]
    reverse: list[list[float]] = m["reverse"]
    if not (
        m["axis"] == "contact+s"
        and type(m["start_header_ns"]) is int
        and type(m["end_header_ns"]) is int
        and m["start_header_ns"] == a["header_ns"]
        and m["end_header_ns"] == b["header_ns"]
        and m["dt_s"] == dt
        and _finite(ds)
        and _finite(m["velocity_mps"])
        and m["velocity_mps"] == ds / dt
        and _finite(m["scatter_m"])
        and 0 <= m["scatter_m"]
        and 4 <= len(tracks) == len(reverse) <= m["attempted"] <= 32
        and 2 * len(tracks) > m["attempted"]
    ):
        return False
    offsets: list[float] = []
    f: list[float]
    back: list[float]
    for f, back in zip(tracks, reverse):
        if not (
            len(f) == 6
            and len(back) == 3
            and all(_finite(x) for x in f + back)
            and 0 <= f[0] < 640
            and 0 <= f[2] < 640
            and 0 <= f[1] < 480
            and 0 <= f[3] < 480
            and 0 <= f[4] < 20
            and 0 <= f[5] < 0.8
            and 0 <= back[0] < 20
            and abs(math.hypot(f[0] - back[1], f[1] - back[2]) - f[5]) < 1e-4
            and abs(f[1] - f[3]) < 1.5
        ):
            return False
        offsets.append(f[2] - f[0])
    dx: float = m["dx_px"]
    q: float = m["conditional_scale_matrix"][0]
    # Feature coordinates were added in single precision at full-frame
    # offsets below 640 px. Allow two endpoint roundings (1e-4 px).
    return (
        _finite(dx)
        and abs(statistics.median(offsets) - dx) < 1e-4
        and all(abs(x - dx) < 1.5001 for x in offsets)
        and abs(b["panel"]["u_px"] - a["panel"]["u_px"] - dx) < 1.5
        and _finite(q)
        and q > 0
        and m["conditional_scale_matrix"] == [q, q / dt, q / dt, q / (dt * dt)]
    )


class Intake:
    """One pinned route. Return immutable bytes and exact receipt, never a state.

    The independent registration cache authorizes the canonical endpoint
    digest at use time. Nothing in this stream creates a cache entry.
    """

    def __init__(
        self,
        basis: Row,
        relay: str,
        supported: Callable[[str, int], bool],
        *,
        fixture: bool = False,
    ) -> None:
        kind: str = "synthetic" if fixture else "station"
        if (
            basis["kind"] != kind
            or basis["source"] != "station"
            or not _hex(basis["writer"], 32)
            or not _hex(basis["boot"], 32)
            or not (_hex(relay, 32) or _hex(relay, 48))
            or type(basis["generation"]) is not int
            or basis["generation"] <= 0
            or not all(
                _hex(basis[k], 64)
                for k in (
                    "camera",
                    "parent",
                    "survey",
                    "mount",
                    "track",
                    "placement_id",
                    "stripe",
                    "calibration",
                    "fit_source",
                    "lock_file",
                )
            )
            or (not fixture and not _hex(basis["registration_implementation"], 40))
        ):
            raise ValueError("unbound Station route")
        self.basis: bytes = canonical(basis)
        self.relay: str = relay
        self.supported: Callable[[str, int], bool] = supported
        self.previous: bytes | None = None
        self.last: int = 0
        self.retired: bool = False

    def retire(self) -> None:
        self.previous = None
        self.retired = True

    def read(self, data: bytes, publisher: str, receipt: int, now: int) -> Row | None:
        validated = self.read_view(data, publisher, receipt, now)
        return validated[0] if validated else None

    def read_view(
        self, data: bytes, publisher: str, receipt: int, now: int
    ) -> tuple[Row, Row] | None:
        """Validate once and expose the same parsed view to a local consumer.

        Call this OR read for a delivery. The caller owns the parsed dict,
        while the receipt pins immutable bytes. Never re-use a view on loss.
        """
        previous: bytes | None = self.previous
        self.previous = None
        if (
            self.retired
            or publisher != self.relay
            or not 0 < len(data) <= LIMIT
            or type(receipt) is not int
            or type(now) is not int
            or receipt > now
        ):
            return None
        try:
            # Freeze once at entry. bytes(existing_bytes) reuses that object.
            data = bytes(data)
            row: Row = json.loads(data)
            basis: Row = row["basis"]
            b: Row = row["to"]
            a: Row | None = row["from"]
            m: Row | None = row["motion"]
            if (
                canonical(basis) != self.basis
                or packet(basis, b, a, m, row["reason"]) != data
                or not isinstance(row["reason"], str)
                or type(b["header_ns"]) is not int
                or not self.last < b["header_ns"] <= receipt
            ):
                return None
            self.last = b["header_ns"]
            if b["valid"] is not True:
                return None
            endpoint: Row
            prior_bytes: bytes | None = None
            end_bytes: bytes
            for endpoint in ([a, b] if a is not None else [b]):
                if not all(
                    type(endpoint[k]) is int and endpoint[k] > 0
                    for k in (
                        "sensor_ns",
                        "header_ns",
                        "expires_ns",
                        "ordinal",
                        "generation",
                        "frame_us",
                        "exposure_us",
                        "publisher_sequence",
                    )
                ):
                    return None
                p: Row = endpoint["panel"]
                if not (
                    type(endpoint["sequence"]) is int
                    and endpoint["sequence"] >= 0
                    and endpoint["valid"] is True
                    and endpoint["generation"] == basis["generation"]
                    and endpoint["version"] == 1
                    and endpoint["format"] == 2
                    and (endpoint["cols"], endpoint["rows"]) == (640, 480)
                    and basis["last_ns"] < endpoint["header_ns"] <= receipt <= now
                    and now < endpoint["expires_ns"]
                    and p["reason"] == 3
                    and p["stripes"] == 1
                    and all(
                        _finite(p[k]) for k in ("u_px", "v_px", "contact_m", "side_m")
                    )
                    and _hex(endpoint["image_sha256"], 64)
                    and (
                        basis["kind"] == "synthetic"
                        or bound(basis, endpoint, endpoint["support"])
                    )
                ):
                    return None
                encoded: bytes = canonical(endpoint)
                if not self.supported(hashlib.sha256(encoded).hexdigest(), now):
                    return None
                if endpoint is a:
                    prior_bytes = encoded
                else:
                    end_bytes = encoded
            if m is not None:
                if a is None or not _pair(a, b, m):
                    return None
                if prior_bytes != previous:
                    # A gap withholds this pair. Only the independently
                    # supported current endpoint may start the next pair.
                    self.previous = end_bytes
                    return None
            elif a is not None:
                return None
            self.previous = end_bytes
            return {
                "packet": data,
                # The packet comparison above already proved canonical equality.
                "sha256": hashlib.sha256(data).hexdigest(),
                "received_ns": receipt,
                "used_ns": now,
            }, row
        except (
            ValueError,
            TypeError,
            KeyError,
            IndexError,
            ArithmeticError,
            RecursionError,
        ):
            return None
