# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Contract checks with explicit synthetic identities and original ns."""

from __future__ import annotations

import copy
import socket

import pytest
from transport import Intake
from transport import Row
from transport import canonical
from transport import identity
from transport import packet
from transport import receive
from transport import send_once


def endpoint(i: int) -> Row:
    return {
        "version": 1,
        "sequence": i,
        "ordinal": i + 1,
        "publisher_sequence": i + 5,
        "sensor_ns": 5000000000 + i * 40000000,
        "header_ns": BASE + i * 40000000,
        "frame_us": 40000,
        "expires_ns": BASE + i * 40000000 + 100000000,
        "generation": 7,
        "format": 2,
        "exposure_us": 5000,
        "cols": 640,
        "rows": 480,
        "crop_x": 8,
        "crop_y": 8,
        "crop_w": 3280,
        "crop_h": 2460,
        "failed": 0,
        "dropped": 0,
        "image_sha256": "5" * 64,
        "valid": True,
        "panel": {
            "reason": 3,
            "stripes": 1,
            "u_px": 300 + i,
            "v_px": 270,
            "side_m": 0.18,
            "contact_m": 0.2 - i * 0.0005,
        },
    }


GID: str = "c" * 32
BASE: int = 1800000000000000000
BASIS: Row = dict(
    {
        k: "e" * 64
        for k in (
            "parent",
            "camera",
            "survey",
            "mount",
            "track",
            "placement_id",
            "stripe",
            "calibration",
            "fit_source",
            "lock_file",
        )
    },
    boot="a" * 32,
    writer="b" * 32,
    kind="synthetic",
    source="station",
    generation=7,
    last_ns=BASE - 1,
)


def movement(i: int) -> Row:
    q: float = 1e-6
    dt: float = 0.04
    return {
        "axis": "contact+s",
        "start_header_ns": endpoint(i - 1)["header_ns"],
        "end_header_ns": endpoint(i)["header_ns"],
        "dt_s": dt,
        "dx_px": 1.0,
        "displacement_m": -0.0005,
        "velocity_mps": -0.0005 / dt,
        "scatter_m": 0.0001,
        "conditional_scale_matrix": [q, q / dt, q / dt, q / (dt * dt)],
        "attempted": 4,
        "features": [[250 + j, 270, 251 + j, 270, 1, 0] for j in range(4)],
        "reverse": [[1, 250 + j, 270] for j in range(4)],
    }


def intake() -> Intake:
    pins: set[str] = {identity(endpoint(i)) for i in range(5)}
    return Intake(BASIS, GID, lambda key, now: key in pins, fixture=True)


def feed(s: Intake, i: int, m: Row | None = None) -> Row | None:
    data: bytes = packet(BASIS, endpoint(i), endpoint(i - 1) if m else None, m, "")
    t: int = endpoint(i)["header_ns"]
    return s.read(data, GID, t + 1, t + 2)


def test_pair() -> None:
    s: Intake = intake()
    assert feed(s, 0) and feed(s, 1, movement(1))
    assert not feed(s, 1, movement(1))
    assert not feed(s, 2, movement(2))
    assert feed(s, 3, movement(3))
    s.retire()
    assert not feed(s, 4)


def test_deadlines_and_source() -> None:
    wire: bytes = packet(BASIS, endpoint(0), None, None, "")
    assert not intake().read(wire, "d" * 32, BASE, BASE)
    assert not intake().read(wire, GID, BASE, BASE + 100000000)
    assert not intake().read(wire, GID, BASE - 1, BASE)
    assert not intake().read(wire + b" ", GID, BASE, BASE)
    assert not intake().read(b"x" * 32769, GID, BASE, BASE)
    with pytest.raises(ValueError):
        Intake(BASIS, GID, lambda a, t: True)
    bad: Row = copy.deepcopy(endpoint(0))
    bad["header_ns"] = float(BASE)
    assert not intake().read(packet(BASIS, bad, None, None, ""), GID, BASE, BASE)
    bad = endpoint(0)
    bad["sensor_ns"] += 1
    assert not intake().read(packet(BASIS, bad, None, None, ""), GID, BASE, BASE)
    assert not intake().read(
        packet(dict(BASIS, mount="6" * 64), endpoint(0), None, None, ""),
        GID,
        BASE,
        BASE,
    )


def test_bad_motion() -> None:
    key: str
    for key in (
        "velocity_mps",
        "conditional_scale_matrix",
        "features",
        "reverse",
        "dt_s",
        "displacement_m",
        "start_header_ns",
        "end_header_ns",
        "axis",
    ):
        s: Intake = intake()
        assert feed(s, 0)
        m: Row = movement(1)
        m[key] = None
        assert feed(s, 1, m) is None


def test_stream() -> None:
    a: socket.socket
    b: socket.socket
    a, b = socket.socketpair()
    data: bytes = canonical(endpoint(0))
    with a, b:
        assert send_once(a, data) and receive(b) == data
        assert not send_once(a, b"0" * 32769)
        a.sendall(b"\x00\x00\x00\x08abc")
        a.shutdown(socket.SHUT_WR)
        with pytest.raises(EOFError):
            receive(b)


def test_local_view() -> None:
    # A view cannot change the pinned continuation, even if a consumer edits it.
    a = intake()
    data = packet(BASIS, endpoint(0), None, None, "")
    t = endpoint(0)["header_ns"] + 1
    result = a.read_view(data, GID, t, t + 1)
    assert result is not None
    receipt, view = result
    assert canonical(view) == data == receipt["packet"]
    view["to"]["sensor_ns"] = 7
    assert feed(a, 1, movement(1))
    assert a.read_view(data, GID, t, t + 1) is None
    assert not feed(a, 2, movement(2))
    a.retire()
    assert a.read_view(data, GID, t, t + 1) is None


def test_receipt_reuses_original_bytes_and_digest() -> None:
    s = intake()
    assert feed(s, 0)
    data = packet(BASIS, endpoint(1), endpoint(0), movement(1), "")
    t = endpoint(1)["header_ns"] + 1
    result = s.read_view(data, GID, t, t)
    assert result is not None
    receipt, view = result
    assert receipt["packet"] is data
    assert receipt["sha256"] == identity(view)
    assert s.previous == canonical(endpoint(1))


def test_one_full_size_record_without_waiting() -> None:
    from transport import LIMIT
    from transport import local_pair

    writer, reader = local_pair()
    with writer, reader:
        assert not writer.getblocking() and not reader.getblocking()
        for size in (9100, LIMIT):
            assert send_once(writer, b"a" * size)
            assert receive(reader) == b"a" * size
        for _ in range(64):
            if not send_once(writer, b"b" * LIMIT):
                break
        else:
            raise AssertionError("unexpected queued stream")
