# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exact exposure identity on the private Station observer channel."""
import json
import socket
from typing import Any

import pytest

from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import native_value
from oasis_control.nodes.station_direct import WIRE
from oasis_control.nodes.station_direct import Direct
from oasis_control.nodes.station_direct import observation
from oasis_control.nodes.station_service import StationService
from oasis_control.train import contact
from oasis_control.train.vision import Progress


def record(stamp: int, reason: int = 3) -> bytes:
    m = [1] * 32
    m[4] = stamp
    m[10:17] = [8, 8, 3280, 2460, 640, 480, 2]
    t = [1] * 13
    t[3] = stamp + 1
    return WIRE.pack(
        *m,
        105.0,
        230.0,
        0.01,
        0.224,
        0.0,
        1.0,
        75.0,
        contact.SPEC["placement_estimate_m"],
        reason,
        1,
        1,
        0,
        contact.DIGEST.encode(),
        *t
    )


def test_identity() -> None:
    with pytest.raises(ValueError):
        observation(record(12), 13)
    with pytest.raises(ValueError):
        observation(record(12)[:-1], 12)
    with pytest.raises(ValueError):
        observation(record(12).replace(contact.DIGEST.encode(), b"0" * 64), 12)
    for kind in (0, 1, 2, 4, 5):
        assert observation(record(12, kind), 12) is None


def test_queue() -> None:
    receiver = Direct.__new__(Direct)
    receiver.future = {}
    receiver.socket, sender = socket.socketpair(type=socket.SOCK_DGRAM)
    with receiver.socket, sender:
        receiver.socket.setblocking(False)
        sender.send(record(10))
        sender.send(record(12))
        assert receiver.match(11) is None
        hit = receiver.match(12)
        assert hit and hit["native"]["header_ns"] == 12 and hit["s_m"] == 0.224
        assert receiver.match(12) is None
        sender.send(record(13))
        sender.send(record(13))
        with pytest.raises(BufferError):
            receiver.match(13)


def grid_record(
    stamp: int, worst: float = 5.0, contrast: float = -100.0, continuous: int = 1
) -> bytes:
    fields: list[Any] = list(WIRE.unpack(record(stamp, 1)))
    fields[32:36] = [float("nan")] * 4
    fields[37:39] = [worst, contrast]
    fields[53] = continuous
    return WIRE.pack(*fields)


def test_grid_rejection() -> None:
    # An exact exposure with reversed contrast and displaced
    # corners can prove rejection even when a stripe candidate is present.
    hit: Row | None = observation(grid_record(12), 12)
    assert hit and hit["status"] == "grid" and hit["s_m"] is None
    assert hit["grid"]["aligned"] is False
    assert hit["native"]["header_ns"] == 12
    assert hit["native"]["stripes"] == 1
    assert hit["native"]["candidates"] == 1
    json.dumps(hit, allow_nan=False)
    with pytest.raises(ValueError):
        observation(grid_record(12), 11)
    for index, value in ((32, 1.0), (36, float("nan")), (39, 0.0), (42, 2)):
        fields: list[Any] = list(WIRE.unpack(grid_record(12)))
        fields[index] = value
        assert observation(WIRE.pack(*fields), 12) is None
    assert observation(grid_record(12, continuous=0), 12) is None
    assert observation(grid_record(12, worst=2.0), 12) is None
    assert observation(grid_record(12, worst=float("inf")), 12) is None
    assert observation(grid_record(12, contrast=-19), 12) is None
    assert observation(grid_record(12, contrast=-20), 12) is not None
    assert observation(grid_record(12, contrast=75), 12) is None


def test_grid_reacquisition() -> None:
    receiver: Direct = Direct.__new__(Direct)
    receiver.future = {}
    receiver.socket, sender = socket.socketpair(type=socket.SOCK_DGRAM)
    with receiver.socket, sender:
        receiver.socket.setblocking(False)
        sender.send(grid_record(10))
        sender.send(grid_record(12))
        sender.send(record(13))
        assert receiver.match(11) is None
        rejection: Row | None = receiver.match(12)
        assert rejection and rejection["status"] == "grid"
        hit: Row | None = receiver.match(13)
        assert hit and hit["status"] == "observed" and hit["s_m"] == 0.224


def test_rejected_grid_never_refreshes_progress() -> None:
    service: StationService = object.__new__(StationService)
    service.stream = Progress()
    service.receipts = []
    assert service.stream.observe(10, 11)
    for stamp, packet in [(12, grid_record(12)), (13, record(13))]:
        sample: Row | None = observation(packet, stamp)
        assert sample
        data: bytes = json.dumps(
            {
                "kind": "shared",
                "source": stamp,
                "receipt": stamp,
                "done": stamp,
                "value": native_value(sample),
                "fit": {
                    "kind": "station",
                    "ns": stamp,
                    "quality": "ok",
                    "contact": sample,
                },
            },
            allow_nan=False,
        ).encode()
        view: Row | None = service.decode(data, stamp, False)
        assert view and view["ns"] == stamp
        if stamp == 12:
            assert view["clear"] is None and view["pipeline_valid"] is False
            assert "contact" not in view and service.stream.caught_up == 11
            assert service.camera_timing["native_grid"]["header_ns"] == stamp
            assert service.camera_timing["native_grid"]["contrast"] == -100
        else:
            assert view["clear"] is False and view["pipeline_valid"] is True
            assert service.stream.caught_up == stamp
            assert "native_grid" not in service.camera_timing
