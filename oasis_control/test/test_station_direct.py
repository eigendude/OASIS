# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Exact exposure identity on the private Station observer channel."""
import socket

import pytest

from oasis_control.nodes.station_direct import WIRE
from oasis_control.nodes.station_direct import Direct
from oasis_control.nodes.station_direct import observation
from oasis_control.train import contact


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
