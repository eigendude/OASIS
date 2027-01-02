# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Isolated optical producer tests. No camera, ROS or drive endpoint."""

from __future__ import annotations

import errno
import socket
from pathlib import Path
from typing import Any
from unittest.mock import Mock
from unittest.mock import patch

import numpy as np
import pytest
from plane_observer import GAP_NS
from plane_observer import HEADER
from plane_observer import PIXELS
from plane_observer import Continuity
from plane_observer import Evidence
from plane_observer import PlaneObserver
from plane_observer import exposure
from plane_sender import Sender

from oasis_control.measurement.support import Row
from oasis_control.nodes.station_capture import BINNED_PROJECTION
from oasis_control.train import contact
from oasis_control.train.observations import View
from oasis_control.train.optical_wire import Origin
from oasis_control.train.optical_wire import Packet
from oasis_control.train.optical_wire import State


SENSOR: int = 10**9
STAMP: int = 2 * SENSOR
MODEL: Row = dict(frame="camera", model="test", k=[1.0], r=[1.0], d=[0.0])


def slot(i: int = 0, change: dict[int, int] | None = None) -> np.ndarray:
    raw: np.ndarray = np.zeros(HEADER.size + PIXELS, np.uint8)
    s: int = SENSOR + i * 33333333
    h: list[int] = [
        1,
        2,
        i,
        s,
        s + SENSOR,
        s + 1,
        s + 2,
        s + 3,
        7996,
        33326,
        8,
        8,
        3280,
        2460,
        640,
        480,
        2,
        640,
        3,
        0,
        307200,
        384000,
        PIXELS,
        PIXELS,
        0,
        0,
        i,
        s,
        1,
        1,
        1,
        i + 1,
    ]
    k: int
    v: int
    for k, v in (change or {}).items():
        h[k] = v
    HEADER.pack_into(raw, 0, *h)
    return raw


def stream() -> Continuity:
    return Continuity(2, 1, MODEL)


@pytest.mark.parametrize(
    ("k", "v"),
    [
        (0, 0),
        (1, 0),
        (2, -1),
        (3, 0),
        (4, 0),
        (5, 0),
        (6, 0),
        (7, 0),
        (8, 0),
        (9, 2),
        (10, 0),
        (14, 320),
        (16, 1),
        (17, 641),
        (18, 2),
        (20, 0),
        (21, 0),
        (22, 1),
        (23, 1),
        (24, -1),
        (27, 1),
        (28, 0),
        (31, 0),
    ],
)
def test_layout(k: int, v: int) -> None:
    with pytest.raises(ValueError):
        exposure(slot(change={k: v}))
    with pytest.raises(ValueError):
        exposure(slot()[:-1])


@pytest.mark.parametrize(
    "bad",
    [
        {1: 3},
        {2: 2},
        {24: 1},
        {25: 1},
        {26: 2},
        {28: 2},
        {31: 4},
        {9: 66652},
        {4: STAMP},
    ],
)
def test_loss_is_terminal(bad: dict[int, int]) -> None:
    source: Continuity = stream()
    source.check(exposure(slot()), STAMP + 10, SENSOR + 10)
    with pytest.raises(ValueError):
        source.check(exposure(slot(1, bad)), STAMP + 40000000, SENSOR + 40000000)
    with pytest.raises(ValueError):
        source.check(exposure(slot(1)), STAMP + 40000000, SENSOR + 40000000)


def info() -> Row:
    return dict(
        MODEL,
        header=dict(stamp=dict(sec=2, nanosec=0), frame_id="camera"),
        roi=dict(x_offset=0, y_offset=0, width=0, height=0),
        distortion_model="test",
        width=640,
        height=480,
        binning_x=0,
        binning_y=0,
        p=BINNED_PROJECTION,
    )


def test_pair_identity() -> None:
    c: Continuity = stream()
    assert c.paired(info(), STAMP)
    assert not c.paired(info(), STAMP + 1)
    for key in ("k", "d", "p", "r"):
        assert not c.paired(dict(info(), **{key: [-1]}), STAMP)
    assert not c.paired(dict(info(), binning_y=2), STAMP)
    assert not c.paired(dict(info(), width=639), STAMP)


@pytest.mark.parametrize(
    ("status", "count", "proof", "expected"),
    [
        ("grid", 0, {}, None),
        ("missing", 0, {}, None),
        ("missing", 1, dict(valid=True, occupied=False), None),
        ("missing", 1, dict(valid=True, occupied=True), False),
        ("ambiguous", 2, dict(valid=True, occupied=True), False),
        ("missing", 0, dict(valid=True, occupied=True), False),
        ("missing", 0, dict(valid=True, occupied=False), True),
        ("observed", 1, dict(valid=True, occupied=False), None),
    ],
)
def test_clear_requires_visible_print(
    status: str, count: int, proof: Row, expected: bool | None
) -> None:
    optics: Any = Mock()
    optics.registered = True
    optics.camera.observe.return_value = View(None, True)
    r: tuple[int, ...] = (0,) * 9 + (count, 0)
    panel: Row = dict(status=status, s_m=None, candidates=[{}] * count)
    v: View = PlaneObserver.resolve(optics, exposure(slot()), r, panel, proof)
    assert v.clear is expected and v.rear is None and v.exit_px is None
    assert optics.camera.observe.called is (expected is True)


def make_sender(tx: socket.socket, status: str = "missing") -> Sender:
    optics: Any = Mock()
    optics.inspect.return_value = Evidence(
        exposure(slot()),
        View(None, True if status == "missing" else None),
        dict(status=status, s_m=None),
        {},
    )
    origin: Origin = Origin(
        b"a" * 16,
        b"b" * 32,
        bytes.fromhex(contact.SPEC["intrinsics"]),
        bytes.fromhex(contact.DIGEST),
    )
    return Sender(
        optics,
        stream(),
        tx,
        origin,
        mono=lambda: SENSOR + 100,
        wall=lambda: STAMP + 100,
    )


@pytest.mark.parametrize(
    ("status", "state"),
    [
        ("missing", State.PROVISIONAL),
        ("ambiguous", State.AMBIGUOUS),
        ("grid", State.REJECTED),
        ("conflict", State.CONFLICT),
    ],
)
def test_no_positive_promotion(status: str, state: State) -> None:
    rx: socket.socket
    tx: socket.socket
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
        sender: Sender = make_sender(tx, status)
        sender.offer(slot(), info())
        p: Packet = Packet.decode(rx.recv(65536, socket.MSG_DONTWAIT))
        assert p.state == state and p.evidence["clear"] is None
        assert p.evidence["fit"]["quality"] == "missing"
        assert p.stamp.sensor_ns == SENSOR and p.stamp.header_ns == STAMP
        assert p.evidence["detail"]["camera_info_paired"]
        assert sender.source.retired is (state == State.CONFLICT)


@pytest.mark.parametrize(
    "fault", ["stale", "clock", "info", "expiry", "lost", "changed", "busy"]
)
def test_withdraw(fault: str) -> None:
    rx: socket.socket
    tx: socket.socket
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        sender: Sender = make_sender(tx)
        raw: np.ndarray = slot()
        meta: Row = info()
        if fault == "stale":
            sender.wall = lambda: STAMP + GAP_NS
        if fault == "clock":
            sender.mono = lambda: SENSOR
        if fault == "info":
            meta["k"] = []
        if fault == "expiry":
            sender.mono = Mock(
                side_effect=(SENSOR + 4, SENSOR + GAP_NS, SENSOR + GAP_NS)
            )
        if fault == "lost":
            rx.close()
        if fault == "changed":
            raw = slot(
                1,
                {
                    3: SENSOR,
                    4: STAMP,
                    5: SENSOR + 1,
                    6: SENSOR + 2,
                    7: SENSOR + 3,
                    27: SENSOR,
                },
            )
        if fault == "busy":
            tx.setblocking(False)
            with pytest.raises(OSError) as error:
                for _ in range(10000):
                    tx.send(bytes(512))
            assert error.value.errno in (errno.ENOBUFS, errno.EAGAIN, errno.EWOULDBLOCK)
        with pytest.raises((ValueError, OSError)):
            sender.offer(raw, meta)
        assert sender.source.retired and tx.fileno() == -1
        assert sender.offered == sender.lost == 1
        with pytest.raises(ValueError):
            sender.offer(slot())


@pytest.mark.parametrize("failure", [False, True])
def test_borrowed_slot(failure: bool) -> None:
    rx: socket.socket
    tx: socket.socket
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx:
        tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
        s: Sender = make_sender(tx)
        image: np.ndarray = slot()

        def invoke(
            fd: int, peer: int, generation: int, end: int, gap: int, visit: Any
        ) -> int:
            assert fd == 34 and peer == tx.fileno()
            assert generation == 2 and end == SENSOR + 1000 and gap == GAP_NS
            if failure:
                image[0] = 0
            assert visit(image.ctypes.data) == int(not failure)
            return 6

        with patch("plane_sender.ctypes.CDLL") as library:
            library.return_value.station_visit.side_effect = invoke
            with pytest.raises(
                RuntimeError, match="callback failed" if failure else "withdrawn"
            ):
                s.consume(Path("unused"), 34, SENSOR + 1000)
        assert s.source.retired and s.out.fileno() == -1
        assert s.lost == int(failure)
        if not failure:
            assert (
                Packet.decode(rx.recv(65536, socket.MSG_DONTWAIT)).state
                == State.PROVISIONAL
            )


@pytest.mark.parametrize("change", [{1: 7}, {8: 8000}, {9: 66652}])
def test_held_mode(change: dict[int, int]) -> None:
    optics: Any = Mock(registered=True)
    with patch.dict(contact.SPEC, stream_generation=2):
        with pytest.raises(ValueError, match="generation or camera mode"):
            PlaneObserver.inspect(optics, slot(change=change))
    optics.interrupt.assert_called_once()


def test_track_offset(tmp_path: Path) -> None:
    (tmp_path / "intrinsics.json").write_bytes(b"")
    with patch.dict(contact.SPEC, print_in_T0_mm=[], track_y_mm=-12345), patch.object(
        contact, "paired", return_value=True
    ):
        with pytest.raises(ValueError, match="track offset"):
            PlaneObserver(Path("unused"), tmp_path)


@pytest.mark.parametrize(
    ("u", "held"), [(0.0, True), (0.25, True), (0.5, False), (4.0, False)]
)
def test_endpoint_sample_cell(u: float, held: bool) -> None:
    optics: Any = Mock()
    optics.panel.offset = 0.0
    optics.panel.intersection = lambda x, y: (100.0 + x, y)
    candidate: Row = dict(striped=True, valid=True, u_px=u, v_px=2.0)
    raw: float = (100.0 + u) * 0.001
    p: Row = dict(status="observed", s_m=raw, candidates=[candidate])
    detail: Row = {}
    with patch.object(contact, "SPAN", (0.100, 0.250)):
        PlaneObserver.check_endpoint(optics, p, detail)
    assert len(detail["sample_cell_m"]) == 4 and p["candidates"] == [candidate]
    assert (p["status"] == "ambiguous") is held
    if held:
        assert p["s_m"] is None and detail["endpoint_candidate_m"] == raw
    else:
        assert p["s_m"] == raw and "endpoint_candidate_m" not in detail
