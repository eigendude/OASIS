# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""The private native path is diagnostic, independent of the command owner."""

from __future__ import annotations

import socket
import struct
import zlib
from dataclasses import replace
from test.test_station_direct import record
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.nodes.station_direct import WIRE
from oasis_control.nodes.station_direct import observation
from oasis_control.nodes.station_optical import Binding
from oasis_control.nodes.station_optical import Intake
from oasis_control.train import contact
from oasis_control.train import stripe
from oasis_control.train.optical_wire import HEADER
from oasis_control.train.optical_wire import LIMIT
from oasis_control.train.optical_wire import Origin
from oasis_control.train.optical_wire import Packet
from oasis_control.train.optical_wire import Stamp
from oasis_control.train.optical_wire import State

ORIGIN = Origin(
    b"i" * 16,
    b"b" * 32,
    bytes.fromhex(contact.SPEC["intrinsics"]),
    bytes.fromhex(contact.DIGEST),
)
PEER = (51, 36, 27)
BIND = Binding(ORIGIN, PEER, 1, contact.SPEC["survey"], (1, 1, 0), 200, 50, 5)


def example(i: int = 1) -> Packet:
    wall = 99 + i
    s = Stamp(
        1,
        i,
        i,
        i,
        wall,
        i,
        i,
        i + 1,
        wall + 1,
        1,
        1,
        1,
        0,
        i - 1,
        wall - 1 if i > 1 else 0,
    )
    r = list(WIRE.unpack(record(wall)))
    for k in (2, 3, 6, 7, 31, 45, 46):
        r[k] = i
    r[47] = i + 1
    for k in (51, 52, 54, 55, 56, 57):
        r[k] = 0
    wire = WIRE.pack(*r)
    raw = observation(wire, wall)
    assert raw is not None
    sample = contact.measurement(raw, wall, {})
    sample.update(camera_frame="camera", camera_calibration=stripe.BINNED)
    fit = {
        "kind": "station",
        "ns": wall,
        "contact": sample,
        "track_survey": BIND.survey,
    }
    data = {
        "producer_pid": PEER[0],
        "crop": [8, 8, 3280, 2460],
        "format": "I420 BT.601 full",
        "survey": BIND.survey,
        "clear": False,
        "fit": fit,
    }
    return Packet(ORIGIN, s, State.DIRECT, 0, data, wire)


def test_exact_once_and_age() -> None:
    p = example()
    raw = p.encode()
    assert HEADER.size == 256 and Packet.decode(raw) == p
    owner = Intake(BIND)
    assert owner.receive(raw, PEER, 102, 3).diagnostic_t0_m == 0.224
    assert owner.read(299, 200) and not owner.read(300, 201)
    assert owner.receive(example(2).encode(), PEER, 103, 4).issue == "age"
    owner = Intake(BIND)
    owner.receive(raw, PEER, 102, 3)
    assert owner.receive(raw, PEER, 103, 4).issue == "sequence"
    assert owner.read(103, 4) is None


@pytest.mark.parametrize(
    "edit",
    [
        "version",
        "check",
        "oversize",
        "short",
        "truncated",
        "empty",
        "duplicate",
        "infinite",
        "nested",
    ],
)
def test_framing(edit: str) -> None:
    data = example().encode()
    if edit == "short":
        data = b"x"
    elif edit == "empty":
        data = b""
    elif edit == "oversize":
        data = b"x" * (LIMIT + 1)
    elif edit == "truncated":
        data = data[:-1]
    elif edit == "check":
        data = data[:-1] + b"!"
    elif edit == "version":
        data = b"STN1" + data[4:]
    else:
        obj = {
            "duplicate": b'{"x":0,"x":1}',
            "infinite": b'{"x":1e999}',
            "nested": b"[" * 3000 + b"]" * 3000,
        }[edit]
        prefix = data[:768]
        data = (
            prefix[:8]
            + struct.pack("<II", len(prefix) + len(obj), 0)
            + prefix[16:]
            + obj
        )
        data = data[:12] + struct.pack("<I", zlib.crc32(data)) + data[16:]
    assert Intake(BIND).receive(data, PEER, 102, 3).issue in ("framing", "disconnect")


@pytest.mark.parametrize(
    "edit",
    [
        "registration",
        "shape",
        "generation",
        "ambiguous",
        "survey",
        "producer",
        "frame",
        "counter",
        "reason",
        "position",
        "claim",
        "time",
        "video",
        "unsent",
        "phase",
        "not pinned",
        "future",
    ],
)
def test_bad_identity(edit: str) -> None:
    p = example()
    e = p.evidence
    c = e["fit"]["contact"]
    if edit == "registration":
        c["registration"] = "unrelated"
    if edit == "shape":
        e["crop"] = None
    if edit == "generation":
        p = replace(p, stamp=replace(p.stamp, generation=2))
    if edit == "ambiguous":
        e[edit] = True
    if edit == "survey":
        c["survey"] = "legacy"
    if edit == "producer":
        e["producer_pid"] = False
    if edit == "frame":
        c["native"]["sequence"] = 3
    if edit == "counter":
        p = replace(p, stamp=replace(p.stamp, queue_lost=1))
    if edit == "reason":
        p = replace(p, reason=2)
    if edit == "position":
        c["s_m"] += 0.001
    if edit == "claim":
        e["fit"]["rear_m"] = c["s_m"]
    if edit == "time":
        p = replace(p, stamp=replace(p.stamp, header_ns=1))
    if edit == "video":
        e["gid"] = "fake"
    if edit == "unsent":
        p = replace(p, observer=p.observer[:-1] + b"!")
    if edit == "phase":
        e["return"] = {"ns": 0}
    if edit == "not pinned":
        p = replace(p, origin=replace(ORIGIN, instance=b"k" * 16))
    if edit == "future":
        p = replace(p, stamp=replace(p.stamp, done_mono_ns=4))
    reader = Intake(BIND)
    result = reader.receive(p.encode(), PEER, 102, 3)
    assert reader.fault and result.diagnostic_t0_m is None


@pytest.mark.parametrize("state", [k for k in State if k != State.DIRECT])
def test_withdraw(state: State) -> None:
    r = Intake(BIND)
    r.receive(example().encode(), PEER, 102, 3)
    p = example(2)
    del p.evidence["fit"]["contact"]
    p.evidence["fit"]["quality"] = "missing"
    p.evidence.update(
        clear=(
            True if state == State.CLEAR else False if state == State.OCCUPIED else None
        ),
        clear_evidence={"ns": 101},
    )
    p = replace(p, state=state, reason=int(state != State.CLEAR), observer=b"")
    assert r.receive(p.encode(), PEER, 103, 4).issue == state.name
    assert r.read(103, 4) is None
    if state == State.CLEAR:
        p.evidence["exit_px"] = 0
        r = Intake(BIND)
        r.receive(example().encode(), PEER, 102, 3)
        assert r.receive(p.encode(), PEER, 103, 4).issue == "clear conflict"


def test_bounded_intake() -> None:
    r = Intake(BIND)
    for i in range(1, 17):
        assert r.receive(example(i).encode(), PEER, i + 101, i + 2).issue == "shadow"
    rx = Mock(spec=socket.socket)
    transport = Mock(return_value=None)
    assert r.poll(rx, transport) is None
    transport.assert_not_called()
    r.begin_turn()
    assert r.poll(rx, transport) is None
    transport.assert_called_once_with(rx, *PEER)
    transport.side_effect = PermissionError()
    failed = r.poll(rx, transport)
    assert failed and failed[1].issue == "PermissionError" and not r.current
    assert (
        Intake(BIND).receive(example().encode(), (52, 36, 27), 102, 3).issue
        == "credentials"
    )


def test_gap() -> None:
    r = Intake(BIND)
    assert r.receive(example().encode(), PEER, 102, 3).issue == "shadow"
    p = example(2)
    p = replace(
        p,
        stamp=replace(
            p.stamp,
            header_ns=160,
            sensor_ns=61,
            start_mono_ns=62,
            done_mono_ns=63,
            done_wall_ns=162,
        ),
    )
    assert r.receive(p.encode(), PEER, 163, 64).issue == "gap"
    assert not r.current


def test_held_candidate_never_renews() -> None:
    p = example()
    s = p.stamp
    d = dict(p.evidence)
    held = d.pop("fit")
    detail: dict[str, Any] = {
        "camera_pid": 44,
        "stride": 640,
        "intrinsics": p.origin.calibration.hex(),
        "registration": p.origin.registration.hex(),
        "witness": {"lock": "reviewed", "occupied": True},
        "ready_ns": 1,
        "complete_ns": 1,
        "available_ns": 1,
    }
    for key in (
        "sensor_ns",
        "header_ns",
        "generation",
        "ordinal",
        "sequence",
        "exposure_us",
        "failed",
        "dropped",
    ):
        detail[key] = getattr(s, key)
    held["contact"]["native"] = {k: v for k, v in detail.items() if k != "camera_pid"}
    detail["candidate"] = {"clear": False, "fit": held}
    d.update(
        detail=detail,
        clear=None,
        fit={
            "kind": "station",
            "quality": "missing",
            "ns": s.header_ns,
            "track_survey": BIND.survey,
        },
    )
    msg = replace(p, state=State.PROVISIONAL, reason=1, evidence=d, observer=b"")
    pins = replace(BIND, camera_pid=44, stride=640, witness_lock="reviewed")
    x = Intake(pins)
    assert x.receive(msg.encode(), PEER, 102, 3).issue == "PROVISIONAL"
    assert not x.current and not x.fault
    for key in (
        "camera_pid",
        "stride",
        "sensor_ns",
        "intrinsics",
        "ordinal",
        "ready_ns",
    ):
        val = detail[key]
        detail[key] = 0
        x = Intake(pins)
        x.receive(msg.encode(), PEER, 102, 3)
        assert x.fault and not x.current
        detail[key] = val
    detail["candidate"]["clear"] = True
    assert (
        Intake(pins).receive(msg.encode(), PEER, 102, 3).issue == "held clear conflict"
    )


@pytest.mark.parametrize("error", [EOFError, OSError, ValueError, ConnectionResetError])
def test_transport_loss(error: type[Exception]) -> None:
    s = Intake(BIND)
    s.receive(example().encode(), PEER, 102, 3)
    lost = s.poll(Mock(spec=socket.socket), Mock(side_effect=error()))
    assert lost and lost[1].issue == error.__name__ and not s.current
    assert s.receive(example(2).encode(), PEER, 103, 4).issue == error.__name__


@pytest.mark.parametrize(
    "key", ["exit_px", "fit", "s_m", "departure", "return", "legacy_rear_m"]
)
def test_provisional_is_not_an_observation(key: str) -> None:
    p = example()
    fit = p.evidence["fit"]
    p.evidence.update(
        clear=None,
        fit={
            "ns": p.stamp.header_ns,
            "kind": "station",
            "quality": "missing",
            "track_survey": BIND.survey,
        },
    )
    p.evidence[key] = fit if key == "fit" else 23
    p = replace(p, state=State.PROVISIONAL, reason=1, observer=b"")
    r = Intake(BIND)
    assert r.receive(p.encode(), PEER, 102, 3).issue == "provisional leakage"
    assert not r.current


@pytest.mark.parametrize("key", list(Stamp.__annotations__))
def test_delayed_disagreement(key: str) -> None:
    a = Intake(BIND)
    p = example()
    r = a.receive(p.encode(), PEER, 102, 3)
    assert a.reconcile(r, p.stamp)
    assert a.receive(example(2).encode(), PEER, 103, 4).issue == "shadow"
    assert not a.reconcile(r, replace(p.stamp, **{key: getattr(p.stamp, key) + 1}))
    assert not a.current and not a.reconcile(r, p.stamp)
