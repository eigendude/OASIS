# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""The owner may take camera datagrams early without taking another control turn."""

from __future__ import annotations

import json
import socket
import threading
import time
from collections.abc import Iterator
from queue import Queue
from typing import Any
from unittest.mock import Mock

import pytest

from oasis_control.nodes.station_frame import FramePreview
from oasis_control.nodes.station_frame import Inbox
from oasis_control.nodes.station_service import StationService
from oasis_control.train.vision import Progress


@pytest.fixture
def owner() -> Iterator[Any]:
    s: Any = StationService.__new__(StationService)
    rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
    cmd, send = socket.socketpair(type=socket.SOCK_DGRAM)
    with rx, tx, cmd, send:
        rx.setblocking(False)
        s.camera = rx
        s.commands = cmd
        s.inbox = Inbox()
        s.receipts = []
        s.stream = Progress()
        s.info = Progress()
        s.view = {}
        s.station = Mock(estop=True, leased=False, manual_owner="")
        s.experiment = Mock(trace=None)
        s.manager = Mock(motor_duty_cycle=0)
        s.observer = Mock()
        s.observer.is_alive.return_value = True
        yield s, tx, send


def frame(ns: int, seq: int, *, clear: bool | None = True) -> bytes:
    return json.dumps(
        {
            "kind": "shared",
            "source": ns,
            "receipt": ns + 1,
            "done": ns + 2,
            "sequence": seq,
            "callback": seq + 3,
            "gid": "a",
            "value": [None, clear, None],
            "fit": {"kind": "station", "ns": ns, "quality": "missing"},
        }
    ).encode()


def test_coalesced_task_and_journal(owner: Any) -> None:
    s, tx, _ = owner
    tasks: Queue[Any] = Queue()

    def enqueue(task: Any) -> None:
        assert threading.current_thread() is not threading.main_thread()
        tasks.put(task)

    s.manager._node.executor.create_task.side_effect = enqueue
    f = FramePreview(s)
    try:
        stamp = time.time_ns() - 20_000_000
        for i in range(8):
            f.arm_idle()
        tx.send(json.dumps({"kind": "info", "source": stamp, "value": [True]}).encode())
        tx.send(frame(stamp, 7))
        task = tasks.get(timeout=1)
        assert not s.view and tasks.empty()
        task()
        assert s.info.source == stamp
        assert s.camera_tasks == s.camera_events == 1
        assert s.view["ns"] == stamp and s.view["pipeline_valid"]
        assert not s.receipts
        received = s.camera_timing["owner_rx_ns"]
        assert s.views() == [s.view]
        assert len(s.receipts) == 1 and s.receipts[0]["owner_rx_ns"] == received
        assert s.receipts[0]["late"] is False
        journal = s.receipts
        assert s.views() == [] and len(journal) == 1
        s.experiment.tick.assert_not_called()
        s.manager.measurements.assert_not_called()
    finally:
        f.notify.close()
    assert not f.notify.thread.is_alive()


@pytest.mark.parametrize(
    "block",
    [
        "command",
        "drive",
        "manual",
        "lease",
        "power",
        "unlatched",
        "disabled",
        "preview",
    ],
)
def test_busy_preserves_camera_and_commands(owner: Any, block: str) -> None:
    s, tx, send = owner
    f: Any = FramePreview.__new__(FramePreview)
    f.notify = Mock()
    f.service = s
    f.pending = None
    f.arm_idle()
    assert f.armed
    if block == "command":
        send.send(b"stop")
    elif block == "drive":
        s.experiment.trace = object()
    elif block == "manual":
        s.station.manual_owner = "pad"
    elif block == "lease":
        s.station.leased = True
    elif block == "power":
        s.manager.motor_duty_cycle = 1
    elif block == "unlatched":
        s.station.estop = False
    elif block == "preview":
        f.pending = Mock(audit={"mode": "poll"})
    else:
        s.inbox = None
    tx.send(frame(time.time_ns() - 1000, 1))
    f.wake()
    assert not s.view and not f.armed
    if block == "command":
        assert s.commands.recv(4) == b"stop"
    assert s.views()[0]["sequence"] == 1


def test_one_budget_for_early_and_timer(owner: Any) -> None:
    s, tx, _ = owner
    now = time.time_ns() - 10000
    for i in range(16):
        tx.send(frame(now + i, i))
        if i < 10:
            s.receive_early()
    tx.send(frame(now + 16, 16))
    assert [r["sequence"] for r in s.views()] == list(range(16))
    assert [r["sequence"] for r in s.receipts] == list(range(16))
    assert s.views()[0]["sequence"] == 16


def test_fault_replay_withdrawal_and_late_recording(owner: Any) -> None:
    s, tx, _ = owner
    ns = time.time_ns() - 2000
    tx.send(frame(ns, 1))
    s.receive_early()
    credit = s.stream.caught_up
    assert credit
    tx.send(frame(ns, 1))
    s.receive_early()
    assert not s.view["pipeline_valid"] and s.stream.caught_up == credit
    tx.send(b"broken")
    s.receive_early()
    assert not s.idle_intake() and not s.stream.caught_up
    tx.send(frame(ns + 1, 2, clear=None))
    batch = s.views()
    assert [r["pipeline_valid"] for r in batch] == [True, False, False]
    assert batch[-1]["kind"] == "camera_fault"
    assert not s.views(late=True)[0]["pipeline_valid"]
    assert [r["late"] for r in s.receipts] == [False, False, True]
    assert not s.stream.caught_up
    assert s.views() == []


def test_early_bad_info_resets_progress(owner: Any) -> None:
    s, tx, _ = owner
    stamp = time.time_ns() - 1000
    for value in (True, False):
        tx.send(
            json.dumps({"kind": "info", "source": stamp, "value": [value]}).encode()
        )
        s.receive_early()
        assert bool(s.info.caught_up) == value
    assert s.views() == [{"kind": "camera_fault", "ns": stamp, "pipeline_valid": False}]
