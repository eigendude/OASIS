# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""A socket notification may advance intake, never select or issue a command."""

from __future__ import annotations

import json
import os
import socket
import struct
from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock

import pytest

from oasis_control.measurement.support import Row
from oasis_control.nodes import conductor_manager_telemetrix_node as conductor
from oasis_control.nodes.station_service import StationService
from oasis_control.nodes.station_service import authorized
from oasis_control.nodes.station_service import select_command
from oasis_control.train.readiness import WithdrawalWake
from oasis_control.train.scheduling import Cadence

NOW: int = 1_012_000_000
NORMAL: int = 1_025_000_000
DUE: int = 1_050_000_000
CUT: Row = {"action": "renew", "session": 7, "index": 2, "requested": 0, "sent": 1.011}


def owner(monkeypatch: pytest.MonkeyPatch) -> Any:
    monkeypatch.setattr(socket, "SCM_CREDENTIALS", 2, raising=False)
    service: Any = StationService.__new__(StationService)
    service.last_tick = 1.0
    service.worker = SimpleNamespace(pid=10)
    service.experiment = SimpleNamespace(
        trace=True,
        transition=None,
        handoff=False,
        resident=True,
        ordinary=True,
        session=7,
        stopped=0,
        active=SimpleNamespace(
            index=1, plan={"request": {"route": [0, 61, 0]}, "commands": [{}, {}, {}]}
        ),
    )
    service.commands = MagicMock(spec=socket.socket)
    service.readiness = SimpleNamespace(pending=(1, 2))
    service.withdrawal_wake = WithdrawalWake()
    packet(service, CUT)
    return service


def packet(service: Any, body: Row, pid: int = 10, flags: int = 0) -> None:
    service.commands.recvmsg.return_value = (
        json.dumps(body).encode(),
        [(socket.SOL_SOCKET, 2, struct.pack("3i", pid, 0, 0))],
        flags,
        None,
    )


@pytest.mark.parametrize(
    "change",
    [
        {"requested": 61},
        {"requested": 61, "withdraw": "conflict"},
        {"failure_kind": "ambiguous"},
        {"withdraw": "mixed"},
        {"withdraw": "mixed", "index": -1},
        {"withdraw": "mixed", "index": 3},
        {"requested": False},
        {"requested": 0.0},
        {"session": 9},
        {"session": 7.0},
        {"index": 0},
        {"index": 1},
        {"index": True},
        {"action": "status"},
        {"action": "run"},
        {"action": "stop"},
        {"sent": 0.9},
        {"sent": 1.02},
        {"sent": None},
        {"sent": float("nan")},
        {"sent": True},
        {"index": 1, "withdraw": ""},
        {"index": 1, "withdraw": True},
    ],
)
def test_normal_turn(monkeypatch: pytest.MonkeyPatch, change: Row) -> None:
    s: Any = owner(monkeypatch)
    packet(s, dict(CUT, **change))
    for i in range(3):
        assert s.next_input(NOW + i, DUE, (1, 2)) == NORMAL
    s.commands.recvmsg.assert_called_once()
    assert s.next_input(NORMAL, DUE, (1, 2)) == NORMAL


def test_peek_cannot_consume_or_reorder(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = owner(monkeypatch)
    a, b = socket.socketpair(type=socket.SOCK_DGRAM)
    with a, b:
        a.setblocking(False)
        stop: Row = {"action": "stop", "session": 7, "failed": True}
        for msg in (CUT, stop):
            b.send(json.dumps(msg).encode())

        def peek(size: int, space: int, flags: int) -> Any:
            # Mac has no SO_PASSCRED. Supply the separate Linux credential
            # while exercising the real datagram queue and flags.
            assert flags & socket.MSG_PEEK and flags & socket.MSG_DONTWAIT
            return (
                a.recv(size, flags & ~getattr(socket, "MSG_CMSG_CLOEXEC", 0)),
                [(socket.SOL_SOCKET, 2, struct.pack("3i", 10, 0, 0))],
                0,
                None,
            )

        s.commands.recvmsg.side_effect = peek
        assert s.next_input(NOW, DUE, (1, 2)) == NOW
        assert s.readiness.pending == (1, 2)
        queue: list[Row] = [json.loads(a.recv(16384)) for _ in range(2)]
        assert queue == [CUT, stop]
        assert authorized(queue[0], True, 10, 10)
        assert not authorized(queue[0], True, 10, 11)
        assert select_command(queue, True, 7) == stop
        with pytest.raises(BlockingIOError):
            a.recv(1)


def test_refusals(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = owner(monkeypatch)
    invalid: list[dict[str, int]] = [
        {"pid": 11},
        {"flags": socket.MSG_TRUNC},
        {"flags": socket.MSG_CTRUNC},
    ]
    for i, kwargs in enumerate(invalid):
        packet(s, CUT, **kwargs)
        assert s.next_input(NOW, DUE, (2, i)) == NORMAL
    packet(s, CUT)
    data, ctrl, flags, addr = s.commands.recvmsg.return_value
    for i, pkt in enumerate(
        [
            (data, [], 0, None),
            (b"{", ctrl, flags, addr),
            (data, [(socket.SOL_SOCKET, 2, b"")], 0, None),
            (b"[]", ctrl, flags, addr),
        ]
    ):
        s.commands.recvmsg.return_value = pkt
        assert s.next_input(NOW, DUE, (3, i)) == NORMAL
    s.commands.recvmsg.side_effect = BlockingIOError()
    assert s.next_input(NOW, DUE, (4, 1)) == NORMAL
    monkeypatch.delattr(socket, "SCM_CREDENTIALS")
    assert s.next_input(NOW, DUE, (4, 2)) == NORMAL


def test_reject_descriptor_and_close_peek_copy(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = owner(monkeypatch)
    with open(os.devnull, "rb") as stream:
        fd: int = os.dup(stream.fileno())
        s.commands.recvmsg.return_value = (
            b"",
            [(socket.SOL_SOCKET, socket.SCM_RIGHTS, struct.pack("i", fd))],
            socket.MSG_CTRUNC,
            None,
        )
        assert s.next_input(NOW, DUE, (1, 2)) == NORMAL
        with pytest.raises(OSError):
            os.fstat(fd)


def test_bounded_extra(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = owner(monkeypatch)
    body: Row = dict(CUT, index=1, withdraw="Late approach")
    del body["requested"]
    packet(s, body)
    assert s.next_input(NOW, DUE, (1, 2)) == NOW
    s.last_tick = NOW / 1e9
    s.experiment.stopped = 1
    # Even a new notice cannot spend the same opportunity twice.
    assert s.next_input(NOW + 26_000_000, DUE, (3, 4)) == DUE
    s.last_tick = DUE / 1e9
    assert s.next_input(DUE + 1, DUE + 50_000_000, (5, 6)) == DUE + 25_000_000
    s.commands.recvmsg.assert_called_once()


def test_ineligible(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = owner(monkeypatch)
    for key, val in {
        "resident": False,
        "transition": True,
        "handoff": True,
        "ordinary": False,
        "active": None,
        "stopped": 1,
        "trace": None,
    }.items():
        with monkeypatch.context() as m:
            m.setattr(s.experiment, key, val)
            assert s.next_input(NOW, DUE, (1, 2)) == NORMAL
    s.experiment.active.index = 0
    assert s.next_input(NOW, DUE, (1, 2)) == NORMAL
    s.experiment.active.index = 1
    assert s.next_input(NOW, NORMAL, (1, 2)) == NORMAL
    assert s.next_input(NORMAL + 1, DUE, (1, 2)) == NORMAL + 1
    s.withdrawal_wake = None
    assert s.next_input(NOW, DUE, (1, 2)) == NORMAL
    s.commands.recvmsg.assert_not_called()


def test_executor_keeps_stop_first_and_periodic_deadlines(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    s: Any = owner(monkeypatch)
    node: Any = MagicMock()
    node._service = s
    node._cadence = Cadence(0.05)
    node._cadence.due_ns = DUE
    node._publication = Cadence(0.1)
    node._publication.due_ns = NOW
    node._due_input.side_effect = lambda: conductor.ConductorManagerNode._due_input(
        node
    )
    node._update_input_state.side_effect = (
        lambda: conductor.ConductorManagerNode._update_input_state(node)
    )
    node._station_input.magnitude = 1
    s.tick = node.owner
    clock: Any = MagicMock()
    clock.monotonic_ns.return_value = NOW
    monkeypatch.setattr(conductor, "time", clock)
    wait = conductor.ConductorManagerNode.before_wait
    assert wait(node) == (DUE - NOW) / 1e9
    assert [c[0] for c in node.mock_calls] == [
        "_due_input",
        "_station_input.poll_inputs",
        "_update_input_state",
        "_station_input.check_command_timeout",
        "owner",
        "_publish_state",
        "_station_manager.forward_scans",
    ]
    assert node._cadence.due_ns == DUE
    assert node._publication.due_ns == NOW + 100_000_000
    s.readiness.pending = (4, 5)
    clock.monotonic_ns.return_value = NOW + 26_000_000
    wait(node)
    assert node.owner.call_count == 1
    s.readiness.pending = None
    clock.monotonic_ns.return_value = DUE
    wait(node)
    assert node.owner.call_count == 2
    assert node._cadence.due_ns == DUE + 50_000_000


@pytest.mark.skipif(
    not hasattr(socket, "SO_PASSCRED"), reason="Linux kernel credentials"
)
def test_real_credential() -> None:
    a, b = socket.socketpair(type=socket.SOCK_DGRAM)
    with a, b:
        a.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_PASSCRED"), 1)
        a.setblocking(False)
        b.send(json.dumps(CUT).encode())
        wake = WithdrawalWake()
        assert (
            wake.next_turn(NOW, NORMAL, DUE, (1, 2), a, os.getpid() + 1, 7, 2) == NORMAL
        )
        assert wake.next_turn(NOW, NORMAL, DUE, (3, 4), a, os.getpid(), 7, 2) == NOW
        assert json.loads(a.recv(16384)) == CUT


def released(monkeypatch: pytest.MonkeyPatch) -> Any:
    s: Any = owner(monkeypatch)
    assert s.next_input(NOW, DUE, (1, 2)) == NOW
    s.last_tick = NOW / 1e9
    s.experiment.stopped = 1
    s.experiment.active = None
    s.experiment.result = {"phase": "withdrawal"}
    s.station = SimpleNamespace(leased=False, manual_owner="")
    s.manager = SimpleNamespace(motor_duty_cycle=0)
    packet(s, {"action": "status", "session": 7, "sent": 1.02})
    return s


def test_one_unleased_verification(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = released(monkeypatch)
    notice: tuple[int, int] = (3, 4)
    assert s.next_input(NOW + 10_000_000, DUE, notice) == NOW + 25_000_000
    assert s.commands.recvmsg.call_count == 1
    assert s.next_input(NOW + 25_000_000, DUE, notice) == NOW + 25_000_000
    assert s.commands.recvmsg.call_count == 2
    assert s.next_input(NOW + 26_000_000, DUE, (5, 6)) == DUE
    assert s.commands.recvmsg.call_count == 2


def test_no_follow_up_on_another_owner(monkeypatch: pytest.MonkeyPatch) -> None:
    s: Any = released(monkeypatch)
    for obj, key, value in [
        (s.station, "leased", True),
        (s.station, "manual_owner", "pad"),
        (s.manager, "motor_duty_cycle", 0.1),
        (s.experiment, "handoff", True),
        (s.experiment, "active", object()),
        (s.experiment, "result", {"phase": "idle"}),
        (s.experiment, "session", 8),
        (s.worker, "pid", 11),
    ]:
        with monkeypatch.context() as m:
            m.setattr(obj, key, value)
            assert s.next_input(NOW + 25_000_000, DUE, (3, 4)) == DUE
    assert s.commands.recvmsg.call_count == 1


@pytest.mark.parametrize(
    "change",
    [
        {"action": "renew"},
        {"action": "run"},
        {"session": 9},
        {"requested": 1},
        {"sent": 0.5},
        {"sample_batches": True},
    ],
)
def test_release_status_only(monkeypatch: pytest.MonkeyPatch, change: Row) -> None:
    s: Any = released(monkeypatch)
    packet(s, {"action": "status", "session": 7, "sent": 1.02, **change})
    assert s.next_input(NOW + 25_000_000, DUE, (3, 4)) == DUE
    packet(s, {"action": "status", "session": 7, "sent": 1.02})
    assert s.next_input(NOW + 26_000_000, DUE, (5, 6)) == DUE
