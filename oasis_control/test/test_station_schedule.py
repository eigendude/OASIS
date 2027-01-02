# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Scheduling must preserve live identities and report actual observations."""

from __future__ import annotations

import json
from typing import Any
from unittest.mock import MagicMock

import pytest

from oasis_control.measurement.support import Row
from oasis_control.ros import publishers
from oasis_control.train.scheduling import Schedule
from oasis_control.train.scheduling import place


def test_affinity() -> None:
    allowed: set[int] = {2, 5, 9}
    assert place(5, allowed, observer=False) == {5}
    assert place(5, allowed, observer=True) == {2, 9}
    with pytest.raises(ValueError):
        place(1, allowed, observer=True)
    with pytest.raises(ValueError):
        place(5, {5}, observer=False)


def test_history() -> None:
    ring: Schedule = Schedule()
    tick: tuple[int, ...] = (10**15, 10**13, 500000, 1000000)
    row: Row = dict.fromkeys(
        (
            "source",
            "publish",
            "receipt",
            "entry",
            "decoded_ns",
            "pixels_ns",
            "detected_ns",
            "done",
            "owner_rx_ns",
            "owner",
            "cpu_ns",
        ),
        10**18,
    )
    row.update(sequence=9876543, callback=1234567, detected_ns=None)
    for i in range(120):
        ring.frame(row, False, False)
        ring.cycle(10**18, tick, tick, tick, tick, 10**18)
    a: Row = ring.snapshot()
    assert len(a["frames"]) == 72 and a["frames"][0][0] == 49
    assert a["frames"][-1][9] is None and a["frames"][-1][-2:] == (0, 0)
    assert len(a["cycles"]) == 48 and a["cycles"][0][0] == 73
    assert len(json.dumps(a)) < 32768


def test_replacement(monkeypatch: pytest.MonkeyPatch) -> None:
    node: Any = MagicMock()
    monkeypatch.setattr(publishers, "Node", type(node))
    node.resolve_topic_name.return_value = "/new"
    native: Any = MagicMock()
    query: Any = native.rclpy_get_publishers_info_by_topic
    first: Row = {"node_name": "k", "node_namespace": "/", "endpoint_gid": [1]}
    second: Row = dict(first, endpoint_gid=[2])
    query.side_effect = [[first], [first, second], [second], []]
    monkeypatch.setattr(publishers, "_native", native)
    for expected in ([1], [1, 2], [2], []):
        assert publishers.identities(node, "/old") == [
            ("k", "/", bytes([i])) for i in expected
        ]
        query.assert_called_with(node.handle, "/new", False)
    assert query.call_count == 4


def test_native_publishers() -> None:
    rclpy: Any = pytest.importorskip("rclpy")
    pytest.importorskip("rclpy.experimental.events_executor")
    msg: Any = pytest.importorskip("rcl_interfaces.msg")
    with rclpy.init():
        node: Any = rclpy.create_node(
            "identity_probe",
            namespace="/isolated",
            cli_args=["--ros-args", "-r", "old:=new"],
        )
        try:
            node.create_publisher(msg.ParameterEvent, "old", 1)
            expected: list[tuple[str, str, bytes]] = [
                (p.node_name, p.node_namespace, bytes(p.endpoint_gid))
                for p in node.get_publishers_info_by_topic("old")
            ]
            assert len(expected) == 1
            assert publishers.identities(node, "old") == expected
            assert publishers.identities(node, "new") == expected
            assert publishers.identities(node, "absent") == []
        finally:
            node.destroy_node()


def test_cadence_and_overrun() -> None:
    from oasis_control.train.scheduling import Cadence

    cadence: Cadence = Cadence(0.05)
    clock: Any = MagicMock(
        side_effect=[
            1,
            49_000_001,
            50_000_001,
            53_000_001,
            145_000_001,
            312_000_001,
            313_000_001,
        ]
    )
    run: Any = MagicMock()
    assert cadence.wait(clock, run) == 0.05
    assert cadence.wait(clock, run) == 0.001
    assert not run.called
    assert cadence.wait(clock, run) == 0.047
    assert cadence.wait(clock, run) == 0.033
    assert cadence.wait(clock, run) == 0.032
    assert run.call_count == 2


def test_operator_before_owner() -> None:
    from oasis_control.input.station_input import StationInput
    from oasis_control.nodes.conductor_manager_telemetrix_node import (
        ConductorManagerNode,
    )

    node: Any = MagicMock()
    pad: Any = node._station_input
    pad.poll_inputs.side_effect = lambda: StationInput.poll_inputs(pad)
    pad._peripheral_input_sub.handle.take_message.side_effect = [
        ("B", 1),
        ("neutral", 2),
        None,
    ]
    pad._peripherals_sub.handle.take_message.side_effect = [("scan", 3), None]
    ConductorManagerNode._due_input(node)
    assert [tuple(c.args) for c in pad._read_input.call_args_list] == [
        ("B", 1),
        ("neutral", 2),
    ]
    pad._read_scan.assert_called_once_with("scan", 3)
    assert node.mock_calls[-1][0] == "_update_input_state"


def test_native_owner_deadline() -> None:
    import time

    rclpy: Any = pytest.importorskip("rclpy")
    pytest.importorskip("rclpy.experimental.events_executor")
    from oasis_control.train.scheduling import Cadence
    from oasis_drivers.ros.station import spin_station

    with rclpy.init():
        node: Any = rclpy.create_node("deadline_probe")
        timer: Cadence = Cadence(0.01)
        calls: list[int] = []
        due: list[int] = []

        def run() -> None:
            due.append(time.monotonic_ns())
            if len(due) == 4:
                raise StopIteration

        try:
            node.create_timer(0.001, lambda: calls.append(time.monotonic_ns()))
            with pytest.raises(StopIteration):
                spin_station(node, lambda: timer.wait(time.monotonic_ns, run))
            assert calls and len(due) == 4
            assert all(b - a >= 9_000_000 for a, b in zip(due, due[1:]))
        finally:
            node.destroy_node()


def test_conductor_deadline(monkeypatch: pytest.MonkeyPatch) -> None:
    import oasis_control.nodes.conductor_manager_telemetrix_node as conductor
    from oasis_control.train.scheduling import Cadence

    node: Any = MagicMock()
    node._cadence = Cadence(0.05)
    node._publication = Cadence(0.1)
    current: int = 1
    clock: Any = MagicMock()
    clock.monotonic_ns.side_effect = lambda: current
    monkeypatch.setattr(conductor, "time", clock)
    tick = conductor.ConductorManagerNode.before_wait
    assert tick(node) == 0.05
    current += 60_000_000
    assert tick(node) == 0.04
    current += 100_000_000
    assert tick(node) == 0.05
    assert [x[0] for x in node.mock_calls] == [
        "_station_manager.forward_scans",
        "_due_input",
        "_station_manager.forward_scans",
        "_due_input",
        "_publish_state",
        "_station_manager.forward_scans",
    ]


def test_early_turn() -> None:
    from oasis_control.train.readiness import opportunity

    assert opportunity(2, 1, 50000001) == 25000001
    assert opportunity(26000001, 1, 50000001) == 26000001
    assert opportunity(30000001, 26000001, 50000001) == 50000001
