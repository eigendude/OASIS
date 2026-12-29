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
