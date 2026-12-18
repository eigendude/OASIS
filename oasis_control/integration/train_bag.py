################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise actual ROS serialization and rosbag2 offline in the OASIS overlay."""

from __future__ import annotations

from pathlib import Path
from typing import Any
from typing import cast
from unittest.mock import Mock

from rclpy.node import Node
from rclpy.serialization import serialize_message
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.utilities import get_message

from oasis_control.nodes.train_observer_node import subscribe
from oasis_control.ros.train_bag import TrainBag
from oasis_control.ros.train_bag import read_bag
from oasis_control.ros.train_topics import capture_topics
from oasis_control.train import topics
from oasis_control.train.record import Record


def test_observer_only_subscribes_and_writes_native_samples(tmp_path: Path) -> None:
    # A strict fake has no publishers, clients or input capture methods
    node: Mock = Mock(spec_set=["create_subscription"])
    path: Path = tmp_path / "telemetry"
    bag: TrainBag = TrainBag(path)
    stamp: int = 1_797_114_167_662_074_925
    info: MessageInfo = cast(
        MessageInfo,
        {
            "source_timestamp": stamp,
            "received_timestamp": stamp + 123,
            "publication_sequence_number": 99,
            "publisher_gid": {"data": bytes.fromhex("00ff")},
        },
    )
    try:
        subscribe(cast(Node, node), bag)
        selected: dict[str, str] = capture_topics()
        assert (
            selected.keys() - {topics.STATUS, topics.TRACTION_EVENT}
            == topics.TOPICS.keys()
        )
        assert len(node.create_subscription.call_args_list) == len(selected)
        for call in node.create_subscription.call_args_list:
            cls, topic, callback, qos = call.args
            assert call.kwargs["raw"]
            assert cls is get_message(selected[topic])
            sample: Any = cls()
            if topic == topics.TRACTION:
                sample.input_stamp_ns = stamp - 50
                sample.requested_command = -0.5
                sample.reverse = True
            if topic == topics.STATUS:
                sample.owner = "autonomous"
                sample.requested_voltage = -2.5
                sample.ramped_voltage = -0.25
            callback(serialize_message(sample), info)
        # Simulate losing power after a raw write but before its receipt
        bag.writer.write(
            topics.ESTOP,
            serialize_message(get_message(topics.TOPICS[topics.ESTOP])(data=True)),
            stamp + 1,
        )
    finally:
        bag.close()

    records: list[Record] = list(read_bag(path))
    assert [record.topic for record in records[:-1]] == list(selected)
    assert all(
        record.source_ns == stamp
        and record.dds_received_ns == stamp + 123
        and record.sequence == 99
        and record.publisher == "00ff"
        for record in records[:-1]
    )
    state: Record = next(
        record for record in records if record.topic == topics.TRACTION
    )
    assert state.message["input_stamp_ns"] == stamp - 50
    assert state.message["requested_command"] == -0.5
    assert state.message["reverse"]
    if topics.STATUS in selected:
        status: Record = next(r for r in records if r.topic == topics.STATUS)
        assert status.message["owner"] == "autonomous"
        assert status.message["requested_voltage"] == -2.5
        assert status.message["ramped_voltage"] == -0.25
    assert records[-1].source_ns is None
    assert records[-1].message == {"data": True}


def test_staged_cdr_survives_interrupted_conversion(tmp_path: Path) -> None:
    from unittest.mock import patch

    from oasis_control.nodes.clear_recording import _write
    from oasis_control.nodes.clear_recording import materialize

    queue: Mock = Mock()
    ready: Mock = Mock()
    raw: bytes = serialize_message(get_message(topics.TOPICS[topics.ESTOP])(data=True))
    info: dict[str, Any] = {
        "source_timestamp": 8,
        "received_timestamp": 9,
        "publisher_gid": {"data": b"\x00\xff"},
        "publication_sequence_number": 42,
    }
    queue.get.side_effect = [
        [(topics.ESTOP, raw, info, 10)],
        [(topics.ESTOP, raw, {}, 11)],
        None,
    ]
    import pytest

    with patch("os.nice"), patch("signal.signal"), patch(
        "oasis_control.nodes.clear_recording.materialize", side_effect=OSError
    ), pytest.raises(OSError):
        _write(tmp_path, queue, ready, False)
    ready.set.assert_called_once()
    spool: Path = tmp_path / "capture.sqlite3"
    dest: Path = tmp_path / "recovered"
    materialize(spool, dest, False)
    assert spool.is_file()
    assert list(read_bag(dest)) == [
        Record(topics.ESTOP, 10, {"data": True}, 8, 9, "00ff", 42),
        Record(topics.ESTOP, 11, {"data": True}),
    ]


def test_deferred_capture_preserves_cdr(tmp_path: Path) -> None:
    from unittest.mock import patch

    from oasis_control.nodes.clear_recording import _write
    from oasis_control.nodes.clear_recording import materialize

    queue: Mock = Mock()
    ready: Mock = Mock()
    raw: bytes = serialize_message(get_message(topics.TOPICS[topics.ESTOP])(data=True))
    queue.get.side_effect = [[(topics.ESTOP, raw, {}, 12)], None]
    with patch("os.nice"), patch("signal.signal"), patch(
        "oasis_control.nodes.clear_recording.materialize"
    ) as conversion:
        _write(tmp_path, queue, ready, True, defer=True)
    conversion.assert_not_called()
    dest: Path = tmp_path / "telemetry"
    assert not dest.exists()
    spool: Path = tmp_path / "capture.sqlite3"
    materialize(spool, dest, True)
    assert spool.exists()
    assert list(read_bag(dest)) == [Record(topics.ESTOP, 12, {"data": True})]
