################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Write unmodified CDR samples, including a durable receipt for each."""

from __future__ import annotations

import json
import sqlite3
import time
from collections.abc import Iterator
from contextlib import closing
from pathlib import Path
from typing import Any

import rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

from oasis_control.ros.train_topics import capture_topics
from oasis_control.train.clear import COMMAND
from oasis_control.train.falcon import FALCON
from oasis_control.train.record import Record
from oasis_control.train.record import encode
from oasis_control.train.reposition import MOTION
from oasis_control.train.topics import STATUS
from oasis_control.train.wall import WALL


# Bag-only metadata. No corresponding publisher exists on the ROS graph
RECEIPT: str = "/oasis/observation/receipt"


class TrainBag:
    """Use SQLite WAL and synchronous, uncached writes for crash recovery."""

    def __init__(
        self,
        path: Path,
        *,
        experiment: bool = False,
        motion: bool = False,
        wall: bool = False,
        falcon: bool = False,
    ) -> None:
        self.writer: rosbag2_py.SequentialWriter = rosbag2_py.SequentialWriter()
        self.writer.open(
            rosbag2_py.StorageOptions(
                uri=str(path),
                storage_id="sqlite3",
                storage_preset_profile="resilient",
                max_cache_size=0,
            ),
            rosbag2_py.ConverterOptions("", ""),
        )
        self.topics: dict[str, str] = capture_topics()
        if experiment:
            self.topics[COMMAND] = "oasis_msgs/msg/TractionCommand"
        if motion:
            self.topics[MOTION] = "std_msgs/msg/String"
        if falcon:
            self.topics[FALCON] = "std_msgs/msg/String"
        if wall:
            self.topics[WALL] = "std_msgs/msg/String"
        self.counts: dict[str, int] = dict.fromkeys(self.topics, 0)
        for topic, name in {**self.topics, RECEIPT: "std_msgs/msg/String"}.items():
            self.writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=0, name=topic, type=name, serialization_format="cdr"
                )
            )

    def write(
        self, topic: str, raw: bytes, info: MessageInfo, received_ns: int | None = None
    ) -> None:
        if received_ns is None:
            received_ns = time.time_ns()
        self.writer.write(topic, raw, received_ns)
        # The SQLite storage plugin retains only one timestamp. Keep DDS
        # metadata next to the native record, even for headerless Bool samples
        gid: Any = info.get("publisher_gid")
        receipt: String = String()
        receipt.data = encode(
            {
                "topic": topic,
                "source_ns": info.get("source_timestamp"),
                "dds_received_ns": info.get("received_timestamp"),
                "publisher": bytes(gid["data"]).hex() if gid else None,
                "sequence": info.get("publication_sequence_number"),
            }
        )
        self.writer.write(RECEIPT, serialize_message(receipt), received_ns)
        self.counts[topic] += 1

    def close(self) -> None:
        self.writer.close()


def read_bag(path: Path) -> Iterator[Record]:
    """Read in insertion order, even without metadata.yaml after a hard kill."""
    database: Path
    (database,) = path.glob("*.db3")
    classes: dict[str, type[Any]] = {
        topic: get_message(name) for topic, name in capture_topics().items()
    }
    pending: Record | None = None
    with closing(
        sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True)
    ) as db:
        rows: sqlite3.Cursor = db.execute(
            "SELECT topics.name, messages.data, messages.timestamp "
            "FROM messages JOIN topics ON topics.id = messages.topic_id ORDER BY messages.id"
        )
        for topic, raw, received_ns in rows:
            if topic == RECEIPT:
                receipt: dict[str, Any] = json.loads(
                    deserialize_message(raw, String).data
                )
                if (
                    pending is None
                    or pending.topic != receipt.pop("topic")
                    or pending.received_ns != received_ns
                ):
                    raise ValueError("Unmatched receipt in train recording")
                yield Record(pending.topic, received_ns, pending.message, **receipt)
                pending = None
            else:
                if pending is not None:
                    yield pending
                if topic == COMMAND and topic not in classes:
                    classes[COMMAND] = get_message("oasis_msgs/msg/TractionCommand")
                if topic in (MOTION, WALL, FALCON):
                    classes[topic] = String
                if topic == STATUS and topic not in classes:
                    raise RuntimeError("Rebuild oasis_msgs to read TractionStatus")
                message: dict[str, Any] = message_to_ordereddict(
                    deserialize_message(raw, classes[topic])
                )
                pending = Record(topic, received_ns, message)
        if pending is not None:
            # An interruption between the two writes leaves the CDR intact
            yield pending
