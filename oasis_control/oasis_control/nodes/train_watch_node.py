################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read-only ROS adapter for a local shadow watch."""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

from oasis_control.ros.train_topics import capture_topics
from oasis_control.train.record import Record
from oasis_control.train.watch import Watch


def _callback(watch: Watch, topic: str) -> Callable[[Any, MessageInfo], None]:
    def receive(message: Any, info: MessageInfo) -> None:
        now: int = time.time_ns()
        gid: Any = info.get("publisher_gid")
        watch.sample(
            Record(
                topic,
                now,
                message_to_ordereddict(message),
                info.get("source_timestamp"),
                info.get("received_timestamp"),
                bytes(gid["data"]).hex() if gid else None,
                info.get("publication_sequence_number"),
            )
        )

    return receive


def observe(watch: Watch, stopped: Callable[[], bool]) -> None:
    with rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO):
        node: Node = Node(
            "train_watch",
            enable_rosout=False,
            start_parameter_services=False,
            enable_logger_service=False,
        )
        try:
            # Leave headroom for bursts without requesting retransmits
            qos: QoSProfile = QoSProfile(
                depth=128, reliability=ReliabilityPolicy.BEST_EFFORT
            )
            for topic, name in capture_topics().items():
                node.create_subscription(
                    get_message(name), topic, _callback(watch, topic), qos
                )
            while not stopped():
                # Check silence at least every 20 ms when no callbacks arrive
                rclpy.spin_once(node, timeout_sec=0.02)
                watch.advance(time.time_ns())
        finally:
            node.destroy_node()
