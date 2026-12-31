# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Opt-in ROS bindings, no process launch or estimator dependency."""

from collections.abc import Callable
from typing import Any

from transport import LIMIT
from transport import TOPIC
from transport import Intake
from transport import Row


def qos() -> Any:
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy

    return QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)


def sender(node: Any) -> Callable[[bytes], None]:
    from std_msgs.msg import UInt8MultiArray

    pub: Any = node.create_publisher(UInt8MultiArray, TOPIC, qos())

    def publish(data: bytes) -> None:
        if not 0 < len(data) <= LIMIT:
            raise ValueError("invalid optical payload")
        msg: Any = UInt8MultiArray()
        msg.data.frombytes(data)
        pub.publish(msg)

    return publish


def subscribe(
    node: Any,
    intake: Intake,
    deliver: Callable[[Row | None], None],
    now: Callable[[], int],
) -> Any:
    """Receiver calls deliver(None) on loss. The owner checks expiry at use."""
    from std_msgs.msg import UInt8MultiArray

    def on_message(msg: Any, info: Any) -> None:
        receipt: int = now()
        gid: str = bytes(info["publisher_gid"]["data"]).hex()
        if msg.layout.dim or msg.layout.data_offset or len(msg.data) > LIMIT:
            intake.previous = None
            deliver(None)
            return
        deliver(intake.read(bytes(msg.data), gid, receipt, now()))

    return node.create_subscription(UInt8MultiArray, TOPIC, on_message, qos())
