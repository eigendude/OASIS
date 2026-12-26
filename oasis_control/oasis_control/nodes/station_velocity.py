# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Subscribe only to the existing low-volume tracker posterior and metadata."""

from __future__ import annotations

import time

from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.subscription import MessageInfo
from std_msgs.msg import String

from oasis_control.train.fused import Fusion
from oasis_msgs.msg import BoxcarEstimate


def subscribe(node: Node, join: Fusion) -> None:
    track: str = "/oasis/boxcar/track"
    status: str = "/oasis/boxcar/optical/status"
    live: QoSProfile = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

    def estimate(msg: BoxcarEstimate, info: MessageInfo) -> None:
        ns: int = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        join.estimate(
            ns,
            msg.header.frame_id,
            msg.position_m,
            msg.velocity_mps,
            list(msg.covariance),
            msg.cameras,
            time.time_ns(),
            info.get("publication_sequence_number") or 0,
            info["source_timestamp"],
            info["received_timestamp"],
        )

    def support(msg: String, info: MessageInfo) -> None:
        join.status(
            msg.data,
            time.time_ns(),
            info.get("publication_sequence_number") or 0,
            info["source_timestamp"],
            info["received_timestamp"],
        )

    def graph() -> None:
        if node.count_publishers(track) > 1 or node.count_publishers(status) > 1:
            join.conflict = True

    node.create_subscription(BoxcarEstimate, track, estimate, live)
    node.create_subscription(String, status, support, live)
    node.create_timer(1.0, graph)
