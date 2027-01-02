# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Subscribe only to the existing low-volume tracker posterior and metadata."""

from __future__ import annotations

import time
from collections.abc import Callable

from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.subscription import MessageInfo
from std_msgs.msg import String

from oasis_control.train.departure import Direct
from oasis_control.train.fused import Fusion
from oasis_drivers.telemetrix.motor_window import writer_id
from oasis_msgs.msg import BoxcarEstimate


def subscribe(node: Node, join: Fusion, idle: Callable[[], bool] | None = None) -> None:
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
            writer_id(info.get("publisher_gid")),
        )

    def support(msg: String, info: MessageInfo) -> None:
        join.status(
            msg.data,
            time.time_ns(),
            info.get("publication_sequence_number") or 0,
            info["source_timestamp"],
            info["received_timestamp"],
            writer_id(info.get("publisher_gid")),
        )

    # Opt in only during departure or a bounded T0 operation
    evidence: str = "/oasis/boxcar/optical/evidence"

    def exact(payload: bytes, info: MessageInfo) -> None:
        if time.time_ns() >= join.direct.until:
            return
        try:
            msg = deserialize_message(payload, String)
        except (ValueError, RuntimeError, OverflowError):
            join.direct.fault = "Malformed optical evidence"
            return
        receipt: int = time.time_ns()
        if receipt >= join.direct.until:
            return
        join.direct.receive(
            msg.data,
            receipt,
            info.get("publication_sequence_number") or 0,
            writer_id(info.get("publisher_gid")),
        )

    def publisher(topic: str) -> str:
        peers = node.get_publishers_info_by_topic(topic)
        if len(peers) != 1:
            return ""
        return bytes(peers[0].endpoint_gid).hex()

    def graph() -> None:
        if join.direct.until > time.time_ns():
            publishers: int = node.count_publishers(evidence)
            join.direct.single = publishers == 1
            if publishers > 1:
                join.direct.fault = "Multiple exact publishers"
        elif join.direct.until:
            join.direct = Direct()
        if node.count_publishers(track) > 1 or node.count_publishers(status) > 1:
            join.reject("Multiple tracker publishers", time.time_ns())
        elif join.conflict and idle is not None:
            quiet: bool = idle()
            sources: tuple[str, str] = ("", "")
            if quiet:
                sources = (publisher(status), publisher(track))
            join.recheck(time.time_ns(), sources, quiet)

    node.create_subscription(BoxcarEstimate, track, estimate, live)
    node.create_subscription(String, status, support, live)
    # Creating/destroying a DDS reader in the graph timer can consume a
    # renewal budget. Keep discovery at startup. Decode and retain only
    # while requested, with the same publisher and freshness checks.
    node.create_subscription(
        String,
        evidence,
        exact,
        QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT),
        raw=True,
    )
    node.create_timer(1.0, graph)
