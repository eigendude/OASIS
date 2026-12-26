# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Forward published optical evidence to stdout until EOF or a hard timeout."""
from __future__ import annotations

import select
import sys
import time

import rclpy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String


def send(msg: String) -> None:
    print(msg.data, flush=True)


def main() -> None:
    limit: int = int(sys.argv[1])
    rclpy.init(args=[])
    node = rclpy.create_node("train_v3_forward", enable_rosout=False)
    try:
        node.create_subscription(
            String,
            "/oasis/boxcar/optical/v3",
            send,
            QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        deadline: float = time.monotonic() + limit
        while time.monotonic() < deadline and not select.select([0], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
