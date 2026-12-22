################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Send a bounded sequence or require both payloads from a live publisher."""

import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import UInt32


def main(role: str, width: int, height: int) -> None:
    """Use a fragmented BGR frame and small reliable telemetry."""
    size: int = width * height * 3
    received: set[str] = set()

    def camera(frame: Image) -> None:
        if len(frame.data) == size and frame.data[-1] == 42:
            received.add("camera")

    def telemetry(value: UInt32) -> None:
        if value.data == 42:
            received.add("telemetry")

    with rclpy.init(args=[]):
        node: Node = Node(f"probe_{role}")
        deadline: float = time.monotonic() + 12
        if role == "reader":
            node.create_subscription(Image, "frame", camera, 2)
            node.create_subscription(UInt32, "counter", telemetry, 2)
            while len(received) < 2 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert received == {"camera", "telemetry"}, received
            print("Received camera and telemetry", size, flush=True)
        else:
            images = node.create_publisher(Image, "frame", 2)
            counters = node.create_publisher(UInt32, "counter", 2)
            (Path.home() / "writer").touch()
            while not (
                images.get_subscription_count() and counters.get_subscription_count()
            ):
                assert time.monotonic() < deadline, "No matching reader"
                rclpy.spin_once(node, timeout_sec=0.1)
            frame: Image = Image(
                width=width, height=height, step=width * 3, encoding="bgr8"
            )
            frame.data.frombytes(bytes([42]) * size)
            for _ in range(3):
                images.publish(frame)
                counters.publish(UInt32(data=42))
                time.sleep(0.15)
        node.destroy_node()


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
