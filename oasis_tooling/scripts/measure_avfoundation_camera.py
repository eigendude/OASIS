################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Measure camera-process CPU/RSS and subscriber arrival age without recording images."""

from __future__ import annotations

import argparse
import statistics
import time
from collections.abc import Callable

import psutil
import rclpy
from rclpy.node import Node
from rclpy.subscription import Subscription
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image

from oasis_drivers.launch.fastdds import configure as configure_fastdds


def measure(
    node: Node, process: psutil.Process, zone: str, seconds: float, mode: str
) -> None:
    ages: dict[str, list[float]] = {}
    subscriptions: list[Subscription] = []

    def receiver(topic: str) -> Callable[[Image | CompressedImage], None]:
        ages[topic] = []

        def receive(message: Image | CompressedImage) -> None:
            stamp_ns: int = (
                message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            )
            ages[topic].append((node.get_clock().now().nanoseconds - stamp_ns) / 10**6)
            if mode == "slow":
                time.sleep(0.2)

        return receive

    topics: dict[str, tuple[str, ...]] = {
        "idle": (),
        "nv12": ("image_nv12",),
        "bgr": ("image_raw",),
        "mixed": ("image_raw", "image_raw/compressed"),
        "slow": ("image_raw",),
    }
    topic: str
    for topic in topics[mode]:
        message_type: type[Image] | type[CompressedImage] = (
            CompressedImage if topic.endswith("/compressed") else Image
        )
        subscriptions.append(
            node.create_subscription(
                message_type, f"{zone}/{topic}", receiver(topic), 1
            )
        )
    warmup_end: float = time.monotonic() + 2
    while time.monotonic() < warmup_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    samples: list[float]
    for samples in ages.values():
        samples.clear()
    rss: list[float] = []
    process.cpu_percent()
    start: float = time.monotonic()
    while time.monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        rss.append(process.memory_info().rss / 2**20)
    elapsed: float = time.monotonic() - start
    print(
        f"{mode} CPU {process.cpu_percent():.1f}% RSS {min(rss):.1f}..{max(rss):.1f} MiB",
        flush=True,
    )
    for topic, samples in ages.items():
        if not samples:
            raise RuntimeError(f"No {topic} samples during {mode}")
        print(
            f"  {topic} {len(samples) / elapsed:.2f} Hz, age median {statistics.median(samples):.1f} ms, max {max(samples):.1f} ms",
            flush=True,
        )
    subscription: Subscription
    for subscription in subscriptions:
        node.destroy_subscription(subscription)


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", type=int, help="PID of avfoundation_camera")
    parser.add_argument("--namespace", default="/oasis/macbook")
    parser.add_argument("--seconds", type=float, default=15)
    args: argparse.Namespace = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    configure_fastdds()
    rclpy.init(args=[])
    node: Node = Node("measure_camera_stream")
    process: psutil.Process = psutil.Process(args.pid)
    try:
        mode: str
        for mode in ("idle", "nv12", "bgr", "mixed", "slow"):
            measure(node, process, args.namespace, args.seconds, mode)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
