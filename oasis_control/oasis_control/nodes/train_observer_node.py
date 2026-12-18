################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""A foreground ROS listener with no command publishers or service clients."""

from __future__ import annotations

import time
from collections.abc import Callable
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.utilities import get_message

from oasis_control.ros.train_bag import TrainBag
from oasis_control.train.topics import EVENT_TOPICS
from oasis_control.train.topics import TOPICS


# Leave room for bursts without asking control publishers for retransmits
HISTORY_DEPTH: int = 1024
PROGRESS_SECONDS: float = 5.0


def _listener(bag: TrainBag, topic: str) -> Callable[[bytes, MessageInfo], None]:
    def receive(raw: bytes, info: MessageInfo) -> None:
        bag.write(topic, raw, info)

    return receive


def subscribe(node: Node, bag: TrainBag) -> None:
    qos: QoSProfile = QoSProfile(
        depth=HISTORY_DEPTH, reliability=ReliabilityPolicy.BEST_EFFORT
    )
    for topic, name in bag.topics.items():
        node.create_subscription(
            get_message(name), topic, _listener(bag, topic), qos, raw=True
        )


def observe(path: Path, stopped: Callable[[], bool]) -> None:
    # Let the CLI finish each synchronous bag write before handling signals
    with rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO):
        node: Node = Node(
            "train_observer", enable_rosout=False, start_parameter_services=False
        )
        try:
            bag: TrainBag = TrainBag(path)
            try:
                subscribe(node, bag)
                print("Recording passively. Press Ctrl-C to finish.", flush=True)
                waiting: bool = True
                previous: dict[str, int] = bag.counts.copy()
                deadline: float = time.monotonic() + PROGRESS_SECONDS
                while not stopped():
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if waiting and all(
                        bag.counts[name] for name in TOPICS if name not in EVENT_TOPICS
                    ):
                        print("All periodic streams received.", flush=True)
                        waiting = False
                    if time.monotonic() >= deadline:
                        silent: list[str] = [
                            topic
                            for topic, count in bag.counts.items()
                            if count == previous[topic] and topic not in EVENT_TOPICS
                        ]
                        print(
                            f"{sum(bag.counts.values())} samples. Silent streams: {', '.join(silent) or 'none'}",
                            flush=True,
                        )
                        previous = bag.counts.copy()
                        deadline = time.monotonic() + PROGRESS_SECONDS
            finally:
                bag.close()
        finally:
            node.destroy_node()
