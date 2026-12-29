################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""ROS execution for Station's dedicated service processes."""

import signal
from collections.abc import Callable
from types import FrameType

import rclpy
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node


def spin_station(node: Node, before_wait: Callable[[], float] | None = None) -> None:
    """Dispatch serially without rebuilding a Python wait set per callback."""
    stopping: bool = False

    def stop(signum: int, frame: FrameType | None) -> None:
        nonlocal stopping
        stopping = True

    # An exception inside a native message conversion can mask SIGINT.
    # Finish the current callback before unwinding to the shutdown zero
    previous: (
        signal.Handlers | int | None | Callable[[int, FrameType | None], object]
    ) = signal.signal(signal.SIGINT, stop)
    try:
        with EventsExecutor() as executor:
            executor.add_node(node)
            while not stopping and rclpy.ok():
                # Check the owner's monotonic deadline between callbacks.
                # Do not enqueue another timer behind ordinary telemetry.
                timeout: float = before_wait() if before_wait else 0.05
                if not stopping:
                    executor.spin_once(timeout_sec=timeout)
    finally:
        signal.signal(signal.SIGINT, previous)
