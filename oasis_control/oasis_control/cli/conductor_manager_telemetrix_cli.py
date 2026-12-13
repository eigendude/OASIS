################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import signal
from pathlib import Path
from types import FrameType

import rclpy
from rclpy.signals import SignalHandlerOptions

from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.traction.restart import conductor_lock


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    state: Path = Path.home() / ".local/state/oasis/traction"
    stopping: bool = False

    def stop(signum: int, frame: FrameType | None) -> None:
        nonlocal stopping
        stopping = True

    # Keep the ROS context alive until the serialized shutdown write
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with conductor_lock(state) as guard:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node: ConductorManagerNode = ConductorManagerNode(
            restart_inhibited=guard.inhibited
        )
        try:
            if node.initialize():
                while rclpy.ok() and not stopping:
                    rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            try:
                if rclpy.ok():
                    idle: bool = node.cancel_traction()
                    guard.clean_exit = stopping and idle
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
