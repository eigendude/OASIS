################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

#
# Bridge from ROS 2 to Telemetrix server running on a microcontroller.
#
# Dependencies:
#
#   * telemetrix-aio
#

from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_drivers.nodes.telemetrix_bridge_node import TelemetrixBridgeNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        node: TelemetrixBridgeNode = TelemetrixBridgeNode()
        # The finally block owns teardown even if another caller shuts down ROS
        node.context.untrack_node(node)
        try:
            rclpy.spin(node)
        finally:
            node.stop()
