################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        node: ConductorManagerNode = ConductorManagerNode()
        # The finally block owns teardown even if another caller shuts down ROS
        node.context.untrack_node(node)
        try:
            if node.initialize():
                rclpy.spin(node)
        finally:
            node.destroy_node()
