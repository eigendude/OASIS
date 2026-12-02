################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""
ROS entry point for the AHRS speedometer node
"""

from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_control.nodes.ahrs_speedometer_node import AhrsSpeedometerNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        node: AhrsSpeedometerNode = AhrsSpeedometerNode()
        # The finally block owns teardown even if another caller shuts down ROS
        node.context.untrack_node(node)
        try:
            rclpy.spin(node)
        finally:
            node.stop()
