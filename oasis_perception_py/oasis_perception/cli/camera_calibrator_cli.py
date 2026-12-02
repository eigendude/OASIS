################################################################################
#
#  Copyright (C) 2025-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

#
# ROS node for calibrating cameras using OpenCV
#

from contextlib import suppress

import rclpy
from oasis_perception.nodes.camera_calibrator_node import CameraCalibratorNode
from rclpy.executors import ExternalShutdownException


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        node: CameraCalibratorNode = CameraCalibratorNode()
        # The finally block owns teardown even if another caller shuts down ROS
        node.context.untrack_node(node)
        try:
            rclpy.spin(node)
        finally:
            node.stop()
