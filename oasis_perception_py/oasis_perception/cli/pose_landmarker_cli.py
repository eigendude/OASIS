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
# ROS node for doing real-time pose landmark detection using mediapipe.
#

import rclpy
from oasis_perception.nodes.pose_landmarker_node import PoseLandmarkerNode
from rclpy.executors import ExternalShutdownException


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)

    node: PoseLandmarkerNode = PoseLandmarkerNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
