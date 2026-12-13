################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import rclpy

from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: ConductorManagerNode = ConductorManagerNode()
    try:
        if node.initialize():
            rclpy.spin(node)
    finally:
        try:
            if rclpy.ok():
                node.cancel_traction()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
