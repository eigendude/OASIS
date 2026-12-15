################################################################################
#
#  Copyright (C) 2025-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import rclpy

from oasis_home.nodes.hass_mqtt_bridge_node import HassMqttBridgeNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)

    node: HassMqttBridgeNode = HassMqttBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
