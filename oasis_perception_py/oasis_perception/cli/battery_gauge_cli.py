################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import rclpy
from oasis_perception.nodes.battery_gauge_node import BatteryGaugeNode
from rclpy.executors import ExternalShutdownException


def main(args: list[str] | None = None) -> None:
    with rclpy.init(args=args):
        node: BatteryGaugeNode = BatteryGaugeNode()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
