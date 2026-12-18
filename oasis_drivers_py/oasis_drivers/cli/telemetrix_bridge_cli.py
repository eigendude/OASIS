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

import gc
import os

import rclpy

from oasis_drivers.nodes.telemetrix_bridge_node import TelemetrixBridgeNode


################################################################################
# ROS entry point
################################################################################


def main(args=None) -> None:
    if os.environ.get("OASIS_STATION_DRIVER") == "bridge":
        # Exclude the long-lived import graph before opening ROS or the
        # device. Cyclic collection stays enabled for all runtime objects
        gc.collect()
        gc.freeze()
    rclpy.init(args=args)

    node = TelemetrixBridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
