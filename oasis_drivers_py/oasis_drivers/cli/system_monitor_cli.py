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
# ROS node for interacting with psutil, the cross-platform library for
# retrieving process and system information.
#
# Reports the following data:
#
#   - CPU percent
#   - CPU frequency
#   - CPU temperature
#   - Memory utilization
#   - Disk utilization
#   - Network I/O
#
# Reports the following state:
#
#   - CPU counts
#   - CPU frequencies
#   - Memory configuration
#   - Disk configuration
#   - Network addresses
#

from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_drivers.nodes.system_monitor_node import SystemMonitorNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        monitor: SystemMonitorNode = SystemMonitorNode()
        # The finally block owns teardown even if another caller shuts down ROS
        monitor.context.untrack_node(monitor)
        try:
            rclpy.spin(monitor)
        finally:
            monitor.stop()
