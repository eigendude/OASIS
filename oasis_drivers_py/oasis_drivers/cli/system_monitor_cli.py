################################################################################
#
#  Copyright (C) 2021-2027 Garrett Brown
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

import sys

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_drivers.nodes.system_monitor_node import SystemMonitorNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    if "--with-agent-monitor" in (sys.argv[1:] if args is None else args):
        from oasis_drivers.ros.host_monitors import spin_monitors

        spin_monitors(args)
        return

    with rclpy.init(args=args):
        monitor: SystemMonitorNode = SystemMonitorNode()
        try:
            rclpy.spin(monitor)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            monitor.stop()
