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
# Control power to displays. Currently only works for laptops.
#
# Dependencies:
#
#  * vbetool - Needs setuid, run "sudo chmod u+s /usr/sbin/vbetool"
#

from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_drivers.nodes.display_server_node import DisplayServerNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        node: DisplayServerNode = DisplayServerNode()
        # The finally block owns teardown even if another caller shuts down ROS
        node.context.untrack_node(node)
        try:
            node.initialize()
            rclpy.spin(node)
        finally:
            node.stop()
