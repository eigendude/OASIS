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
# ROS node to scan for serial port devices using pyserial
#

from contextlib import suppress

import rclpy
from rclpy.executors import ExternalShutdownException

from oasis_drivers.nodes.serial_scanner_node import SerialScannerNode


################################################################################
# ROS entry point
################################################################################


def main(args: list[str] | None = None) -> None:
    with suppress(KeyboardInterrupt, ExternalShutdownException), rclpy.init(args=args):
        scanner: SerialScannerNode = SerialScannerNode()
        # The finally block owns teardown even if another caller shuts down ROS
        scanner.context.untrack_node(scanner)
        try:
            rclpy.spin(scanner)
        finally:
            scanner.stop()
