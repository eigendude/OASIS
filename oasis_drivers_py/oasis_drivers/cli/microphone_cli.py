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
from rclpy.executors import ExternalShutdownException

from oasis_drivers.nodes.microphone_node import MicrophoneNode


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: MicrophoneNode = MicrophoneNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
