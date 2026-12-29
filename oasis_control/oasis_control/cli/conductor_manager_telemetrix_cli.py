################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import gc
import os
import signal
from typing import Optional

import rclpy
from rclpy.signals import SignalHandlerOptions

from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode


################################################################################
# ROS entry point
################################################################################


def main(args: Optional[list[str]] = None) -> None:
    # The unit uses SIGINT. On Station, let Python unwind before
    # invalidating the ROS context so shutdown can still publish zero
    local: bool = bool(os.getenv("OASIS_STATION_DIR") or os.getenv("OASIS_MOTOR01_DIR"))
    if local:
        # Keep full collections off the static import graph. Freeze before
        # creating ROS handles, the writer, or any measurement workers
        gc.collect()
        gc.freeze()
    rclpy.init(
        args=args, signal_handler_options=SignalHandlerOptions.NO if local else None
    )

    if local:
        signal.signal(signal.SIGINT, signal.default_int_handler)
    node: ConductorManagerNode = ConductorManagerNode()
    try:
        if node.initialize():
            if local:
                from oasis_drivers.ros.station import spin_station

                spin_station(node, node.before_wait)
            else:
                rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_station()

        # Destroy the node explicitly. Problems can occur when the garbage
        # collector automatically destroys the node object after ROS has
        # shut down.
        node.destroy_node()
        if local:
            rclpy.try_shutdown()
