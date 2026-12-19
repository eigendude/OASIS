################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Keep Station's component loading clients on the local ROS graph."""

import os

from launch.launch_context import LaunchContext


def local_loader(context: LaunchContext) -> None:
    """Initialize the launch adapter before spawning networked drivers."""
    from launch_ros.ros_adapters import get_ros_node

    # The launch service caches its adapter. Only its component service
    # clients need local discovery. Restore the environment before any
    # child inherits it, including a later system monitor respawn
    previous: str | None = os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")
    peers: str | None = os.environ.pop("ROS_STATIC_PEERS", None)
    try:
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        get_ros_node(context)
    finally:
        if previous is None:
            os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
        else:
            os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = previous
        if peers is not None:
            os.environ["ROS_STATIC_PEERS"] = peers
