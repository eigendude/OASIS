################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Keep component loading clients on the local ROS graph."""

import os

from launch.launch_context import LaunchContext

from oasis_drivers.ros.discovery import DISCOVERY_RANGE
from oasis_drivers.ros.discovery import STATIC_PEERS
from oasis_drivers.ros.discovery import use_local_discovery


def local_loader(context: LaunchContext) -> None:
    """Initialize the launch adapter before spawning networked drivers."""
    from launch_ros.ros_adapters import get_ros_node

    # The launch service caches its adapter. Only its component service
    # clients need local discovery. Restore the environment before any
    # child inherits it, including a later system monitor respawn
    previous: dict[str, str | None] = {
        key: os.environ.get(key) for key in (DISCOVERY_RANGE, STATIC_PEERS)
    }
    try:
        use_local_discovery()
        get_ros_node(context)
    finally:
        for key, value in previous.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
