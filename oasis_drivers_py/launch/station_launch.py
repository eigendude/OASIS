################################################################################
#
#  Copyright (C) 2026-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import os
import sys

from launch.actions import ExecuteProcess
from launch.actions import OpaqueFunction
from launch.launch_description import LaunchDescription

from oasis_drivers.hardware.config import HostHardwareConfig
from oasis_drivers.hardware.hosts import get_host_hardware_config
from oasis_drivers.launch.driver_nodes import DriverNodes
from oasis_drivers.launch.fastdds import configure as configure_fastdds
from oasis_drivers.launch.station_loader import compact_container
from oasis_drivers.launch.station_loader import local_loader
from oasis_home.utils.smarthome_config import SmarthomeConfig


def generate_launch_description() -> LaunchDescription:
    configure_fastdds()
    config: SmarthomeConfig = SmarthomeConfig()
    if config.HOST_ID != "station":
        raise RuntimeError("Station hardware requires the station host")

    hardware: HostHardwareConfig = get_host_hardware_config(
        config.HOST_ID, config.ZONE_ID
    )
    ld: LaunchDescription = LaunchDescription()
    role: str = os.environ["OASIS_STATION_DRIVER"]
    if role == "camera":
        if not compact_container(config.HOST_ID):
            ld.add_action(OpaqueFunction(function=local_loader))
        DriverNodes.add_cameras(ld, config, hardware)
        if os.environ.get("WATCHDOG_USEC"):
            ld.add_action(
                ExecuteProcess(
                    cmd=[sys.executable, "-m", "oasis_drivers.launch.camera_watchdog"]
                )
            )
    elif role == "bridge" and hardware.mcu is not None:
        DriverNodes.add_mcu(ld, config.HOST_ID, hardware.mcu)
    else:
        raise ValueError(f"Unavailable Station driver: {role}")
    return ld
