################################################################################
#
#  Copyright (C) 2021-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import os
import sys

from launch.actions import OpaqueFunction
from launch.launch_description import LaunchDescription
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode

from oasis_drivers.hardware.config import HostHardwareConfig
from oasis_drivers.hardware.hosts import get_host_hardware_config
from oasis_drivers.launch.driver_descriptions import DriverDescriptions as Drivers
from oasis_drivers.launch.driver_nodes import DriverNodes
from oasis_drivers.launch.fastdds import configure as configure_fastdds
from oasis_drivers.launch.station_loader import compact_container
from oasis_drivers.launch.station_loader import local_loader
from oasis_drivers.ros.discovery import LOCAL_LOADER_HOSTS
from oasis_home.utils.smarthome_config import SmarthomeConfig


def generate_launch_description() -> LaunchDescription:
    configure_fastdds()
    config: SmarthomeConfig = SmarthomeConfig()
    hardware: HostHardwareConfig = get_host_hardware_config(
        config.HOST_ID,
        config.ZONE_ID,
    )

    print(f"Launching drivers on {config.HOSTNAME} in zone {config.ZONE_ID}")

    ld: LaunchDescription = LaunchDescription()
    composable_nodes: list[ComposableNode] = []

    if config.HOST_ID in LOCAL_LOADER_HOSTS and not compact_container(config.HOST_ID):
        ld.add_action(OpaqueFunction(function=local_loader))

    Drivers.add_host_monitors(ld, config.HOST_ID)
    if sys.platform == "darwin":
        # Linux runs the sampler under systemd
        ld.add_action(
            Node(
                name=f"gpu_monitor_{config.HOST_ID}",
                executable=sys.executable,
                arguments=["-m", "oasis_drivers.nodes.gpu_monitor_node"],
                output="screen",
            )
        )

    if (
        hardware.mac_sensors
        and sys.platform == "darwin"
        and os.environ.get("OASIS_MAC_SENSORS") == "1"
    ):
        if config.HOST_ID != "macbook":
            Drivers.add_room_observer(ld, config.HOST_ID)
        ld.add_action(
            Node(
                package="oasis_drivers_cpp",
                executable="mac_sensors",
                namespace=f"/oasis/{config.HOST_ID}",
                parameters=[{"host": config.HOST_ID, "lid_poll_hz": 15}],
                output="screen",
            )
        )

    if config.HOSTNAME == "megapegasus":
        Drivers.add_usbc_detector(ld, config.HOST_ID, config.HOSTNAME)

    if config.HOST_ID in config.SMART_DISPLAY_ZONES:
        Drivers.add_display_server(ld, config.ZONE_ID)

    if config.HOST_ID == "macbook":
        Drivers.add_room_observer(ld, config.HOST_ID)

    if hardware.microphone_card is not None:
        Drivers.add_microphone(ld, config.ZONE_ID, hardware.microphone_card)

    if hardware.ahrs is not None:
        DriverNodes.add_ahrs(
            ld,
            composable_nodes,
            config.HOST_ID,
            hardware.ahrs,
        )

    if hardware.power_meter is not None:
        Drivers.add_power_meter_node(
            composable_nodes,
            config.HOST_ID,
            hardware.power_meter.as_parameters(),
        )

    if hardware.ssd1305_display is not None:
        Drivers.add_ssd1305_display_node(
            composable_nodes,
            config.HOST_ID,
            hardware.ssd1305_display.as_parameters(),
        )

    if config.HOST_ID != "station" and hardware.mcu is not None:
        DriverNodes.add_mcu(ld, config.HOST_ID, hardware.mcu)

    driver_launch_prefix: str | None = None
    if hardware.ahrs is not None:
        driver_launch_prefix = hardware.ahrs.launch_prefix

    Drivers.add_driver_components(
        ld,
        config.HOST_ID,
        composable_nodes,
        log_level="info",
        launch_prefix=driver_launch_prefix,
    )
    if config.HOST_ID != "station":
        DriverNodes.add_cameras(ld, config, hardware)

    return ld
