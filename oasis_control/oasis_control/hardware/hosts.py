################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from __future__ import annotations

from oasis_control.hardware.config import EstopPanelConfig
from oasis_control.hardware.config import HostHardwareConfig
from oasis_control.hardware.config import MCUManagerConfig
from oasis_control.hardware.config import MCUManagerImplementation
from oasis_drivers.network.hosts import FALCON_ID
from oasis_drivers.network.hosts import STATION_ID


# Camera scene source used by the station conductor manager
STATION_CAMERA_SCENE_ZONE: str = "hallway"
STATION_CAMERA_SCENE_RESOLUTION: str = "sd"


def get_host_hardware_config(
    host_id: str,
    zone_id: str,
) -> HostHardwareConfig:
    """Return control-facing hardware for a smarthome host and deployment zone"""

    if not zone_id:
        raise ValueError("zone_id must not be empty")

    if host_id == "airlab":
        # BCM 2/3, 8/9, 12/13 carry I2C1/4/5 and 14/15 carry the UART.
        # Active-high Pi Wedge outputs: BCM 24 (header 18) lights the center
        # pair and BCM 17 (header 11) lights the right pair.
        # BCM 27 (header 13) is held high while active for the left pair's
        # wiring check
        return HostHardwareConfig(
            enable_oled_visualizer=True,
            estop_panel=EstopPanelConfig(
                pair_gpios=(27, 24, 17),
                # Light tap minima reached 1.41 V, released samples stayed
                # above 2.88 V, and a single low sample can be a glitch
                press_volts=1.8,
                release_volts=2.1,
                debounce_ms=40,
            ),
        )
    if host_id == FALCON_ID:
        return HostHardwareConfig(
            enable_ahrs_speedometer=True,
            enable_cockpit_visualizer=True,
            mcu_manager=MCUManagerConfig(
                node_name="engineer",
                implementation=MCUManagerImplementation.ENGINEER,
                conductor_host=STATION_ID,
            ),
        )
    if host_id == STATION_ID:
        return HostHardwareConfig(
            enable_wol_server=True,
            mcu_manager=MCUManagerConfig(
                node_name="conductor",
                implementation=MCUManagerImplementation.CONDUCTOR,
                input_provider="megapegasus",
                wol_server_id=host_id,
                motor_voltage_reversed=True,
                camera_scene_zone=STATION_CAMERA_SCENE_ZONE,
                camera_scene_resolution=STATION_CAMERA_SCENE_RESOLUTION,
            ),
        )

    return HostHardwareConfig()
