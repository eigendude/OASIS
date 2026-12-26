################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from launch.actions import DeclareLaunchArgument
from launch.launch_description import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from oasis_home.utils.smarthome_config import SmarthomeConfig


################################################################################
# Smarthome parameters
################################################################################


CONFIG: SmarthomeConfig = SmarthomeConfig()

# The host and zone IDs used for Home Assistant
HOME_ASSISTANT_ID: str = CONFIG.HOME_ASSISTANT_ID

# Path to the MQTT parameters file for Home Assistant
MQTT_PARAMS_FILE: str = CONFIG.MQTT_PARAMS_FILE


################################################################################
# ROS parameters
################################################################################


ROS_NAMESPACE: str = "oasis"

HOME_PACKAGE_NAME: str = CONFIG.HOME_PACKAGE_NAME

DRIVERS_PACKAGE_NAME: str = "oasis_drivers_py"

################################################################################
# Home Assistant nodes
################################################################################


class HomeAssistantDescriptions:
    @staticmethod
    def add_home_assistant(ld: LaunchDescription) -> None:
        ld.add_action(
            DeclareLaunchArgument(
                "wifi_system_id",
                default_value=CONFIG.WIFI_SYSTEM_ID,
                description="System ID for the router Wi-Fi topic",
            )
        )
        wifi_system_id: LaunchConfiguration = LaunchConfiguration("wifi_system_id")
        hass_mqtt_bridge_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=HOME_PACKAGE_NAME,
            executable="hass_mqtt_bridge",
            name=f"hass_mqtt_bridge_{HOME_ASSISTANT_ID}",
            output="screen",
            parameters=[
                {"wifi_system_id": ParameterValue(wifi_system_id, value_type=str)}
            ],
            remappings=[
                # Topics
                ("plug", f"{HOME_ASSISTANT_ID}/plug"),
                ("rgb", f"{HOME_ASSISTANT_ID}/rgb"),
                ("lego_light", f"{HOME_ASSISTANT_ID}/lego_light"),
                # Services
                ("set_plug", f"{HOME_ASSISTANT_ID}/set_plug"),
                ("set_rgb", f"{HOME_ASSISTANT_ID}/set_rgb"),
            ],
        )
        ld.add_action(hass_mqtt_bridge_node)

        # Start the generic MQTT -> ROS bridge
        # TODO: Disabled to save resources until mqtt_client is implemented
        """
        mqtt_client_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package="mqtt_client",
            executable="mqtt_client",
            name="mqtt_client",
            output="screen",
            parameters=[MQTT_PARAMS_FILE],
            remappings=[
                # Topics
                ("statestream", f"{HOME_ASSISTANT_ID}/statestream"),
            ],
        )
        ld.add_action(mqtt_client_node)
        """
