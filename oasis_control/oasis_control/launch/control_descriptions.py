################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from launch.actions import Shutdown
from launch.launch_description import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from oasis_control.hardware.config import EstopPanelConfig
from oasis_drivers.ros.discovery import DiscoveryRole
from oasis_drivers.ros.discovery import discovery_env


################################################################################
# ROS parameters
################################################################################


ROS_NAMESPACE: str = "oasis"

CONTROL_PACKAGE_NAME: str = "oasis_control"
VISUALIZATION_PACKAGE_NAME: str = "oasis_visualization"


################################################################################
# Node descriptions
################################################################################


class ControlDescriptions:
    """
    Note: Sort alphabetically
    """

    #
    # AHRS speedometer
    #

    @staticmethod
    def add_ahrs_speedometer(ld: LaunchDescription, host_id: str) -> None:
        ahrs_speedometer_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CONTROL_PACKAGE_NAME,
            executable="ahrs_speedometer",
            name=f"ahrs_speedometer_{host_id}",
            additional_env=discovery_env(host_id, DiscoveryRole.SPEEDOMETER),
            output="screen",
            arguments=["--ros-args", "--log-level", "ahrs_speedometer:=debug"],
            remappings=[
                ("forward_twist", f"{host_id}/ahrs/forward_twist"),
                ("imu", f"{host_id}/ahrs/imu"),
                ("zupt", f"{host_id}/zupt"),
                ("zupt_flag", f"{host_id}/zupt_flag"),
            ],
        )
        ld.add_action(ahrs_speedometer_node)

    @staticmethod
    def add_demo_hud(ld: LaunchDescription, host_id: str) -> None:
        ld.add_action(
            Node(
                namespace=f"{ROS_NAMESPACE}/{host_id}",
                package=CONTROL_PACKAGE_NAME,
                executable="demo_hud",
                output="screen",
            )
        )

    #
    # Home manager
    #

    @staticmethod
    def add_home_manager(
        ld: LaunchDescription,
        smart_display_zones: list[str],
        smart_display_plug_id: str,
        camera_zones: list[str],
        home_assistant_id: str,
    ) -> None:
        node_name: str = f"home_manager_{home_assistant_id}"
        home_manager_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CONTROL_PACKAGE_NAME,
            executable="home_manager",
            name=node_name,
            output="screen",
            arguments=[
                "--ros-args",
                "--log-level",
                f"{ROS_NAMESPACE}.{node_name}:=info",
            ],
            parameters=[
                {
                    "smart_display_zones": smart_display_zones,
                    "smart_display_plug_id": smart_display_plug_id,
                }
            ],
            remappings=[
                *[
                    (f"camera_scene_{zone_id}", f"{zone_id}/camera_scene")
                    for zone_id in camera_zones
                ],
                ("plug", f"{home_assistant_id}/plug"),
                ("rgb", f"{home_assistant_id}/rgb"),
                ("lego_light", f"{home_assistant_id}/lego_light"),
                *[
                    (f"set_display_{zone_id}", f"{zone_id}/set_display")
                    for zone_id in smart_display_zones
                ],
                ("set_plug", f"{home_assistant_id}/set_plug"),
                ("set_rgb", f"{home_assistant_id}/set_rgb"),
            ],
        )
        ld.add_action(home_manager_node)

    #
    # Microcontroller nodes
    #

    @staticmethod
    def add_conductor_manager(
        ld: LaunchDescription,
        host_id: str,
        mcu_node: str,
        wol_server_id: str,
        input_provider: str,
        motor_voltage_reversed: bool,
        camera_zone: str,
        camera_resolution: str = "",
    ) -> None:
        camera_scene_topic: str = (
            f"{camera_zone}/{camera_resolution}/camera_scene"
            if camera_resolution
            else f"{camera_zone}/camera_scene"
        )

        conductor_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CONTROL_PACKAGE_NAME,
            executable=f"{mcu_node}_manager_telemetrix",
            name=f"{mcu_node}_manager_telemetrix_{host_id}",
            # Let systemd replace the whole Station unit if this child dies
            on_exit=(
                [Shutdown(reason="required Station process exited")]
                if host_id == "station"
                else None
            ),
            output="screen",
            parameters=[{"motor_voltage_reversed": motor_voltage_reversed}],
            remappings=[
                (f"{mcu_node}_state", f"{host_id}/{mcu_node}_state"),
                ("analog_readings", f"{mcu_node}/analog_readings"),
                ("capture_input", f"{input_provider}/capture_input"),
                ("camera_scene", camera_scene_topic),
                ("checkerboard_status", f"{host_id}/checkerboard_status"),
                ("digital_reading", f"{mcu_node}/digital_reading"),
                ("digital_write_cmd", f"{mcu_node}/digital_write_cmd"),
                ("get_mac_address", f"{wol_server_id}/get_mac_address"),
                ("configure_effect", f"{mcu_node}/configure_effect"),
                ("input", f"{input_provider}/input"),
                ("estop", f"{host_id}/estop"),
                ("kid_mode", f"{host_id}/kid_mode"),
                ("mcu_memory", f"{mcu_node}/mcu_memory"),
                ("mcu_string", f"{mcu_node}/mcu_string"),
                ("peripherals", f"{input_provider}/peripherals"),
                ("power_meter_0/v3", f"{host_id}/power/power_meter_0/v3"),
                ("power_meter_1/v3", f"{host_id}/power/power_meter_1/v3"),
                ("pwm_write_cmd", f"{mcu_node}/pwm_write_cmd"),
                ("report_mcu_memory", f"{mcu_node}/report_mcu_memory"),
                ("set_analog_mode", f"{mcu_node}/set_analog_mode"),
                (
                    "set_cpu_fan_sampling_interval",
                    f"{mcu_node}/set_cpu_fan_sampling_interval",
                ),
                ("set_digital_mode", f"{mcu_node}/set_digital_mode"),
                ("set_effect", f"{mcu_node}/set_effect"),
                ("set_sampling_interval", f"{mcu_node}/set_sampling_interval"),
                ("supply_voltage", f"{host_id}/supply_voltage"),
                ("traction_power/v3", f"{host_id}/traction_power/v3"),
                ("traction_sigma", f"{host_id}/traction_sigma"),
                ("traction_voltage", f"{host_id}/traction_voltage"),
                ("wol", f"{host_id}/wol"),
            ],
        )
        ld.add_action(conductor_node)

    @staticmethod
    def add_engineer_manager(
        ld: LaunchDescription,
        host_id: str,
        mcu_node: str,
        conductor_host: str = "",
    ) -> None:
        remappings: list[tuple[str, str]] = [
            (f"{mcu_node}_state", f"{host_id}/{mcu_node}_state"),
            ("configure_effect", f"{mcu_node}/configure_effect"),
            ("mcu_memory", f"{mcu_node}/mcu_memory"),
            ("pwm_write_cmd", f"{mcu_node}/pwm_write_cmd"),
            ("report_mcu_memory", f"{mcu_node}/report_mcu_memory"),
            ("set_digital_mode", f"{mcu_node}/set_digital_mode"),
            ("set_effect", f"{mcu_node}/set_effect"),
            ("set_sampling_interval", f"{mcu_node}/set_sampling_interval"),
        ]
        if conductor_host:
            remappings.append(("conductor_state", f"{conductor_host}/conductor_state"))

        engineer_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CONTROL_PACKAGE_NAME,
            executable=f"{mcu_node}_manager",
            name=f"{mcu_node}_manager_{host_id}",
            additional_env=discovery_env(host_id, DiscoveryRole.ENGINEER),
            output="screen",
            remappings=remappings,
        )
        ld.add_action(engineer_node)

    #
    # Train HUD manager
    #

    @staticmethod
    def add_train_hud_manager(
        ld: LaunchDescription,
        host_id: str,
        input_provider: str,
    ) -> None:
        train_hud_manager_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CONTROL_PACKAGE_NAME,
            executable="train_hud_manager",
            name=f"train_hud_manager_{host_id}",
            output="screen",
            arguments=[
                "--ros-args",
                "--log-level",
                f"{ROS_NAMESPACE}.train_hud_manager_{host_id}:=debug",
            ],
            remappings=[
                ("input", f"{input_provider}/input"),
                ("show_slam", f"{host_id}/show_slam"),
            ],
        )
        ld.add_action(train_hud_manager_node)

    @staticmethod
    def add_estop_visualizer(
        ld: LaunchDescription, host_id: str, panel: EstopPanelConfig
    ) -> None:
        node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=VISUALIZATION_PACKAGE_NAME,
            executable="estop_visualizer",
            name=f"estop_visualizer_{host_id}",
            output="screen",
            parameters=[
                {
                    "mode": "sweep",
                    # Seconds per round trip, 24 frames each way at 50 Hz
                    "period_seconds": 0.96,
                    "verified_gpios": list(panel.pair_gpios),
                    "mapped_gpios": list(panel.pair_gpios),
                    "press_volts": panel.press_volts,
                    "release_volts": panel.release_volts,
                    "debounce_ms": panel.debounce_ms,
                }
            ],
            remappings=[("ir_volts", f"{host_id}/ir_volts")],
        )
        ld.add_action(node)

    #
    # OLED visualizer
    #

    @staticmethod
    def add_oled_visualizer(ld: LaunchDescription, host_id: str) -> None:
        oled_visualizer_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=VISUALIZATION_PACKAGE_NAME,
            executable="oled_visualizer",
            name=f"oled_visualizer_{host_id}",
            output="screen",
            parameters=[
                {
                    "image_path": PathJoinSubstitution(
                        [
                            FindPackageShare(VISUALIZATION_PACKAGE_NAME),
                            "media",
                            "oled",
                            "aclima_shadow_128x32.png",
                        ]
                    ),
                    "frame_rate": 45.0,
                    "revolution_seconds": 8.0,
                    "rotation_nonlinearity": 0.55,
                    "focal_length": 95.0,
                    "camera_distance": 150.0,
                    "model_scale": 1.35,
                },
            ],
            remappings=[
                ("image", f"{host_id}/oled/image"),
            ],
        )
        ld.add_action(oled_visualizer_node)

    @staticmethod
    def add_cockpit_visualizer(ld: LaunchDescription, host_id: str) -> None:
        cockpit_visualizer_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=VISUALIZATION_PACKAGE_NAME,
            executable="cockpit_visualizer",
            name=f"cockpit_visualizer_{host_id}",
            additional_env=discovery_env(host_id, DiscoveryRole.COCKPIT),
            output="screen",
            parameters=[
                {
                    "frame_rate": 10.0,
                    "target_lit_fraction": 0.48,
                    "minimum_lit_fraction": 0.40,
                    "maximum_lit_fraction": 0.58,
                    "random_seed": 0x4F415349,
                },
            ],
            remappings=[
                ("image", f"{host_id}/oled/image"),
            ],
        )
        ld.add_action(cockpit_visualizer_node)

    #
    # ZUPT detector
    #

    @staticmethod
    def add_zupt_detector(ld: LaunchDescription, host_id: str) -> None:
        zupt_detector_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CONTROL_PACKAGE_NAME,
            executable="zupt_detector",
            name=f"zupt_detector_{host_id}",
            output="screen",
            remappings=[
                ("imu", f"{host_id}/imu"),
                ("zupt_flag", f"{host_id}/zupt_flag"),
                ("zupt", f"{host_id}/zupt"),
            ],
        )
        ld.add_action(zupt_detector_node)
