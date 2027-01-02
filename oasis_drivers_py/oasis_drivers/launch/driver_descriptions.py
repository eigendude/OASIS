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
from pathlib import Path
from typing import Any
from typing import Literal
from typing import Optional

from ament_index_python import get_package_share_directory
from launch.actions import OpaqueFunction
from launch.actions import Shutdown
from launch.launch_description import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode

from oasis_drivers.hardware import station_camera as optics
from oasis_drivers.hardware.config import AvFoundationConfig
from oasis_drivers.hardware.config import CameraConfig
from oasis_drivers.hardware.kinect import kinect_opencl_device
from oasis_drivers.launch.fastdds import kinect_environment
from oasis_drivers.launch.station_loader import compact_container
from oasis_drivers.launch.station_loader import load_once
from oasis_drivers.ros.discovery import DiscoveryRole
from oasis_drivers.ros.discovery import discovery_env
from oasis_home.utils.smarthome_config import SmarthomeConfig


################################################################################
# Smarthome parameters
################################################################################


CONFIG: SmarthomeConfig = SmarthomeConfig()

# Get the hostname
HOSTNAME: str = CONFIG.HOSTNAME

# Host aliases
HOST_ID: str = CONFIG.HOST_ID

# Zone configuration
ZONE_ID: str = CONFIG.ZONE_ID

# The host and zone IDs used for Home Assistant
HOME_ASSISTANT_ID: str = CONFIG.HOME_ASSISTANT_ID

# The zone ID used for the Kinect V2 camera
KINECT_V2_ZONE_ID: str = CONFIG.KINECT_V2_ZONE_ID

# Path to the MQTT parameters file for Home Assistant
MQTT_PARAMS_FILE: str = CONFIG.MQTT_PARAMS_FILE


################################################################################
# ROS parameters
################################################################################


ROS_NAMESPACE: str = "oasis"

PYTHON_PACKAGE_NAME: str = "oasis_drivers_py"
CPP_PACKAGE_NAME: str = "oasis_drivers_cpp"

# Component containers need logger names because one process can host many nodes
COMPONENT_CONSOLE_OUTPUT_FORMAT: str = "[{severity}] [{name}]: {message}"


################################################################################
# Driver nodes
################################################################################


class DriverDescriptions:
    """
    Note: Keep sorted alphabetically by node
    """

    #
    # Helper function
    #

    @staticmethod
    def add_avfoundation_camera(
        ld: LaunchDescription, zone_id: str, camera: CameraConfig
    ) -> None:
        config: AvFoundationConfig | None = camera.avfoundation
        if config is None or camera.image_size is None:
            raise ValueError("AVFoundation settings and image size are required")
        parameters: dict[str, Any] = {
            "device_uid": config.device_uid,
            "pixel_format": config.pixel_format,
            "transient_local": config.transient_local,
            "width": camera.image_size[0],
            "height": camera.image_size[1],
            "fps": config.fps,
            "calibration_name": config.calibration_name,
            "calibration_url": config.calibration_url,
            "matrix_override": config.matrix_override,
            "qos_depth": config.qos_depth,
            "reliable": config.reliable,
            "image_raw.enable_pub_plugins": [
                "image_transport/raw",
                "image_transport/compressed",
                "image_transport/h265",
            ],
        }
        if config.hevc_bit_rate is not None:
            parameters["image_raw.enable_pub_plugins"].remove("image_transport/h265")
            parameters["native_hevc_bit_rate"] = config.hevc_bit_rate
        else:
            parameters["image_raw.h265.cv_bridge_target_format"] = "bgr8"
            parameters["image_raw.h265.gop_size"] = 1
        if camera.camera_frame_id is not None:
            parameters["frame_id"] = camera.camera_frame_id
        if camera.jpeg_quality is not None:
            parameters["image_raw.compressed.jpeg_quality"] = camera.jpeg_quality
        camera_node: ComposableNode = ComposableNode(
            namespace=f"/{ROS_NAMESPACE}/{zone_id}",
            package=CPP_PACKAGE_NAME,
            plugin="OASIS::ROS::AvFoundationCameraComponent",
            parameters=[parameters],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
        # The camera executable owns the macOS permission and main run loop.
        # Perception loads its components into this same process.
        ld.add_action(
            ComposableNodeContainer(
                namespace=ROS_NAMESPACE,
                name=f"perception_container_{HOST_ID}",
                package=CPP_PACKAGE_NAME,
                executable="avfoundation_camera",
                arguments=["--container"],
                composable_node_descriptions=[camera_node],
                output="screen",
                output_format="{line}",
                additional_env={
                    "RCUTILS_CONSOLE_OUTPUT_FORMAT": COMPONENT_CONSOLE_OUTPUT_FORMAT,
                },
            )
        )

    @staticmethod
    def add_driver_components(
        ld: LaunchDescription,
        host_id: str,
        composable_nodes: list[ComposableNode],
        log_level: Optional[str] = None,
        launch_prefix: Optional[str] = None,
        container_role: Literal[
            DiscoveryRole.DRIVER, DiscoveryRole.CAMERA
        ] = DiscoveryRole.DRIVER,
    ) -> None:
        if not composable_nodes:
            return

        effective_log_levels: list[str] = []
        if log_level is not None:
            effective_log_levels.append(log_level)

        # Enable debug logging for BNO086 IMU driver
        effective_log_levels.append(
            f"{ROS_NAMESPACE}.bno086_imu_driver_{host_id}:=debug"
        )

        # Disable debug logging for ACS37800 power meter driver
        effective_log_levels.append(f"{ROS_NAMESPACE}.power_meter_{host_id}:=info")

        compact: bool = compact_container(host_id)
        if compact and len(composable_nodes) != 1:
            raise ValueError("Compact Station launch requires one component")

        container_arguments: list[str] = ["--executor-type", "multi-threaded"]
        if effective_log_levels:
            container_arguments.append("--ros-args")
            for configured_log_level in effective_log_levels:
                container_arguments.extend(["--log-level", configured_log_level])

        if compact:
            # One worker each for manager and component default groups.
            # Capture, acquisition and publication own separate threads.
            container_arguments.extend(["-p", "thread_num:=2"])

        environment: dict[str, str] = {
            "RCUTILS_CONSOLE_OUTPUT_FORMAT": COMPONENT_CONSOLE_OUTPUT_FORMAT,
        }

        environment.update(discovery_env(host_id, container_role))

        driver_container: ComposableNodeContainer = ComposableNodeContainer(
            namespace=ROS_NAMESPACE,
            name=f"{container_role.value}_container_{host_id}",
            package="rclcpp_components",
            executable="component_container",
            # Let systemd replace the whole Station unit if this child dies
            on_exit=(
                [Shutdown(reason="required Station process exited")]
                if host_id == "station"
                else None
            ),
            output="screen",
            output_format="{line}",
            prefix=launch_prefix,
            arguments=container_arguments,
            additional_env=environment,
            composable_node_descriptions=[] if compact else composable_nodes,
        )
        ld.add_action(driver_container)
        if compact:
            ld.add_action(
                OpaqueFunction(
                    function=load_once, args=[driver_container, composable_nodes[0]]
                )
            )

    @staticmethod
    def add_host_monitors(ld: LaunchDescription, host_id: str) -> None:
        """Share discovery only when both monitors use the same scope."""
        if (
            host_id != "station"
            or os.environ.get("OASIS_STATION_SHARED_MONITORS") != "1"
            or discovery_env(host_id, DiscoveryRole.AGENT_MONITOR)
        ):
            DriverDescriptions.add_agent_monitor(ld, host_id)
            DriverDescriptions.add_system_monitor(ld, host_id)
            return

        # A global node name would rename both nodes to the same name
        ld.add_action(
            Node(
                namespace=ROS_NAMESPACE,
                package=PYTHON_PACKAGE_NAME,
                executable="system_monitor",
                arguments=["--with-agent-monitor"],
                respawn=True,
                respawn_delay=3.0,
                output="screen",
                remappings=[
                    ("agent_monitor:__node", f"agent_monitor_{host_id}"),
                    ("system_monitor:__node", f"system_monitor_{host_id}"),
                    ("agents/activity", f"{host_id}/agents/activity"),
                    ("system_telemetry", f"{host_id}/system_telemetry"),
                ],
            )
        )

    @staticmethod
    def add_agent_monitor(ld: LaunchDescription, host_id: str) -> None:
        ld.add_action(
            Node(
                namespace=ROS_NAMESPACE,
                package=PYTHON_PACKAGE_NAME,
                executable="agent_monitor",
                respawn=host_id == "station",
                respawn_delay=3.0,
                name=f"agent_monitor_{host_id}",
                additional_env=discovery_env(host_id, DiscoveryRole.AGENT_MONITOR),
                output="screen",
                remappings=[
                    ("agents/activity", f"{host_id}/agents/activity"),
                ],
            )
        )

    @staticmethod
    def add_room_observer(ld: LaunchDescription, host_id: str) -> None:
        # Output telemetry is optional and independent of SMC fan reads
        helper: Path = Path.home() / ".local/state/oasis/room-observer/room-audio"
        arguments: list[str] = [host_id]
        if helper.is_file() and os.access(helper, os.X_OK):
            arguments.extend(["--core-audio", str(helper)])
        ld.add_action(
            Node(
                package=PYTHON_PACKAGE_NAME,
                executable="room_observer",
                arguments=arguments,
                output="screen",
                respawn=True,
                respawn_delay=3.0,
            )
        )

    #
    # Internal microphone
    #

    @staticmethod
    def add_microphone(ld: LaunchDescription, zone_id: str, card: str) -> None:
        ld.add_action(
            Node(
                namespace=ROS_NAMESPACE,
                package=PYTHON_PACKAGE_NAME,
                executable="microphone",
                respawn=True,
                respawn_delay=3.0,
                name=f"microphone_{zone_id}",
                output="screen",
                parameters=[{"card": card, "frame_id": f"{zone_id}_microphone"}],
                remappings=[("microphone", f"{zone_id}/microphone")],
            )
        )

    #
    # ACS37800 DC power meters
    #

    @staticmethod
    def add_power_meter_node(
        composable_nodes: list[ComposableNode],
        system_id: str,
        parameters: dict[str, object],
    ) -> None:
        raw_power_meter_ids: object | None = parameters.get("power_meter_ids")
        if not isinstance(raw_power_meter_ids, list):
            raise TypeError("power_meter_ids must be a list of strings")

        power_meter_ids: list[str] = []
        seen_ids: set[str] = set()
        for power_meter_id in raw_power_meter_ids:
            if not isinstance(power_meter_id, str):
                raise TypeError("power_meter_ids must contain only strings")
            if not power_meter_id:
                raise ValueError("power_meter_ids must not contain empty IDs")
            if power_meter_id in seen_ids:
                raise ValueError(
                    f"power_meter_ids contains duplicate ID '{power_meter_id}'"
                )

            seen_ids.add(power_meter_id)
            power_meter_ids.append(power_meter_id)

        remappings: list[tuple[str, str]] = [
            (f"{power_meter_id}/v3", f"{system_id}/power/{power_meter_id}/v3")
            for power_meter_id in power_meter_ids
        ]
        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package=CPP_PACKAGE_NAME,
                plugin="OASIS::ROS::Acs37800PowerMeterNode",
                name=f"power_meter_{system_id}",
                parameters=[parameters],
                remappings=remappings,
            )
        )

    #
    # Adafruit 2.23" SSD1305 OLED display
    #

    @staticmethod
    def add_ssd1305_display_node(
        composable_nodes: list[ComposableNode],
        host_id: str,
        parameters: dict[str, object],
    ) -> None:
        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package=CPP_PACKAGE_NAME,
                plugin="OASIS::ROS::Ssd1305DisplayNode",
                name=f"ssd1305_display_{host_id}",
                parameters=[parameters],
                remappings=[
                    ("image", f"{host_id}/oled/image"),
                    ("set_enabled", f"{host_id}/oled/set_enabled"),
                    ("clear", f"{host_id}/oled/clear"),
                    ("set_contrast", f"{host_id}/oled/set_contrast"),
                    ("set_invert", f"{host_id}/oled/set_invert"),
                ],
            )
        )

    #
    # AHRS
    #

    @staticmethod
    def add_ahrs_node(
        composable_nodes: list[ComposableNode],
        host_id: str,
        mounting_config: Any,
    ) -> None:
        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package=CPP_PACKAGE_NAME,
                plugin="OASIS::ROS::AhrsNode",
                name=f"ahrs_{host_id}",
                parameters=[
                    {
                        "base_frame_id": mounting_config.parent_frame_id,
                        "imu_frame_id": mounting_config.child_frame_id,
                        "mounting_calibration_duration_sec": (
                            mounting_config.calibration_duration_sec
                        ),
                        "mounting_stationary_angular_speed_threshold_rads": (
                            mounting_config.stationary_angular_speed_threshold_rads
                        ),
                        "mounting_min_sample_count": mounting_config.min_sample_count,
                    }
                ],
                remappings=[
                    ("ahrs/diag", f"{host_id}/ahrs/diag"),
                    ("ahrs/gravity", f"{host_id}/ahrs/gravity"),
                    ("ahrs/imu_gravity", f"{host_id}/ahrs/imu_gravity"),
                    ("ahrs/imu", f"{host_id}/ahrs/imu"),
                    ("ahrs/odom", f"{host_id}/ahrs/odom"),
                    ("gravity", f"{host_id}/gravity"),
                    ("imu_gravity", f"{host_id}/imu_gravity"),
                    ("imu", f"{host_id}/imu"),
                ],
            )
        )

    #
    # BNO086 9-DoF IMU driver
    #

    @staticmethod
    def add_bno086_imu(
        composable_nodes: list[ComposableNode],
        host_id: str,
        int_gpio: int,
    ) -> None:
        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package=CPP_PACKAGE_NAME,
                plugin="OASIS::ROS::Bno086ImuNode",
                name=f"bno086_imu_driver_{host_id}",
                parameters=[
                    {"int_gpio": int_gpio},
                ],
                remappings=[
                    # Topics
                    ("gravity", f"{host_id}/gravity"),
                    ("imu_gravity", f"{host_id}/imu_gravity"),
                    ("imu_predicted", f"{host_id}/imu_predicted"),
                    ("imu_vr", f"{host_id}/imu_vr"),
                    ("imu", f"{host_id}/imu"),
                ],
            )
        )

    #
    # Display server
    #

    @staticmethod
    def add_display_server(ld: LaunchDescription, zone_id: str) -> None:
        display_server_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="display_server",
            name=f"display_server_{zone_id}",
            output="screen",
            remappings=[
                # Topics
                ("set_display", f"{zone_id}/set_display"),
            ],
        )
        ld.add_action(display_server_node)

    #
    # Kinect V2 camera
    #

    @staticmethod
    def kinect_environment() -> dict[str, str]:
        """Use the large-frame profile unless the operator selected a custom one"""

        share: Path = Path(get_package_share_directory(PYTHON_PACKAGE_NAME))
        return kinect_environment(share)

    @staticmethod
    def add_kinect_v2(
        composable_nodes: list[ComposableNode],
        zone_id: str,
        publish_viridis: bool = False,
        publish_native_color: bool = False,
    ) -> None:
        device: int | None = kinect_opencl_device()
        method: str = "cpu" if device is None else "opencl"
        parameters: dict[str, str | int] = {
            "base_name": zone_id,
            # The bridge's compiled default can point into a temporary build tree
            "calib_path": str(
                Path(get_package_share_directory("kinect2_bridge")) / "data"
            ),
            "publish_viridis": publish_viridis,
            "publish_native_color": publish_native_color,
            "depth_method": method,
            "reg_method": method,
        }
        if device is not None:
            parameters.update(depth_device=device, reg_device=device)
        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package="kinect2_bridge",
                plugin="kinect2_bridge::Kinect2BridgeComponent",
                name=f"kinect2_bridge_{zone_id}",
                parameters=[parameters],
                extra_arguments=[{"use_intra_process_comms": publish_viridis}],
            )
        )

        if publish_viridis:
            # The HD depth is registered to rectified RGB. Resize in that same
            # optical frame for inference, preserving normalized joint coordinates.
            composable_nodes.append(
                ComposableNode(
                    namespace=f"/{ROS_NAMESPACE}/{zone_id}",
                    package="image_proc",
                    plugin="image_proc::ResizeNode",
                    name="resize_pose_color",
                    remappings=[
                        ("image/image_raw", "qhd/image_color_rect"),
                        ("resize/image_raw", "hd/pose_input/image_color_rect"),
                    ],
                    parameters=[{"scale_width": 0.5, "scale_height": 0.5}],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )
            composable_nodes.extend(
                ComposableNode(
                    namespace=f"/{ROS_NAMESPACE}/{zone_id}/{resolution}",
                    package="oasis_visualization",
                    plugin="oasis_visualization::DepthPoseRenderer",
                    name="depth_pose_renderer",
                    remappings=[("image", "image_depth_rect_viridis")],
                    parameters=[
                        {
                            "pose_image.h265.cv_bridge_target_format": "bgr8",
                            "pose_image.h264.cv_bridge_target_format": "bgr8",
                            # Buffer one 15 Hz color interval for HD inference.
                            # Keep a confirmed pose across brief misses.
                            "presentation_delay_ms": 67 if resolution == "hd" else 33,
                            "max_pose_age_ms": 300 if resolution == "hd" else 150,
                            "confirm_new_pose": resolution == "hd",
                            "pose_image.h264.max_b_frames": 0,
                            "pose_image.h264.encoder": encoder,
                            "pose_image.h264.encoder_av_options": options,
                            "pose_image.h264.vaapi_rgb_conversion": encoder
                            == "h264_vaapi",
                        }
                    ],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
                for resolution, encoder, options in (
                    (
                        "sd",
                        "libx264",
                        "preset:ultrafast,tune:zerolatency,x264-params:threads=4",
                    ),
                    # Depth 1 returns each packet before the next frame arrives
                    ("hd", "h264_vaapi", "async_depth:1"),
                )
            )

    #
    # MMC5983MA 3-axis magnetometer driver
    #

    @staticmethod
    def add_mmc5983ma_magnetometer(ld: LaunchDescription, host_id: str) -> None:
        magnetometer_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CPP_PACKAGE_NAME,
            executable="mmc5983ma_magnetometer_driver",
            name=f"mmc5983ma_magnetometer_driver_{host_id}",
            additional_env=discovery_env(host_id, DiscoveryRole.MAGNETOMETER),
            output="screen",
            parameters=[
                {"system_id": host_id},
            ],
            remappings=[
                # Topics
                ("magnetic_field", f"{host_id}/magnetic_field"),
            ],
        )
        ld.add_action(magnetometer_node)

    #
    # MPU 6050 6-DoF IMU driver
    #

    @staticmethod
    def add_mpu_6050_imu(ld: LaunchDescription, host_id: str) -> None:
        mpu_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=CPP_PACKAGE_NAME,
            executable="mpu6050_imu_driver",
            name=f"mpu6050_imu_driver_{host_id}",
            output="screen",
            parameters=[
                {"system_id": host_id},
            ],
            remappings=[
                # Topics
                ("imu", f"{host_id}/imu"),
                ("imu_calibration", f"{host_id}/imu_calibration"),
                ("imu_raw", f"{host_id}/imu_raw"),
                ("imu_temperature", f"{host_id}/imu_temperature"),
            ],
        )
        ld.add_action(mpu_node)

    #
    # ROS2 (libcamera) camera
    #

    @staticmethod
    def add_ros2_camera(
        composable_nodes: list[ComposableNode],
        zone_id: str,
        image_format: str,
        image_size: list[int],
        sensor_mode: str,
        jpeg_quality: Optional[int] = None,
        libcamera_params: Optional[dict[str, object]] = None,
        camera_frame_id: Optional[str] = None,
        rectify: bool = False,
        jpeg_backend: Optional[str] = None,
    ) -> None:
        camera_topic_prefix: str = f"/{ROS_NAMESPACE}/{zone_id}"

        publisher_qos: dict[str, Any] = {
            "publisher": {
                "history": "keep_last",
                "depth": 5,
            },
        }

        camera_parameters: dict[str, Any] = {
            "role": "video",
            "format": image_format,
            "width": image_size[0],
            "height": image_size[1],
            "sensor_mode": sensor_mode,
            "qos_overrides": {
                f"{camera_topic_prefix}/camera_info": publisher_qos,
                f"{camera_topic_prefix}/image_raw": publisher_qos,
                f"{camera_topic_prefix}/image_raw/compressed": publisher_qos,
            },
        }

        if jpeg_backend is not None:
            camera_parameters["jpeg_backend"] = jpeg_backend

        if jpeg_quality is not None:
            camera_parameters["jpeg_quality"] = jpeg_quality

        if camera_frame_id is not None:
            camera_parameters["frame_id"] = camera_frame_id

        if zone_id in ("falcon", "station"):
            # The planar encoder owns /h264 and its synchronized camera info
            camera_parameters["planar_video"] = True
            camera_parameters[f"{zone_id}.image_raw.enable_pub_plugins"] = [
                "image_transport/raw",
                "image_transport/compressed",
                "image_transport/h265",
            ]

        if libcamera_params:
            camera_parameters.update(libcamera_params)

        if zone_id == "station":
            # Match the physical cadence to the V4L2 time base.
            limits: list[int] = camera_parameters.get("FrameDurationLimits", [])
            fps: int = optics.fixed_fps(limits, sensor_mode)
            camera_parameters.update(
                h264_backend="v4l2",
                v4l2_h264_gop_size=1,
                video_fps=fps,
                video_bitrate=optics.VIDEO_BITRATE[fps],
            )
            if sensor_mode == optics.BINNED:
                # camera_ros includes the negotiated sensor and raw format
                # in NAME. A new sensor mode needs its own CameraInfo.
                camera_parameters["camera_info_url"] = (
                    "file://${ROS_HOME}/camera_info/${NAME}_t0.yaml"
                )

        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package="camera_ros",
                plugin="camera::CameraNode",
                name=f"camera_ros_{zone_id}",
                parameters=[
                    camera_parameters,
                ],
                remappings=[
                    # Topics
                    (
                        f"camera_ros_{zone_id}/camera_info",
                        f"{zone_id}/camera_info",
                    ),
                    (
                        f"camera_ros_{zone_id}/image_raw",
                        f"{zone_id}/image_raw",
                    ),
                    # TODO: Need to remap compressed image topic?
                    (
                        f"camera_ros_{zone_id}/image_raw/compressed",
                        f"{zone_id}/image_raw/compressed",
                    ),
                ],
            )
        )

        if rectify:
            composable_nodes.append(
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name=f"rectify_node_{zone_id}",
                    parameters=[
                        {"interpolation": 1},  # Linear
                    ],
                    remappings=[
                        # Topics
                        ("camera_info", f"{zone_id}/camera_info"),
                        ("image_rect", f"{zone_id}/image_rect"),
                        ("image", f"{zone_id}/image_raw"),
                    ],
                ),
            )

    #
    # Serial port scanner
    #

    @staticmethod
    def add_serial_port_scanner(ld: LaunchDescription, host_id: str) -> None:
        serial_port_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="serial_scanner",
            name=f"serial_scanner_{host_id}",
            output="screen",
            remappings=[
                # Topics
                ("serial_ports", f"{host_id}/serial_ports"),
            ],
        )
        ld.add_action(serial_port_node)

    #
    # System monitor
    #

    @staticmethod
    def add_system_monitor(ld: LaunchDescription, host_id: str) -> None:
        system_monitor_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="system_monitor",
            respawn=host_id == "station",
            respawn_delay=3.0,
            name=f"system_monitor_{host_id}",
            output="screen",
            remappings=[
                # Topics
                ("system_telemetry", f"{host_id}/system_telemetry"),
            ],
        )
        ld.add_action(system_monitor_node)

    #
    # UPS server
    #

    @staticmethod
    def add_ups_server(ld: LaunchDescription, system_id: str) -> None:
        ups_server_node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="ups_server",
            name=f"ups_server_{system_id}",
            output="screen",
            remappings=[
                ("battery", f"{system_id}/battery"),
                ("ups_command", f"{system_id}/ups_command"),
                ("ups_status", f"{system_id}/ups_status"),
            ],
        )
        ld.add_action(ups_server_node)

    #
    # USB controller current limit
    #

    @staticmethod
    def add_usbc_detector(ld: LaunchDescription, host_id: str, hostname: str) -> None:
        ld.add_action(
            Node(
                namespace=ROS_NAMESPACE,
                package=PYTHON_PACKAGE_NAME,
                executable="usbc_detector",
                name=f"usbc_detector_{host_id}",
                output="screen",
                remappings=[("usbc_current", f"{hostname}/usbc_current")],
            )
        )

    #
    # V4L2 camera
    #

    @staticmethod
    def add_v4l2_camera(
        ld: LaunchDescription,
        zone_id: str,
        video_device: str,
        image_size: list[int],
        output_encoding: str | None = None,
    ) -> None:
        video_container: ComposableNodeContainer = ComposableNodeContainer(
            namespace=ROS_NAMESPACE,
            name=f"video_container_{zone_id}",
            package="rclcpp_components",
            executable="component_container",
            output="screen",
            output_format="{line}",
            arguments=["--executor-type", "multi-threaded"],
            additional_env={
                "RCUTILS_CONSOLE_OUTPUT_FORMAT": COMPONENT_CONSOLE_OUTPUT_FORMAT,
            },
            composable_node_descriptions=[
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package="v4l2_camera",
                    plugin="v4l2_camera::V4L2Camera",
                    name=f"v4l2_camera_{zone_id}",
                    parameters=[
                        {
                            "image_size": image_size,
                            "video_device": video_device,
                            "output_encoding": output_encoding or "rgb8",
                        },
                    ],
                    remappings=[
                        # Topics
                        ("camera_info", f"{zone_id}/camera_info"),
                        ("image_raw", f"{zone_id}/image_raw"),
                        ("image_rect", f"{zone_id}/image_rect"),
                        # Services
                        (
                            f"v4l2_camera_{zone_id}/set_camera_info",
                            f"{zone_id}/set_camera_info",
                        ),
                    ],
                ),
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name=f"rectify_node_{zone_id}",
                    parameters=[
                        {"image_transport": "compressed", "interpolation": 1},  # Linear
                    ],
                    remappings=[
                        # Topics
                        ("camera_info", f"{zone_id}/camera_info"),
                        ("image_rect", f"{zone_id}/image_rect"),
                        ("image", f"{zone_id}/image_raw"),
                    ],
                ),
            ],
        )
        ld.add_action(video_container)

    #
    # WoL server
    #

    @staticmethod
    def add_wol_server(ld: LaunchDescription, system_id: str) -> None:
        wol_server_node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="wol_server",
            respawn=system_id == "station",
            respawn_delay=3.0,
            name=f"wol_server_{system_id}",
            output="screen",
            remappings=[
                # Services
                ("get_mac_address", f"{system_id}/get_mac_address"),
                ("wol", f"{system_id}/wol"),
            ],
        )
        ld.add_action(wol_server_node)  #

    #
    # ZUPT detector
    #

    @staticmethod
    def add_zupt_detector(
        composable_nodes: list[ComposableNode],
        host_id: str,
        imu_frame_id: str,
    ) -> None:
        composable_nodes.append(
            ComposableNode(
                namespace=ROS_NAMESPACE,
                package=CPP_PACKAGE_NAME,
                plugin="OASIS::ROS::ZuptDetectorNode",
                name=f"zupt_detector_{host_id}",
                parameters=[
                    {
                        "accel_enter_threshold_mps2": 0.18,
                        "accel_exit_threshold_mps2": 0.28,
                        "imu_frame_id": imu_frame_id,
                        "gyro_enter_threshold_rads": 0.06,
                        "gyro_exit_threshold_rads": 0.09,
                        "min_moving_sec": 0.01,
                        "min_stationary_sec": 0.18,
                        "moving_angular_variance_rads2": 1.0e6,
                        "moving_linear_variance_mps2": 1.0e6,
                        "stationary_angular_velocity_sigma_rads": 0.06,
                        "stationary_linear_velocity_sigma_mps": 0.06,
                    }
                ],
                remappings=[
                    ("imu", f"{host_id}/imu"),
                    ("zupt_flag", f"{host_id}/zupt_flag"),
                    ("zupt", f"{host_id}/zupt"),
                ],
            )
        )
