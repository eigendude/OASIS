################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import os
import sys

from launch.launch_description import LaunchDescription
from launch_ros.descriptions import ComposableNode

from oasis_drivers.hardware.config import AhrsConfig
from oasis_drivers.hardware.config import CameraConfig
from oasis_drivers.hardware.config import CameraImplementation
from oasis_drivers.hardware.config import HostHardwareConfig
from oasis_drivers.hardware.config import MCUConfig
from oasis_drivers.hardware.config import MCUImplementation
from oasis_drivers.launch.driver_descriptions import DriverDescriptions as Drivers
from oasis_drivers.launch.mcu_descriptions import MCUDescriptions as MCU
from oasis_drivers.ros.discovery import DiscoveryRole
from oasis_home.utils.smarthome_config import SmarthomeConfig


class DriverNodes:
    @staticmethod
    def add_cameras(
        ld: LaunchDescription, config: SmarthomeConfig, hardware: HostHardwareConfig
    ) -> None:
        camera_composable_nodes: list[ComposableNode] = []
        if config.ZONE_ID in config.CAMERA_ZONES:
            for camera in hardware.cameras:
                # The perception service owns the Kinect and its consumers together
                if camera.implementation is CameraImplementation.KINECT_V2:
                    continue
                DriverNodes.add_camera(
                    ld,
                    camera_composable_nodes,
                    camera,
                    config.ZONE_ID,
                    config.KINECT_V2_ZONE_ID,
                )

        Drivers.add_driver_components(
            ld,
            config.HOST_ID,
            camera_composable_nodes,
            log_level="info",
            container_role=DiscoveryRole.CAMERA,
        )

    @staticmethod
    def add_camera(
        ld: LaunchDescription,
        camera_composable_nodes: list[ComposableNode],
        camera: CameraConfig,
        zone_id: str,
        kinect_v2_zone_id: str,
    ) -> None:
        """Add launch actions for an enabled camera"""

        if not camera.enabled:
            return

        if camera.implementation is CameraImplementation.AVFOUNDATION:
            if sys.platform != "darwin":
                raise RuntimeError("The AVFoundation camera requires macOS")
            Drivers.add_avfoundation_camera(ld, zone_id, camera)
        elif camera.implementation is CameraImplementation.LIBCAMERA:
            if camera.image_format is None or camera.sensor_mode is None:
                raise ValueError("libcamera format and sensor mode are required")

            libcamera_parameters: dict[str, object] | None = None
            if camera.libcamera is not None:
                libcamera_parameters = camera.libcamera.as_parameters()

            Drivers.add_ros2_camera(
                camera_composable_nodes,
                zone_id,
                camera.image_format,
                camera.image_size_list(),
                camera.sensor_mode,
                jpeg_quality=camera.jpeg_quality,
                jpeg_backend=camera.jpeg_backend,
                camera_frame_id=camera.camera_frame_id,
                libcamera_params=libcamera_parameters,
            )
        elif camera.implementation is CameraImplementation.V4L2:
            if camera.video_device is None:
                raise ValueError("V4L2 video device is required")

            Drivers.add_v4l2_camera(
                ld,
                zone_id,
                camera.video_device,
                camera.image_size_list(),
                output_encoding=camera.image_format,
            )
        elif camera.implementation is CameraImplementation.KINECT_V2:
            Drivers.add_kinect_v2(
                camera_composable_nodes,
                kinect_v2_zone_id,
                publish_viridis=camera.publish_viridis,
                publish_native_color=camera.publish_native_color,
            )

    @staticmethod
    def add_ahrs(
        ld: LaunchDescription,
        composable_nodes: list[ComposableNode],
        host_id: str,
        ahrs: AhrsConfig,
    ) -> None:
        """Add the configured AHRS hardware as one cohesive unit"""

        Drivers.add_bno086_imu(
            composable_nodes,
            host_id,
            ahrs.imu.interrupt_gpio,
        )
        Drivers.add_ahrs_node(composable_nodes, host_id, ahrs.mounting)
        if ahrs.enable_zupt:
            Drivers.add_zupt_detector(
                composable_nodes, host_id, ahrs.mounting.child_frame_id
            )
        if ahrs.enable_magnetometer:
            Drivers.add_mmc5983ma_magnetometer(ld, host_id)

    @staticmethod
    def add_mcu(
        ld: LaunchDescription,
        host_id: str,
        mcu: MCUConfig,
    ) -> None:
        """Add the configured serial microcontroller bridge"""

        # The retained Uno is launched directly by systemd to inherit fd 3.
        if host_id == "falcon" and os.getenv("OASIS_FALCON_UNO") == "external":
            return
        if mcu.implementation is MCUImplementation.FIRMATA:
            MCU.add_firmata_bridge(
                ld,
                host_id,
                mcu.node_name,
                mcu.serial_port,
            )
        elif mcu.implementation is MCUImplementation.TELEMETRIX:
            MCU.add_telemetrix_bridge(
                ld,
                host_id,
                mcu.node_name,
                mcu.serial_port,
                mcu.reset_pwm_pin,
                mcu.baud_rate,
                mcu.wifi_port,
            )
