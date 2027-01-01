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

import os
import runpy
import sys
from collections.abc import Callable
from collections.abc import Mapping
from pathlib import Path
from typing import Any
from unittest.mock import Mock
from unittest.mock import patch

import pytest
from launch.launch_context import LaunchContext
from launch.launch_description import LaunchDescription

from oasis_drivers.hardware.config import CameraConfig
from oasis_drivers.hardware.config import CameraImplementation
from oasis_drivers.hardware.config import HostHardwareConfig
from oasis_drivers.hardware.config import MCUImplementation
from oasis_drivers.hardware.hosts import get_host_hardware_config
from oasis_drivers.launch.driver_descriptions import DriverDescriptions
from oasis_drivers.launch.driver_nodes import DriverNodes
from oasis_home.utils.smarthome_config import SmarthomeConfig
from oasis_home.utils.smarthome_config import normalize_hostname


@pytest.fixture(autouse=True)
def _offline_launch(monkeypatch: pytest.MonkeyPatch) -> None:
    """Describe hardware without waiting for a live network or installed XML."""
    monkeypatch.setenv("FASTDDS_DEFAULT_PROFILES_FILE", "/test/offline.xml")


def test_falcon_hardware_preserves_camera_and_ahrs_configuration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("OASIS_BNO086_LAUNCH_PREFIX", "chrt --fifo 50")

    hardware: HostHardwareConfig = get_host_hardware_config("falcon", "falcon_zone")

    assert len(hardware.cameras) == 1
    camera: CameraConfig = hardware.cameras[0]
    assert camera.implementation is CameraImplementation.LIBCAMERA
    assert camera.image_format == "YUV420"
    assert camera.image_size == (1920, 1080)
    assert camera.sensor_mode == "2304:1296"
    assert camera.jpeg_backend is None
    assert camera.jpeg_quality == 60
    assert camera.camera_frame_id == "camera_link"
    assert camera.libcamera is not None
    assert camera.libcamera.as_parameters() == {
        "AeEnable": False,
        "ExposureTime": 8000,
        "ExposureTimeMode": 1,
        "FrameDurationLimits": [66667, 66667],
    }

    assert hardware.ahrs is not None
    assert hardware.ahrs.imu.interrupt_gpio == 23
    assert hardware.ahrs.mounting.parent_frame_id == "base_link"
    assert hardware.ahrs.mounting.child_frame_id == "imu_link"
    assert hardware.ahrs.mounting.calibration_duration_sec == 2.0
    assert hardware.ahrs.mounting.stationary_angular_speed_threshold_rads == 0.35
    assert hardware.ahrs.mounting.min_sample_count == 10
    assert hardware.ahrs.enable_zupt is True
    assert hardware.ahrs.enable_magnetometer is True
    assert hardware.ahrs.launch_prefix == "chrt --fifo 50"

    assert hardware.mcu is not None
    assert hardware.mcu.node_name == "engineer"
    assert hardware.mcu.baud_rate == 115200
    assert hardware.mcu.implementation is MCUImplementation.TELEMETRIX
    assert hardware.mcu.serial_port == "/dev/ttyACM0"


@pytest.mark.parametrize("host_id", ["bar", "kitchen"])
def test_v4l2_hosts_use_the_default_video_device(host_id: str) -> None:
    hardware: HostHardwareConfig = get_host_hardware_config(host_id, f"{host_id}_zone")

    assert len(hardware.cameras) == 1
    camera: CameraConfig = hardware.cameras[0]
    assert camera.implementation is CameraImplementation.V4L2
    assert camera.image_format == ("bgr8" if host_id == "bar" else None)
    assert camera.video_device == "/dev/video0"
    assert camera.image_size == (640, 480)


@pytest.mark.parametrize(
    ("hostname", "camera_zones"),
    [("bar", []), ("cinder", []), ("station", [])],
)
def test_driver_launch_respects_camera_zones(
    monkeypatch: pytest.MonkeyPatch, hostname: str, camera_zones: list[str]
) -> None:
    monkeypatch.setattr(SmarthomeConfig, "HOSTNAME", hostname)
    add_camera: Mock = Mock()
    monkeypatch.setattr(DriverNodes, "add_camera", add_camera)
    launch_path: Path = Path(__file__).parents[1] / "launch" / "drivers_launch.py"
    generate: Callable[[], LaunchDescription] = runpy.run_path(str(launch_path))[
        "generate_launch_description"
    ]

    generate()

    assert [call.args[3] for call in add_camera.call_args_list] == camera_zones


@pytest.mark.parametrize("role", ["camera", "bridge", "unknown"])
def test_station_driver_ownership(monkeypatch: pytest.MonkeyPatch, role: str) -> None:
    monkeypatch.setattr(SmarthomeConfig, "HOSTNAME", "station")
    monkeypatch.setenv("OASIS_STATION_DRIVER", role)
    monkeypatch.setenv("WATCHDOG_USEC", "45000000")
    launch: Path = Path(__file__).parents[1] / "launch"
    with (
        patch("launch.actions.ExecuteProcess", create=True) as monitor,
        patch.object(DriverNodes, "add_mcu") as mcu,
        patch.object(DriverNodes, "add_camera") as camera,
    ):
        runpy.run_path(str(launch / "drivers_launch.py"))[
            "generate_launch_description"
        ]()
        mcu.assert_not_called()
        camera.assert_not_called()
        generate: Callable[[], LaunchDescription] = runpy.run_path(
            str(launch / "station_launch.py")
        )["generate_launch_description"]
        if role == "unknown":
            with pytest.raises(ValueError):
                generate()
        else:
            generate()
        assert mcu.call_count == int(role == "bridge")
        assert camera.call_count == int(role == "camera")
        assert monitor.call_count == int(role == "camera")
        monkeypatch.setattr(SmarthomeConfig, "HOSTNAME", "bar")
        with pytest.raises(RuntimeError):
            generate()


def test_nas_has_kinect_v2_camera_without_storing_deployment_zone() -> None:
    hardware: HostHardwareConfig = get_host_hardware_config(
        "nas", "logical_kinect_zone"
    )

    assert len(hardware.cameras) == 1
    assert hardware.cameras[0].implementation is CameraImplementation.KINECT_V2


def test_station_requests_v4l2_jpeg_for_the_imx219() -> None:
    hardware: HostHardwareConfig = get_host_hardware_config("station", "station")
    (camera,) = hardware.cameras
    assert camera.implementation is CameraImplementation.LIBCAMERA
    assert camera.jpeg_backend == "v4l2"
    assert camera.image_format == "YUV420"
    assert camera.image_size == (640, 480)
    assert camera.sensor_mode == "3280:2464"


@pytest.mark.parametrize("fps", [15, 20, 30])
def test_station_camera_launch(fps: int, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("OASIS_STATION_CAMERA_FPS", str(fps))
    camera: CameraConfig = get_host_hardware_config("station", "station").cameras[0]
    with patch("oasis_drivers.launch.driver_descriptions.ComposableNode") as node:
        DriverNodes.add_camera(LaunchDescription(), [], camera, "station", "hallway")
    params: dict[str, Any] = node.call_args.kwargs["parameters"][0]
    assert params["sensor_mode"] == ("1640:1232" if fps == 30 else "3280:2464")
    assert params["FrameDurationLimits"] == [round(1_000_000 / fps)] * 2
    assert params["video_fps"] == fps
    assert params["video_bitrate"] == (6_000_000 if fps == 15 else 8_000_000)
    assert params["v4l2_h264_gop_size"] == 1
    assert params["h264_backend"] == "v4l2" and params["planar_video"]
    assert (params["width"], params["height"], params["format"]) == (640, 480, "YUV420")
    assert params["ExposureTimeMode"] == 1 and params["ExposureTime"] == 8000
    if fps == 30:
        assert "${NAME}_t0.yaml" in params["camera_info_url"]
        assert params["frame_id"] == "camera"


def test_unknown_station_mode(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("OASIS_STATION_CAMERA_FPS", "60")
    with pytest.raises(ValueError, match="Unsupported Station"):
        get_host_hardware_config("station", "station")


def test_station_power_meter_parameters_preserve_driver_values() -> None:
    hardware: HostHardwareConfig = get_host_hardware_config("airlab", "airlab_zone")

    assert hardware.ssd1305_display is not None
    assert hardware.ssd1305_display.as_parameters() == {
        "i2c_device": "/dev/i2c-1",
        "i2c_address": 0x3C,
        "width": 128,
        "height": 32,
        "column_offset": 4,
        "contrast": 0xFF,
        "threshold": 127,
        "invert_pixels": False,
        "rotation": 0,
        "update_rate_hz": 45.0,
        "reconnect_interval_sec": 1.0,
        "display_power_settle_sec": 0.25,
        "display_state_refresh_interval_sec": 30.0,
        "enabled": True,
        "blank_on_shutdown": True,
        "reject_wrong_dimensions": True,
        "clip_wrong_dimensions": False,
        "enable_partial_updates": True,
    }

    hardware = get_host_hardware_config("station", "airlab_zone")
    assert hardware.power_meter is not None
    assert hardware.power_meter.power_meter_ids == (
        "power_meter_0",
        "power_meter_1",
    )
    assert hardware.power_meter.as_parameters() == {
        "publish_rate_hz": 30.0,
        "mux_address": 0x70,
        "power_meter_address": 0x60,
        "power_meter_ids": ["power_meter_0", "power_meter_1"],
        "current_sense_range_amps": 30.0,
        "voltage_divider_resistance_ohms": 2_000_000.0,
        "voltage_sense_resistance_ohms": 8_200.0,
        "expected_crs_sns": 4,
        "disconnect_after_failures": 9,
        "expected_inventory": [
            1,
            30,
            0x0023E021,
            0x01FE0000,
            0x0008C000,
            0x00082000,
            0x01FFC1FF,
            6,
            30,
            0x00245015,
            0,
            0x0008C000,
            0x00082000,
            0x01FFC1FF,
        ],
        "filter_length": 3,
        "rms_sample_count": 1023,
    }


def test_raw_abn_hostname_resolves_to_airlab_display(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    normalized_hostname: str = normalize_hostname("ABN-007000")
    assert normalized_hostname == "abn_007000"

    monkeypatch.setattr(SmarthomeConfig, "HOSTNAME", normalized_hostname)
    config: SmarthomeConfig = SmarthomeConfig()
    assert config.HOST_ID == "airlab"

    hardware: HostHardwareConfig = get_host_hardware_config(
        config.HOST_ID,
        config.ZONE_ID,
    )
    assert hardware.ssd1305_display is not None
    assert hardware.ssd1305_display.i2c_device == "/dev/i2c-1"
    assert hardware.ssd1305_display.i2c_address == 0x3C


@pytest.mark.parametrize(
    "hostname",
    [
        "Office-MacBook-Pro",
        "Office-MacBook-Pro.local",
        "Office-MacBook-Pro.LOCAL.",
    ],
)
def test_normalize_macbook_hostname(hostname: str) -> None:
    assert normalize_hostname(hostname) == "office_macbook_pro"


def test_door_uses_only_the_lab_uno() -> None:
    hardware: HostHardwareConfig = get_host_hardware_config("door", "zone")

    assert hardware.cameras == ()
    assert hardware.ahrs is None
    assert hardware.power_meter is None
    assert hardware.mcu is not None
    assert hardware.mcu.implementation is MCUImplementation.TELEMETRIX
    assert hardware.mcu.node_name == "lab"
    assert hardware.mcu.baud_rate == 9600
    assert hardware.mcu.wifi_port == 31335
    assert hardware.mcu.serial_port == (
        "/dev/serial/by-id/usb-ATMEL_mEDBG_CMSIS-DAP_FAB7FF60FC852AF484FD-if01"
    )
    assert hardware.mcu.reset_pwm_pin == -1

    with patch("oasis_drivers.launch.mcu_descriptions.Node") as node:
        DriverNodes.add_mcu(LaunchDescription(), "door", hardware.mcu)
    options: Mapping[str, Any] = node.call_args.kwargs
    assert options["name"] == "lab_bridge_door"
    assert options["parameters"] == [
        {
            "com_port": hardware.mcu.serial_port,
            "baud_rate": 9600,
            "wifi_port": 31335,
            "ping_timeout_s": 1.5,
            "reset_pwm_pin": -1,
        }
    ]
    assert ("mcu_telemetry", "lab/system_telemetry") in options["remappings"]


def test_unknown_host_has_no_driver_hardware() -> None:
    hardware: HostHardwareConfig = get_host_hardware_config("unknown", "zone")

    assert hardware.cameras == ()
    assert hardware.ahrs is None
    assert hardware.mcu is None
    assert hardware.power_meter is None


def test_satellite_uses_its_own_camera_without_desk_audio(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(SmarthomeConfig, "HOSTNAME", "satellite")
    config: SmarthomeConfig = SmarthomeConfig()
    assert config.ZONE_ID == "satellite"
    assert config.ZONE_ID in config.CAMERA_ZONES
    assert config.get_camera_driver(config.HOST_ID) == "avfoundation"
    hardware: HostHardwareConfig = get_host_hardware_config(
        config.HOST_ID, config.ZONE_ID
    )
    assert hardware.microphone_card is None
    assert len(hardware.cameras) == 1
    camera: CameraConfig = hardware.cameras[0]
    assert camera.implementation is CameraImplementation.AVFOUNDATION
    assert camera.image_size == (1280, 720)
    assert camera.camera_frame_id == "satellite_camera_optical_frame"
    assert camera.avfoundation is not None
    assert camera.avfoundation.calibration_name == "satellite"
    prefix: str = "oasis_drivers.launch.driver_descriptions"
    with (
        patch(f"{prefix}.HOST_ID", config.HOST_ID),
        patch(f"{prefix}.get_package_share_directory") as find_share,
        patch(f"{prefix}.ComposableNode") as component,
        patch(f"{prefix}.ComposableNodeContainer"),
    ):
        DriverDescriptions.add_avfoundation_camera(
            LaunchDescription(), config.ZONE_ID, camera
        )
    find_share.assert_not_called()
    assert "desk_survey" not in component.call_args.kwargs["parameters"][0]


@pytest.mark.parametrize("has_survey", [True, False])
def test_macbook_alias_hosts_one_camera_in_perception_container(
    monkeypatch: pytest.MonkeyPatch,
    has_survey: bool,
) -> None:
    monkeypatch.setattr(
        SmarthomeConfig, "HOSTNAME", normalize_hostname("Office-MacBook-Pro.local")
    )
    monkeypatch.setattr("sys.platform", "darwin")
    config: SmarthomeConfig = SmarthomeConfig()
    assert config.HOST_ID == "macbook"
    assert config.ZONE_ID == "desk"
    assert config.get_camera_driver(config.HOST_ID) == "avfoundation"
    assert config.ZONE_ID in config.CAMERA_ZONES
    launch_path: Path = Path(__file__).parents[1] / "launch" / "drivers_launch.py"
    generate: Callable[[], LaunchDescription] = runpy.run_path(str(launch_path))[
        "generate_launch_description"
    ]
    prefix: str = "oasis_drivers.launch.driver_descriptions"
    with (
        patch(
            f"{prefix}.get_package_share_directory",
            return_value="/install/share/oasis_visualization",
            side_effect=(None if has_survey else KeyError("oasis_visualization")),
        ) as find_share,
        patch(f"{prefix}.HOST_ID", config.HOST_ID),
        patch(f"{prefix}.Node") as standalone,
        patch(f"{prefix}.ComposableNode") as component,
        patch(f"{prefix}.ComposableNodeContainer") as container,
    ):
        generate()

    assert all(
        call.kwargs["executable"] != "avfoundation_camera"
        for call in standalone.call_args_list
    )
    for executable in ("room_observer", "microphone"):
        launches: list[Mapping[str, Any]] = [
            item.kwargs
            for item in standalone.call_args_list
            if item.kwargs["executable"] == executable
        ]
        assert len(launches) == 1 and launches[0]["respawn"]
        if executable == "microphone":
            assert launches[0]["parameters"][0]["card"] == "CoreAudio:MacBook"
            assert launches[0]["remappings"] == [("microphone", "desk/microphone")]
        else:
            assert launches[0]["arguments"][0] == "macbook"
    container.assert_called_once()
    host: Mapping[str, Any] = container.call_args.kwargs
    assert host["namespace"] == "oasis"
    assert host["name"] == "perception_container_macbook"
    assert host["executable"] == "avfoundation_camera"
    assert host["arguments"] == ["--container"]
    assert host["composable_node_descriptions"] == [component.return_value]
    component.assert_called_once()
    camera: Mapping[str, Any] = component.call_args.kwargs
    assert camera["namespace"] == "/oasis/desk"
    assert camera["plugin"] == "OASIS::ROS::AvFoundationCameraComponent"
    assert camera["extra_arguments"] == [{"use_intra_process_comms": True}]
    params: dict[str, Any] = camera["parameters"][0]
    assert (params["width"], params["height"], params["fps"]) == (1920, 1080, 15)
    assert params["device_uid"] == ""
    assert params["frame_id"] == "desk_camera_optical_frame"
    assert params["image_raw.compressed.jpeg_quality"] == 80
    find_share.assert_not_called()
    assert "desk_survey" not in params
    assert params["native_hevc_bit_rate"] == 150_000_000
    assert params["image_raw.enable_pub_plugins"] == [
        "image_transport/raw",
        "image_transport/compressed",
    ]


def test_avfoundation_selection_on_linux_explains_platform_requirement(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr("sys.platform", "linux")
    hardware: HostHardwareConfig = get_host_hardware_config("macbook", "office")
    with pytest.raises(RuntimeError, match="requires macOS"):
        DriverNodes.add_camera(
            LaunchDescription(), [], hardware.cameras[0], "office", "hallway"
        )


@pytest.mark.parametrize("fail", [False, True])
def test_local_loader_restores_child_discovery(
    monkeypatch: pytest.MonkeyPatch, fail: bool
) -> None:
    from oasis_drivers.launch.station_loader import local_loader

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    monkeypatch.setenv("ROS_STATIC_PEERS", "peer")
    context: LaunchContext = LaunchContext()

    def initialize(ctx: LaunchContext) -> None:
        assert ctx is context
        assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        assert "ROS_STATIC_PEERS" not in os.environ
        if fail:
            raise RuntimeError("loader failed")

    adapter: Mock = Mock()
    adapter.get_ros_node.side_effect = initialize
    monkeypatch.setitem(sys.modules, "launch_ros.ros_adapters", adapter)
    if fail:
        with pytest.raises(RuntimeError, match="loader failed"):
            local_loader(context)
    else:
        local_loader(context)
    adapter.get_ros_node.assert_called_once_with(context)
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "SUBNET"
    assert os.environ["ROS_STATIC_PEERS"] == "peer"


def test_mac_sensor_discovery_preserves_camera_identity() -> None:
    desk: HostHardwareConfig = get_host_hardware_config("macbook", "desk")
    sat: HostHardwareConfig = get_host_hardware_config("satellite", "satellite")
    studio: HostHardwareConfig = get_host_hardware_config("datacenter", "datacenter")
    assert desk.mac_sensors and sat.mac_sensors and studio.mac_sensors
    assert not studio.cameras
    assert desk.cameras[0].camera_frame_id == "desk_camera_optical_frame"
    assert sat.cameras[0].camera_frame_id == "satellite_camera_optical_frame"
    assert not get_host_hardware_config("unknown", "desk").mac_sensors
