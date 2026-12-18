################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Tests for OASIS control launch descriptions."""

from __future__ import annotations

from typing import Any

from launch.launch_description import LaunchDescription

from oasis_control.hardware.config import HostHardwareConfig
from oasis_control.hardware.config import MCUManagerConfig
from oasis_control.hardware.hosts import get_host_hardware_config
from oasis_control.launch.control_descriptions import ControlDescriptions


def test_conductor_measurement_remappings_resolve_under_oasis_station() -> None:
    launch_description: LaunchDescription = LaunchDescription()
    hardware: HostHardwareConfig = get_host_hardware_config(
        "station",
        "station_zone",
    )
    mcu_manager: MCUManagerConfig | None = hardware.mcu_manager
    assert mcu_manager is not None

    ControlDescriptions.add_conductor_manager(
        launch_description,
        host_id="station",
        mcu_node="conductor",
        wol_server_id="station",
        input_provider="station",
        camera_zone="station",
        motor_voltage_reversed=mcu_manager.motor_voltage_reversed,
    )

    launch_description_any: Any = launch_description
    conductor_node: Any = launch_description_any.actions[0]
    remappings: dict[str, str] = dict(conductor_node.kwargs["remappings"])
    namespace: str = conductor_node.kwargs["namespace"]
    parameters: list[dict[str, bool]] = conductor_node.kwargs["parameters"]

    assert parameters == [{"motor_voltage_reversed": True}]
    assert f"/{namespace}/{remappings['supply_voltage']}" == (
        "/oasis/station/supply_voltage"
    )
    for name in (
        "traction_command",
        "traction_event",
        "traction_status",
        "engage_estop",
    ):
        assert remappings[name] == f"station/{name}"
    assert remappings["traction_state"] == "station/traction_state"
    assert f"/{namespace}/{remappings['traction_voltage']}" == (
        "/oasis/station/traction_voltage"
    )
    assert f"/{namespace}/{remappings['traction_power']}" == (
        "/oasis/station/traction_power"
    )
    assert f"/{namespace}/{remappings['power_meter_0']}" == (
        "/oasis/station/power/power_meter_0"
    )
    assert f"/{namespace}/{remappings['power_meter_1']}" == (
        "/oasis/station/power/power_meter_1"
    )


def test_train_hud_manager_remappings_resolve_for_ocean_platform() -> None:
    launch_description: LaunchDescription = LaunchDescription()

    ControlDescriptions.add_train_hud_manager(
        launch_description,
        host_id="oceanplatform",
        input_provider="megapegasus",
    )

    launch_description_any: Any = launch_description
    controller_node: Any = launch_description_any.actions[0]
    remappings: dict[str, str] = dict(controller_node.kwargs["remappings"])
    namespace: str = controller_node.kwargs["namespace"]
    arguments: list[str] = controller_node.kwargs["arguments"]

    assert arguments == [
        "--ros-args",
        "--log-level",
        "oasis.train_hud_manager_oceanplatform:=debug",
    ]
    assert f"/{namespace}/{remappings['input']}" == ("/oasis/megapegasus/input")
    assert f"/{namespace}/{remappings['show_slam']}" == (
        "/oasis/oceanplatform/show_slam"
    )


def test_estop_launch_uses_only_airlab_leds_and_ir_topic() -> None:
    ld: LaunchDescription = LaunchDescription()
    hardware: HostHardwareConfig = get_host_hardware_config("airlab", "airlab")
    assert hardware.estop_panel is not None
    assert hardware.estop_panel.pair_gpios == (27, 24, 17)
    ControlDescriptions.add_estop_visualizer(ld, "airlab", hardware.estop_panel)

    launch: Any = ld
    node: Any = launch.actions[0]
    assert node.kwargs["package"] == "oasis_visualization"
    assert node.kwargs["executable"] == "estop_visualizer"
    assert node.kwargs["namespace"] == "oasis"
    assert ("ir_volts", "airlab/ir_volts") in node.kwargs["remappings"]
    assert node.kwargs["parameters"] == [
        {
            "mode": "helipad",
            "verified_gpios": [27, 24, 17],
            "mapped_gpios": [27, 24, 17],
            "press_volts": 1.8,
            "release_volts": 2.1,
            "debounce_ms": 40,
        }
    ]
    host: str
    for host in ("station", "falcon", "unknown"):
        assert get_host_hardware_config(host, "airlab").estop_panel is None
