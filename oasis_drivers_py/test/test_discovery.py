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
import runpy
from collections.abc import Callable
from pathlib import Path
from typing import Any
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.launch.station_loader import local_loader
from oasis_drivers.ros.discovery import DiscoveryRole
from oasis_drivers.ros.discovery import discovery_env
from oasis_drivers.ros.discovery import use_local_discovery
from oasis_home.utils.smarthome_config import SmarthomeConfig


def driver_actions(hostname: str) -> list[dict[str, Any]]:
    """Collect launch arguments without starting processes or probing the LAN."""
    path: Path = Path(__file__).parents[1] / "launch" / "drivers_launch.py"
    env: dict[str, str] = {
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
        "ROS_DISCOVERY_SERVER": "",
        "ROS2_EASY_MODE": "",
        "OASIS_FALCON_UNO": "",
        "FASTDDS_DEFAULT_PROFILES_FILE": "/test/fastdds.xml",
    }
    with (
        patch.dict(os.environ, env),
        patch.object(SmarthomeConfig, "HOSTNAME", hostname),
        patch("launch.actions.OpaqueFunction", side_effect=dict),
        patch("launch_ros.actions.Node", side_effect=dict),
        patch("oasis_drivers.launch.driver_descriptions.Node", side_effect=dict),
        patch(
            "oasis_drivers.launch.driver_descriptions.ComposableNodeContainer",
            side_effect=dict,
        ),
        patch("oasis_drivers.launch.mcu_descriptions.Node", side_effect=dict),
        patch.object(LaunchDescription, "add_action") as add_action,
    ):
        generate: Callable[[], LaunchDescription] = runpy.run_path(str(path))[
            "generate_launch_description"
        ]
        generate()
        return [call.args[0] for call in add_action.call_args_list]


@pytest.mark.parametrize("platform,expected", [("darwin", 1), ("linux", 0)])
def test_native_gpu_publisher(platform: str, expected: int) -> None:
    with patch("sys.platform", platform):
        actions: list[dict[str, Any]] = driver_actions("datacenter")
    assert sum(a.get("name") == "gpu_monitor_datacenter" for a in actions) == expected


def test_falcon_peer_scopes() -> None:
    addresses: dict[str, str] = {
        "megapegasus.local": "192.0.2.2",
        "door.local": "192.0.2.1",
        "precision.local": "192.0.2.3",
    }
    with (
        patch.dict(os.environ, {"ROS_STATIC_PEERS": "inherited"}),
        patch("socket.gethostbyname", side_effect=addresses.__getitem__),
    ):
        actions: list[dict[str, Any]] = driver_actions("falcon")
        assert actions[0]["function"] is local_loader
        children: dict[str, dict[str, str]] = {
            action["name"]: action.get("additional_env", {}) for action in actions[1:]
        }
        assert (
            children["driver_container_falcon"]["ROS_STATIC_PEERS"]
            == "192.0.2.2;192.0.2.1"
        )
        assert children["camera_container_falcon"]["ROS_STATIC_PEERS"] == "192.0.2.3"
        assert children["mmc5983ma_magnetometer_driver_falcon"] == {
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "ROS_STATIC_PEERS": "",
        }
        assert children["agent_monitor_falcon"]["ROS_STATIC_PEERS"] == "192.0.2.1"
        assert not children["system_monitor_falcon"]
        assert not children["engineer_bridge_falcon"]
        assert os.environ["ROS_STATIC_PEERS"] == "inherited"


def test_station_only_scopes_the_loader_in_the_base_launch() -> None:
    with patch("socket.gethostbyname") as resolve:
        actions: list[dict[str, Any]] = driver_actions("station")
        assert actions[0]["function"] is local_loader
        for action in actions[1:]:
            env: dict[str, str] = action.get("additional_env", {})
            assert "ROS_STATIC_PEERS" not in env
            assert "ROS_AUTOMATIC_DISCOVERY_RANGE" not in env
        assert all("function" not in action for action in driver_actions("precision"))
        resolve.assert_not_called()


def test_unavailable_display_falls_back_to_inherited_graph() -> None:
    with (
        patch.dict(os.environ, {}, clear=True),
        patch("socket.gethostbyname", side_effect=["192.0.2.1", OSError("offline")]),
    ):
        assert discovery_env("falcon", DiscoveryRole.DRIVER) == {}


@pytest.mark.parametrize(
    "host,env",
    [
        ("station", {}),
        ("falcon", {"ROS_DISCOVERY_SERVER": "test:11811"}),
        ("falcon", {"ROS2_EASY_MODE": "test"}),
        ("falcon", {"ROS_AUTOMATIC_DISCOVERY_RANGE": "OFF"}),
        ("falcon", {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}),
    ],
)
def test_leave_operator_discovery_intact(host: str, env: dict[str, str]) -> None:
    with (
        patch.dict(os.environ, env, clear=True),
        patch("socket.gethostbyname") as resolve,
    ):
        assert discovery_env(host, DiscoveryRole.AGENT_MONITOR) == {}
        resolve.assert_not_called()


def test_other_hosts_inherit_discovery_without_lookups() -> None:
    with (
        patch.dict(os.environ, {}, clear=True),
        patch("socket.gethostbyname") as resolve,
    ):
        for host in ("station", "vision", "unconfigured"):
            for role in DiscoveryRole:
                assert discovery_env(host, role) == {}
        resolve.assert_not_called()


def test_local_camera_reader_clears_inherited_peers() -> None:
    with patch.dict(os.environ, {"ROS_STATIC_PEERS": "inherited"}, clear=True):
        use_local_discovery()
        assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        assert "ROS_STATIC_PEERS" not in os.environ


def test_shared_monitor_scope_and_names() -> None:
    with patch.dict(os.environ, {"OASIS_STATION_SHARED_MONITORS": "1"}):
        actions: list[dict[str, Any]] = driver_actions("station")
        monitors: list[dict[str, Any]] = [
            a
            for a in actions
            if a.get("executable") in ("system_monitor", "agent_monitor")
        ]
        assert len(monitors) == 1
        shared: dict[str, Any] = monitors[0]
        assert shared["executable"] == "system_monitor"
        assert shared["arguments"] == ["--with-agent-monitor"]
        assert "name" not in shared and shared["respawn"]
        assert dict(shared["remappings"]) == {
            "agent_monitor:__node": "agent_monitor_station",
            "system_monitor:__node": "system_monitor_station",
            "agents/activity": "station/agents/activity",
            "system_telemetry": "station/system_telemetry",
        }
        with patch(
            "oasis_drivers.launch.driver_descriptions.discovery_env",
            return_value={"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"},
        ):
            assert any(
                a.get("executable") == "agent_monitor"
                for a in driver_actions("station")
            )
    with patch.dict(os.environ, {"OASIS_STATION_SHARED_MONITORS": "0"}):
        assert any(
            a.get("executable") == "agent_monitor" for a in driver_actions("station")
        )
