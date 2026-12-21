################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################
import os
from unittest.mock import patch

import pytest
from launch.launch_description import LaunchDescription

from oasis_drivers.launch.driver_descriptions import DriverDescriptions
from oasis_drivers.launch.falcon_discovery import falcon_discovery


def test_falcon_peer_scopes() -> None:
    env: dict[str, str] = {"ROS_STATIC_PEERS": "inherited"}
    with patch.dict(os.environ, env, clear=True), patch(
        "socket.gethostbyname", side_effect=lambda name: name
    ), patch("oasis_drivers.launch.driver_descriptions.Node") as node, patch(
        "oasis_drivers.launch.driver_descriptions.ComposableNodeContainer"
    ) as container:
        ld: LaunchDescription = LaunchDescription()
        DriverDescriptions.add_driver_components(ld, "falcon", [object()])
        assert (
            container.call_args.kwargs["additional_env"]["ROS_STATIC_PEERS"]
            == "megapegasus.local;door.local"
        )
        DriverDescriptions.add_driver_components(
            ld, "falcon", [object()], container_name="camera_container_falcon"
        )
        assert (
            container.call_args.kwargs["additional_env"]["ROS_STATIC_PEERS"]
            == "precision.local"
        )
        DriverDescriptions.add_mmc5983ma_magnetometer(ld, "falcon")
        assert node.call_args.kwargs["additional_env"] == {
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "ROS_STATIC_PEERS": "",
        }
        DriverDescriptions.add_agent_monitor(ld, "falcon")
        assert (
            node.call_args.kwargs["additional_env"]["ROS_STATIC_PEERS"] == "door.local"
        )
        DriverDescriptions.add_system_monitor(ld, "falcon")
        assert not node.call_args.kwargs.get("additional_env")
        assert os.environ["ROS_STATIC_PEERS"] == "inherited"


def test_unavailable_display_falls_back_to_inherited_graph() -> None:
    with patch.dict(os.environ, {}, clear=True), patch(
        "socket.gethostbyname", side_effect=["192.0.2.1", OSError("offline")]
    ):
        assert falcon_discovery("falcon", "megapegasus.local", "door.local") == {}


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
    with patch.dict(os.environ, env, clear=True), patch(
        "socket.gethostbyname"
    ) as resolve:
        assert falcon_discovery(host, "door.local") == {}
        resolve.assert_not_called()
