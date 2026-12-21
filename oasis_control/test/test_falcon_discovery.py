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

from launch.launch_description import LaunchDescription

from oasis_control.launch.control_descriptions import ControlDescriptions


def test_falcon_control_discovery() -> None:
    with patch.dict(os.environ, {}, clear=True), patch(
        "socket.gethostbyname", side_effect=lambda name: name
    ), patch("oasis_control.launch.control_descriptions.Node") as node:
        ld: LaunchDescription = LaunchDescription()
        ControlDescriptions.add_cockpit_visualizer(ld, "falcon")
        assert node.call_args.kwargs["additional_env"]["ROS_STATIC_PEERS"] == ""
        ControlDescriptions.add_ahrs_speedometer(ld, "falcon")
        assert (
            node.call_args.kwargs["additional_env"]["ROS_STATIC_PEERS"]
            == "megapegasus.local;door.local"
        )
        ControlDescriptions.add_engineer_manager(ld, "falcon", "engineer", "station")
        assert (
            node.call_args.kwargs["additional_env"]["ROS_STATIC_PEERS"]
            == "station.local"
        )
