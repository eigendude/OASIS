################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from unittest.mock import patch

import pytest
from launch.actions import ExecuteProcess
from launch.launch_context import LaunchContext
from launch.launch_description import LaunchDescription
from launch_ros.actions import Node
from oasis_perception.launch.perception_descriptions import PerceptionDescriptions
from rclpy.expand_topic_name import expand_topic_name


@pytest.mark.parametrize(
    ("driver", "expected"),
    [
        ("avfoundation", "/oasis/bench/set_camera_info"),
        ("libcamera", "/oasis/camera_ros_macbook/set_camera_info"),
        ("v4l2", "/oasis/v4l2_camera_macbook/set_camera_info"),
    ],
)
def test_calibration_service_remapping(driver: str, expected: str) -> None:
    ld: LaunchDescription = LaunchDescription()
    with patch(
        "oasis_perception.launch.perception_descriptions.CONFIG.get_camera_driver",
        return_value=driver,
    ):
        PerceptionDescriptions.add_calibration(
            ld, "macbook", "pinhole", zone_id="bench"
        )
    assert len(ld.entities) == 1
    action: Node = ld.entities[0]
    context: LaunchContext = LaunchContext()
    with patch.object(ExecuteProcess, "execute"):
        action.execute(context)
    remappings: dict[str, str] = dict(action.expanded_remapping_rules)
    target: str = remappings["camera/set_camera_info"]
    assert (
        expand_topic_name(target, "calibrator", action.expanded_node_namespace)
        == expected
    )
