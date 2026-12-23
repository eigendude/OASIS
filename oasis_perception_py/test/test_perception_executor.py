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

from launch.launch_description import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from oasis_perception.launch.perception_descriptions import PerceptionDescriptions


def test_perception_containers_give_each_component_its_own_executor() -> None:
    ld: LaunchDescription = LaunchDescription()
    component: ComposableNode = ComposableNode(package="test", plugin="TestComponent")
    with patch(
        "oasis_perception.launch.perception_descriptions.ComposableNodeContainer",
        wraps=ComposableNodeContainer,
    ) as container:
        PerceptionDescriptions.add_perception_components(ld, "test", [component])

    container.assert_called_once()
    args: list[str] = container.call_args.kwargs["arguments"]
    assert "--isolated" in args
    assert args[args.index("--executor-type") + 1] == "events-cbg"
    assert args[args.index("-p") + 1] == "thread_num:=2"


def test_capture_container_is_idle_without_local_consumers() -> None:
    ld: LaunchDescription = LaunchDescription()
    PerceptionDescriptions.add_perception_components(ld, "macbook", [])
    assert not ld.entities
