################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from typing import Any
from unittest.mock import patch

from launch.launch_description import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import LoadComposableNodes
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


def test_webcam_pose_joins_the_camera_container() -> None:
    ld: LaunchDescription = LaunchDescription()
    nodes: list[ComposableNode] = []
    prefix: str = "oasis_perception.launch.perception_descriptions"
    with (
        patch(f"{prefix}.ComposableNode", wraps=ComposableNode) as component,
        patch(f"{prefix}.LoadComposableNodes", wraps=LoadComposableNodes) as load,
    ):
        PerceptionDescriptions.add_webcam_pose(nodes, "desk")
        PerceptionDescriptions.add_perception_components(ld, "macbook", nodes)

    load.assert_called_once_with(
        target_container="/oasis/perception_container_macbook",
        composable_node_descriptions=nodes,
    )
    assert len(ld.entities) == 1
    assert isinstance(ld.entities[0], LoadComposableNodes)
    assert [call.kwargs["name"] for call in component.call_args_list] == [
        "demo_pose_macbook",
        "webcam_pose_renderer",
    ]
    for call in component.call_args_list:
        assert call.kwargs["remappings"] == [("image", "/oasis/desk/image_raw")]
        assert call.kwargs["extra_arguments"] == [{"use_intra_process_comms": True}]

    renderer: dict[str, Any] = component.call_args_list[1].kwargs["parameters"][0]
    assert {
        "image_transport/raw",
        "image_transport/h264",
        "image_transport/h265",
    } <= set(renderer["pose_image.enable_pub_plugins"])
    assert renderer["pose_image.h264.encoder"] == "h264_videotoolbox"
    assert renderer["pose_image.h264.encoder_av_options"] == "allow_sw:0,realtime:1"
    for transport in ("h264", "h265"):
        assert renderer[f"pose_image.{transport}.gop_size"] == 1
        assert renderer[f"pose_image.{transport}.cv_bridge_target_format"] == "bgr8"
