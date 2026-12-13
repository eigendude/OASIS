################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import runpy
from collections.abc import Callable
from pathlib import Path
from typing import Any
from unittest.mock import Mock
from unittest.mock import patch

import pytest
from launch.launch_context import LaunchContext
from launch.launch_description import LaunchDescription
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.descriptions import ComposableNode
from oasis_perception.launch.perception_descriptions import PerceptionDescriptions


@pytest.mark.parametrize("stream", ["compressed", "h264", "h265"])
def test_falcon_video_transport(stream: str) -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Callable[[LaunchContext], list[LaunchDescription]] = runpy.run_path(
        str(path)
    )["launch_falcon_scalers"]
    context: LaunchContext = LaunchContext()
    context.launch_configurations["falcon_stream"] = stream
    with patch.object(PerceptionDescriptions, "add_perception_components") as container:
        launch(context)
    nodes: list[ComposableNode] = container.call_args.args[2]
    scaler: Any = get_composable_node_load_request(nodes[0], context)
    params: dict[str, str] = {p.name: p.value.string_value for p in scaler.parameters}
    assert params["image_transport"] == stream
    assert all("ffmpeg" not in rule for rule in scaler.remap_rules)
    assert (
        "falcon/camera_info:=falcon/image_raw/h264/camera_info" in scaler.remap_rules
    ) == (stream == "h264")
    if stream != "compressed":
        codec: str = "hevc" if stream == "h265" else "h264"
        assert params[f"falcon.image_raw.{stream}.decoders.{codec}"] == f"{codec}_cuvid"


@pytest.mark.parametrize("camera", ["macbook", "hallway"])
def test_macbook_pose_relay(camera: str) -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(path))["generate_launch_description"]
    namespace = f"/oasis/macbook/demo/{camera}"
    node = Mock(wraps=launch.__globals__["Node"])
    with patch.dict(
        launch.__globals__, HOST_ID="macbook", ZONE_ID="macbook", Node=node
    ):
        launch()
    actions = {
        call.kwargs["executable"]: call.kwargs
        for call in node.call_args_list
        if call.kwargs.get("namespace") == namespace
    }
    pose = actions["pose_landmarker"]["parameters"][0]
    assert pose["lazy_input"] and not pose["use_gpu"]
    video = actions["republish"]
    assert video["remappings"] == [("in", "pose_image"), ("out", "pose_image")]
    params = video["parameters"][0]
    assert params["in_transport"] == "compressed"
    assert params["pose_image.enable_pub_plugins"] == [
        "image_transport/h264",
        "image_transport/h265",
    ]
