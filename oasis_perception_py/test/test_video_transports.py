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
