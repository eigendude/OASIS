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

from oasis_home.utils.smarthome_config import SmarthomeConfig


@pytest.mark.parametrize(
    ("hostname", "host_id"), [("cinder", "nas"), ("hallway", "hallway")]
)
def test_hallway_downscaler_uses_separate_sd_color_calibration(
    hostname: str, host_id: str
) -> None:
    launch_path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    with (
        patch.object(SmarthomeConfig, "HOSTNAME", hostname),
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
        patch.object(PerceptionDescriptions, "add_pose_landmarker") as pose,
    ):
        generate: Callable[[], LaunchDescription] = runpy.run_path(str(launch_path))[
            "generate_launch_description"
        ]
        generate()

    pose.assert_called_once()
    assert pose.call_args.kwargs["landmarks_only"] is True
    assert pose.call_args.kwargs["input_resolution"] == "sd"
    assert pose.call_args.kwargs["input_topic"] == "image_color_rect"
    container.assert_called_once()
    components: list[ComposableNode] = container.call_args.args[2]
    assert container.call_args.args[1] == host_id
    requests: list[Any] = [
        get_composable_node_load_request(component, LaunchContext())
        for component in components
    ]
    request: Any = next(
        request
        for request in requests
        if request.plugin_name == "oasis_perception::ImageDownscalerComponent"
    )
    preview: Any = next(
        request
        for request in requests
        if request.plugin_name == "oasis_perception::ImagePreviewPublisher"
    )
    assert preview.node_namespace == "/oasis/hallway"
    assert preview.node_name == "hallway_preview"
    assert any(
        p.name == "enable_video" and p.value.bool_value for p in preview.parameters
    )
    assert any(
        p.name == "max_height" and p.value.integer_value >= 128
        for p in preview.parameters
    )
    assert request.node_namespace == "/oasis"
    assert request.node_name == "image_downscaler_hallway_sd"
    assert "hallway_image:=hallway/qhd/image_color" in request.remap_rules
    assert "hallway_image_sd:=hallway/sd/image_color" in request.remap_rules
    assert "hallway/sd/camera_info:=hallway/sd/color_camera_info" in request.remap_rules
    plugins: list[str] = next(
        p.value.string_array_value
        for p in request.parameters
        if p.name == "hallway.sd.image_color.enable_pub_plugins"
    )
    assert list(plugins) == ["image_transport/raw", "image_transport/compressed"]
