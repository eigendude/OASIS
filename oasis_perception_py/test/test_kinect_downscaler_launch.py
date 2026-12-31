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
import runpy
from collections.abc import Callable
from pathlib import Path
from typing import Any
from unittest.mock import patch

import pytest
from launch.launch_context import LaunchContext
from launch.launch_description import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.descriptions import ComposableNode
from oasis_perception.launch.perception_descriptions import PerceptionDescriptions

from oasis_home.utils.smarthome_config import SmarthomeConfig


@pytest.fixture(autouse=True)
def _kinect_runtime(monkeypatch: pytest.MonkeyPatch) -> None:
    """Use the default Kinect profile without probing the test host's GPU"""

    prefix: str = "oasis_drivers.launch.driver_descriptions"
    monkeypatch.setenv("FASTDDS_DEFAULT_PROFILES_FILE", "/share/fastdds.xml")
    monkeypatch.setattr(f"{prefix}.get_package_share_directory", lambda _: "/share")
    monkeypatch.setattr(f"{prefix}.kinect_opencl_device", lambda: None)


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
        patch.dict(os.environ, {"OASIS_POSE_BACKEND": "cpp"}),
    ):
        generate: Callable[[], LaunchDescription] = runpy.run_path(str(launch_path))[
            "generate_launch_description"
        ]
        with patch.dict(os.environ, OASIS_BOXCAR_OPTICAL="1"):
            description: LaunchDescription = generate()
    flow: list[Node] = [
        action
        for action in description.entities
        if isinstance(action, Node) and action.node_executable == "boxcar_flow"
    ]
    assert len(flow) == int(host_id == "nas")

    container.assert_called_once()
    components: list[ComposableNode] = container.call_args.args[2]
    assert container.call_args.args[1] == host_id
    requests: list[Any] = [
        get_composable_node_load_request(component, LaunchContext())
        for component in components
    ]
    poses: list[Any] = [
        r
        for r in requests
        if r.plugin_name == "oasis_perception::PoseLandmarkerComponent"
    ]
    assert [r.node_namespace for r in poses] == [
        "/oasis/hallway/sd",
        "/oasis/hallway/hd",
    ]
    assert "image:=image_color_rect" in poses[0].remap_rules
    assert "image:=pose_input/image_color_rect" in poses[1].remap_rules
    for index, pose in enumerate(poses):
        values: dict[str, bool] = {p.name: p.value.bool_value for p in pose.parameters}
        assert values["lazy_input"]
        assert values["use_lite_model"] == (index == 0)
        assert values["use_gpu"] == (host_id == "nas" and index == 1)
        assert values.get("cpu_refinement", False) == (host_id == "nas" and index == 1)
        models: list[str] = [
            p.value.string_value for p in pose.parameters if p.name == "pose_model"
        ]
        assert models == (["full"] if host_id == "nas" and index == 1 else [])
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
    topics: set[str] = set(
        next(
            p.value.string_array_value for p in preview.parameters if p.name == "topics"
        )
    )
    assert {
        f"{res}/image_{channel}_rect_crop"
        for res in ("hd", "qhd", "sd")
        for channel in ("color", "mono")
        if res != "sd" or channel == "color"
    } <= topics
    assert not any(topic.endswith("_full") for topic in topics)
    assert preview.node_name == "hallway_preview"
    assert ("hd/annotated" in topics) == (host_id == "nas")
    assert any(
        p.name == "enable_video" and p.value.bool_value for p in preview.parameters
    )
    assert any(
        p.name == "max_height" and p.value.integer_value >= 128
        for p in preview.parameters
    )
    assert container.call_args.kwargs["has_kinect"] == (host_id == "nas")
    assert any(
        p.name == "use_intra_process_comms" and p.value.bool_value == (host_id == "nas")
        for p in request.extra_arguments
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


def test_hallway_python_pose_workers() -> None:
    launch_path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    with (
        patch.object(SmarthomeConfig, "HOSTNAME", "cinder"),
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
        patch.dict(os.environ, {"OASIS_POSE_BACKEND": "python"}),
        patch(
            "oasis_perception.launch.perception_descriptions.Node", wraps=Node
        ) as node,
    ):
        generate: Callable[[], LaunchDescription] = runpy.run_path(str(launch_path))[
            "generate_launch_description"
        ]
        description: LaunchDescription = generate()

    components: list[ComposableNode] = container.call_args.args[2]
    for component in components:
        request: Any = get_composable_node_load_request(component, LaunchContext())
        assert request.plugin_name != "oasis_perception::PoseLandmarkerComponent"
    workers: list[Node] = [
        action
        for action in description.entities
        if isinstance(action, Node) and action.node_executable == "pose_landmarker"
    ]
    assert len(workers) == 2
    sd: dict[str, Any] = next(
        dict(call.kwargs)
        for call in node.call_args_list
        if call.kwargs.get("name") == "pose_landmarker_hallway"
    )
    assert sd["parameters"][0]["use_lite_model"] is True


def test_cinder_composes_kinect_and_perception_in_one_process() -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    prefix: str = "oasis_perception.launch.perception_descriptions"
    with (
        patch.object(SmarthomeConfig, "HOSTNAME", "cinder"),
        patch.dict(os.environ, {"OASIS_POSE_BACKEND": "cpp"}),
        patch(
            f"{prefix}.ComposableNodeContainer", wraps=ComposableNodeContainer
        ) as container,
        patch(f"{prefix}.LoadComposableNodes", wraps=LoadComposableNodes) as load,
    ):
        generate: Callable[[], LaunchDescription] = runpy.run_path(str(path))[
            "generate_launch_description"
        ]
        generate()

    container.assert_called_once()
    assert container.call_args.kwargs["name"] == "vision_container_nas"
    assert (
        container.call_args.kwargs["additional_env"]["FASTDDS_DEFAULT_PROFILES_FILE"]
        == "/share/fastdds-kinect.xml"
    )
    env: dict[str, str] = container.call_args.kwargs["additional_env"]
    assert env["APRILTAG_OPENCL"] == "1"
    assert env["APRILTAG_OPENCL_MIN_CONTRAST"] == "24"
    load.assert_called_once()
    assert load.call_args.kwargs["target_container"] == "/oasis/vision_container_nas"
    nodes: list[ComposableNode] = load.call_args.kwargs["composable_node_descriptions"]
    requests: list[Any] = [
        get_composable_node_load_request(node, LaunchContext()) for node in nodes
    ]
    bridge: Any = next(r for r in requests if r.node_name == "kinect2_bridge_hallway")
    assert any(
        p.name == "publish_native_color" and p.value.bool_value
        for p in bridge.parameters
    )
    rectifiers: list[Any] = [
        r for r in requests if r.plugin_name == "oasis_perception::ImageRectifier"
    ]
    assert len(rectifiers) == 7
    for entry in rectifiers:
        assert any(
            p.name == "publish_full" and not p.value.bool_value
            for p in entry.parameters
        )
        assert not any("_full." in p.name for p in entry.parameters)
    sd: Any = next(
        r for r in rectifiers if r.node_name == "rectify_hallway_sd_image_color"
    )
    assert list(sd.remap_rules) == [
        "image:=image_color",
        "camera_info:=color_camera_info",
    ]
    for source, output in (
        ("image_ir", "image_ir_rect"),
        ("image_depth_viridis", "image_depth_rect_viridis"),
    ):
        rectifier: Any = next(
            r for r in rectifiers if r.node_name == f"rectify_hallway_sd_{source}"
        )
        assert list(rectifier.remap_rules) == [f"image:={source}"]
        assert any(
            p.name == "output" and p.value.string_value == output
            for p in rectifier.parameters
        )
    sd_preview: Any = next(
        r for r in requests if r.node_name == "hallway_sd_rect_preview"
    )
    assert set(
        next(
            p.value.string_array_value
            for p in sd_preview.parameters
            if p.name == "topics"
        )
    ) == {
        "sd/image_ir_rect_crop",
        "sd/image_depth_rect_viridis_crop",
    }
    encoder: Any = next(r for r in requests if r.node_name == "hallway_color_hevc")
    assert encoder.plugin_name == "image_transport::Republisher"
    assert list(encoder.remap_rules) == [
        "in:=hallway/hd/image_color",
        "out:=hallway/hd/image_color",
    ]
    options: dict[str, Any] = {p.name: p.value for p in encoder.parameters}
    assert options["in_transport"].string_value == "raw"
    # A raw publisher on this topic would feed the republisher itself
    assert list(
        options["hallway.hd.image_color.enable_pub_plugins"].string_array_value
    ) == ["image_transport/h265"]
    assert options["hallway.hd.image_color.h265.vaapi_rgb_conversion"].bool_value
    metric: Any = next(r for r in requests if r.node_name == "metric_depth")
    assert metric.plugin_name == "oasis_visualization::MetricPublisher"
    assert len(requests) == 23
    camera: Any = next(r for r in requests if r.node_name == "world_camera")
    assert camera.plugin_name == "oasis_visualization::WorldCamera"
    assert camera.parameters[0].value.string_value == "hallway"
    assert {f"{r.node_namespace}/{r.node_name}" for r in requests} == {
        *{
            f"/oasis/hallway/{res}/rectify_hallway_{res}_image_{channel}"
            for res in ("hd", "qhd", "sd")
            for channel in ("color", "mono")
            if res != "sd" or channel == "color"
        },
        "/oasis/kinect2_bridge_hallway",
        "/oasis/hallway_color_hevc",
        "/oasis/hallway/world_camera",
        "/oasis/hallway/qhd/metric_depth",
        "/oasis/apriltag_detector_hallway",
        "/oasis/hallway/hd/image_annotator",
        "/oasis/hallway/hd/hallway_registration",
        "/oasis/hallway/resize_pose_color",
        "/oasis/hallway/sd/depth_pose_renderer",
        "/oasis/hallway/hd/depth_pose_renderer",
        "/oasis/image_downscaler_hallway_sd",
        "/oasis/hallway/hallway_preview",
        "/oasis/hallway/hallway_viridis_preview",
        "/oasis/hallway/sd/rectify_hallway_sd_image_ir",
        "/oasis/hallway/sd/rectify_hallway_sd_image_depth_viridis",
        "/oasis/hallway/hallway_sd_rect_preview",
        "/oasis/hallway/sd/pose_landmarker_hallway_sd",
        "/oasis/hallway/hd/pose_landmarker_hallway_hd",
    }
    preview: Any = next(r for r in requests if r.node_name == "hallway_viridis_preview")
    assert any(
        p.name == "enable_video" and p.value.bool_value for p in preview.parameters
    )
    assert list(
        next(
            p.value.string_array_value for p in preview.parameters if p.name == "topics"
        )
    ) == [
        "hd/image_depth_rect_viridis",
        "qhd/image_depth_rect_viridis",
        "sd/image_depth_viridis",
        "sd/image_depth_rect_viridis",
    ]

    detector: Any = next(
        r for r in requests if r.node_name == "apriltag_detector_hallway"
    )
    assert detector.plugin_name == "AprilTagNode"
    assert set(detector.remap_rules) == {
        "camera_info:=hallway/hd/camera_info",
        "image_rect:=hallway/hd/image_mono_rect",
        "detections:=hallway/hd/apriltags",
    }
    assert any(
        p.name == "pose_estimation_method" and p.value.string_value == ""
        for p in detector.parameters
    )
    renderer: Any = next(r for r in requests if r.node_name == "image_annotator")
    assert renderer.plugin_name == "oasis_visualization::ImageAnnotator"
    assert list(renderer.remap_rules) == [
        "image:=image_depth_rect_viridis",
        "train_hud/h265:=/oasis/train_hud/screen/h265",
    ]
    hud_options: dict[str, str] = {
        p.name: p.value.string_value for p in renderer.parameters
    }
    assert hud_options["train_hud.h265.decoders.hevc"] == "hevc"
    assert "hwaccel:vaapi" in hud_options["train_hud.h265.decoder_av_options"]
    for node in (detector, renderer):
        assert any(
            p.name == "use_intra_process_comms" and p.value.bool_value
            for p in node.extra_arguments
        )
