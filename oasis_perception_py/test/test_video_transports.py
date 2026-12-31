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
import xml.etree.ElementTree as ET
from collections.abc import Callable
from collections.abc import Mapping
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
from oasis_perception.launch.train_video import tracker_environment
from oasis_perception.utils.perception_paths import PerceptionPaths

from oasis_drivers.launch import fastdds


def assert_precision_cameras(requests: list[Any]) -> None:
    cameras: list[Any] = [
        r for r in requests if r.plugin_name == "oasis_visualization::WorldCamera"
    ]
    assert sorted(r.node_namespace for r in cameras) == [
        "/oasis/desk",
        "/oasis/falcon",
        "/oasis/satellite",
    ]
    for camera in cameras:
        assert camera.node_name == "world_camera"
        assert any(
            p.name == "camera"
            and camera.node_namespace == f"/oasis/{p.value.string_value}"
            for p in camera.parameters
        )
        assert any(
            arg.name == "use_intra_process_comms" and arg.value.bool_value
            for arg in camera.extra_arguments
        )


@pytest.mark.parametrize("stream", ["compressed", "h264", "h265"])
def test_falcon_video_transport(stream: str, monkeypatch: pytest.MonkeyPatch) -> None:
    # Legacy rollout, with the previous MegaPegasus install.
    monkeypatch.setenv("OASIS_BOXCAR_OPTICAL", "0")
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Callable[[LaunchContext], list[LaunchDescription]] = runpy.run_path(
        str(path)
    )["launch_vision"]
    context: LaunchContext = LaunchContext()
    context.launch_configurations["falcon_stream"] = stream
    with (
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
        patch.object(
            PerceptionPaths, "find_orb_slam_oasis_vocabulary", return_value="vocabulary"
        ),
        patch.object(
            PerceptionPaths, "find_orb_slam_oasis_settings", return_value="settings"
        ),
    ):
        launch(context)
    container.assert_called_once()
    assert container.call_args.args[1] == "vision"
    nodes: list[ComposableNode] = container.call_args.args[2]
    requests = [get_composable_node_load_request(node, context) for node in nodes]
    scaler = requests[0]
    params: dict[str, str] = {p.name: p.value.string_value for p in scaler.parameters}
    assert params["image_transport"] == stream
    assert "falcon.hd.image_raw.enable_pub_plugins" not in params
    assert "falcon/image_raw/h264:=falcon/hd/image_raw/h264" not in scaler.remap_rules
    assert all("ffmpeg" not in rule for rule in scaler.remap_rules)
    assert (
        "falcon/camera_info:=falcon/image_raw/h264/camera_info" in scaler.remap_rules
    ) == (stream == "h264")
    if stream != "compressed":
        codec: str = "hevc" if stream == "h265" else "h264"
        if stream == "h264":
            assert params["falcon.image_raw.h264.decoders.h264"] == "h264"
            assert params["falcon.image_raw.h264.decoder_av_options"] == (
                "threads:1,flags:+low_delay"
            )
        else:
            assert (
                params[f"falcon.image_raw.{stream}.decoders.{codec}"]
                == f"{codec}_cuvid"
            )

    assert len(requests) == 35
    assert_precision_cameras(requests)
    for camera, topic, decoded, transport, codec in (
        (
            "station",
            "station/image_raw",
            "vision/station/sd/image_raw",
            "h264",
            "h264",
        ),
        (
            "hallway",
            "hallway/hd/image_color",
            "vision/hallway/hd/image_color",
            "h265",
            "hevc",
        ),
    ):
        decoder = next(r for r in requests if r.node_name == f"train_decode_{camera}")
        assert decoder.plugin_name == "image_transport::Republisher"
        assert decoder.node_namespace == "/oasis"
        assert list(decoder.remap_rules) == [f"in:={topic}", f"out:={decoded}"]
        settings: dict[str, str] = {
            p.name: p.value.string_value for p in decoder.parameters
        }
        assert settings["in_transport"] == transport
        assert settings["out_transport"] == "raw"
        prefix: str = topic.replace("/", ".") + "." + transport
        assert settings[prefix + ".decoders." + codec] == codec + "_cuvid"
        assert settings[prefix + ".output_encoding"] == "bgr8"
    scene = next(r for r in requests if r.node_name == "train_renderer")
    assert scene.plugin_name == "oasis_visualization::ImageAnnotator"
    falcon_timing: dict[str, Any] = {p.name: p.value for p in scene.parameters}
    assert falcon_timing["max_pose_age_ms"].integer_value == 180
    assert "image:=image_rect_full" in scene.remap_rules
    assert "apriltags:=apriltags_full" in scene.remap_rules
    train = next(r for r in requests if r.node_name == "train_landmarker")
    assert train.node_namespace == "/oasis/falcon/hd"
    assert train.plugin_name == "oasis_perception::PoseLandmarkerComponent"
    assert "image:=image_rect_full" in train.remap_rules
    assert {
        r.node_namespace
        for r in requests
        if r.plugin_name == "oasis_perception::ImageRectifier"
    } == {"/oasis/falcon/hd", "/oasis/falcon/sd", "/oasis/desk/hd", "/oasis/desk/sd"}
    assert sum(r.plugin_name == "image_proc::RectifyNode" for r in requests) == 4
    detectors = {r.node_name: r for r in requests if r.plugin_name == "AprilTagNode"}
    standard = detectors["apriltag_detector_falcon"]
    assert not any(
        p.name == "detector.local_search" and p.value.bool_value
        for p in standard.parameters
    )
    assert "image_rect:=falcon/hd/image_rect" in standard.remap_rules
    assert "detections:=falcon/hd/apriltags" in standard.remap_rules
    assert "apriltag_detector_falcon_apriltags_full" not in detectors
    hud = next(
        r for r in requests if r.plugin_name == "oasis_perception::AprilTagVizComponent"
    )
    assert "falcon_image:=falcon/hd/image_rect_full" in hud.remap_rules
    assert "falcon_apriltags:=falcon/hd/apriltags_full" in hud.remap_rules
    assert "falcon_apriltags_image:=falcon/hd/apriltags_image" in hud.remap_rules
    for plugin, topic in (
        ("AprilTagVizComponent", "apriltags_image"),
        ("MapVizComponent", "slam_map_image"),
    ):
        overlay: Any = next(
            r for r in requests if r.plugin_name == f"oasis_perception::{plugin}"
        )
        values: dict[str, str] = {
            p.name: p.value.string_value for p in overlay.parameters
        }
        assert values["image_transport"] == "raw"
        options: str = values[f"falcon.hd.{topic}.h265.encoder_av_options"]
        assert {"delay:0", "zerolatency:1"} <= set(options.split(","))

    pose = next(
        request for request in requests if request.node_name == "pose_landmarker_falcon"
    )
    renderer = next(
        request for request in requests if request.node_name == "pose_renderer_falcon"
    )
    assert pose.plugin_name == "oasis_perception::PoseLandmarkerComponent"
    assert renderer.plugin_name == "oasis_visualization::DepthPoseRenderer"
    assert pose.node_namespace == renderer.node_namespace == "/oasis/falcon/sd"
    assert pose.remap_rules == renderer.remap_rules == ["image:=image_raw"]
    assert any(
        p.name == "pose_image.enable_pub_plugins"
        and {"image_transport/raw", "image_transport/h265"}
        <= set(p.value.string_array_value)
        for p in renderer.parameters
    )
    assert any(
        p.name == "pose_image.h265.encoder_av_options"
        and {"delay:0", "zerolatency:1"} <= set(p.value.string_value.split(","))
        for p in renderer.parameters
    )
    assert any(
        param.name == "pose_model" and param.value.string_value == "full"
        for param in pose.parameters
    )
    relay = next(
        request
        for request in requests
        if request.plugin_name == "oasis_perception::SlamResolutionRelayComponent"
    )
    assert "input/point_cloud:=hd720/slam_point_cloud" in relay.remap_rules
    assert "output/point_cloud:=hd/slam_point_cloud" in relay.remap_rules


def assert_mac_camera(
    requests: list[Any], camera: str, width: int, height: int
) -> None:
    decoder: Any = next(
        r for r in requests if r.node_name == f"image_downscaler_{camera}_hd"
    )
    settings: dict[str, Any] = {p.name: p.value for p in decoder.parameters}
    assert settings["max_width"].integer_value == width
    assert settings["max_height"].integer_value == height
    assert settings["image_transport"].string_value == "h265"
    assert settings[f"{camera}.image_raw.h265.decoders.hevc"].string_value == "hevc"
    assert settings[f"{camera}.image_raw.h265.decoder_av_options"].string_value == (
        "hwaccel:cuda,threads:1,flags:+low_delay"
    )
    assert f"{camera}/image_raw/h265:={camera}/hd/image_raw/h265" in decoder.remap_rules
    assert list(
        settings[f"{camera}.hd.image_raw.enable_pub_plugins"].string_array_value
    ) == ["image_transport/raw", "image_transport/compressed"]
    detector: Any = next(
        r for r in requests if r.node_name == f"pose_landmarker_{camera}"
    )
    renderer: Any = next(
        r for r in requests if r.node_name == f"pose_renderer_{camera}"
    )
    assert detector.plugin_name == "oasis_perception::PoseLandmarkerComponent"
    if camera == "satellite":
        assert renderer.plugin_name == "oasis_visualization::ImageAnnotator"
        assert any(
            p.name == "scene_view" and p.value.string_value == "satellite"
            for p in renderer.parameters
        )
        output: str = "annotated"
    else:
        assert renderer.plugin_name == "oasis_visualization::DepthPoseRenderer"
        output = "pose_image"
    for request in (detector, renderer):
        assert request.node_namespace == f"/oasis/{camera}/hd"
        assert request.remap_rules == ["image:=image_raw"]
        assert any(
            p.name == "use_intra_process_comms" and p.value.bool_value
            for p in request.extra_arguments
        )
    params: dict[str, bool] = {p.name: p.value.bool_value for p in detector.parameters}
    assert params["lazy_input"] and params["use_gpu"]
    assert any(
        p.name == "pose_model" and p.value.string_value == "heavy"
        for p in detector.parameters
    )
    timing: dict[str, int] = {
        p.name: p.value.integer_value for p in renderer.parameters
    }
    assert timing["presentation_delay_ms"] == 100
    assert timing["max_pose_age_ms"] == (400 if camera == "satellite" else 300)
    assert any(
        p.name == "confirm_new_pose" and p.value.bool_value == (camera == "satellite")
        for p in renderer.parameters
    )
    assert any(
        p.name == f"{output}.enable_pub_plugins"
        and "image_transport/h265" in p.value.string_array_value
        for p in renderer.parameters
    )


@pytest.mark.parametrize("mode", ["1", "shadow"])
def test_precision_packet_relays(mode: str) -> None:
    path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(path))["launch_vision"]
    context = LaunchContext()
    context.launch_configurations["falcon_stream"] = "h264"
    with (
        patch.dict(os.environ, OASIS_BOXCAR_OPTICAL=mode),
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
        patch.object(
            PerceptionPaths, "find_orb_slam_oasis_vocabulary", return_value="vocabulary"
        ),
        patch.object(
            PerceptionPaths, "find_orb_slam_oasis_settings", return_value="settings"
        ),
        patch.dict(launch.__globals__, Node=Mock(wraps=launch.__globals__["Node"])),
    ):
        actions: Mock = launch.__globals__["Node"]
        launch(context)
    observers: list[Any] = [
        call
        for call in actions.call_args_list
        if call.kwargs["executable"] == "train_observer"
    ]
    assert len(observers) == (0 if mode == "1" else 1)
    satellite: list[Any] = [
        call
        for call in actions.call_args_list
        if call.kwargs["executable"] == "satellite_optical"
    ]
    assert [
        call.kwargs["parameters"][0]["camera"]
        for call in actions.call_args_list
        if call.kwargs["executable"] == "boxcar_flow"
    ] == (["desk", "falcon", "hallway"] if mode == "1" else [])
    assert len(satellite) == int(mode == "1")
    if satellite:
        assert satellite[0].kwargs["package"] == "oasis_visualization"
        assert satellite[0].kwargs["namespace"] == "/oasis/vision"
    relays: dict[str, dict[str, str]] = {
        call.kwargs["name"]: dict(call.kwargs["remappings"])
        for call in actions.call_args_list
        if call.kwargs["executable"] == "packet_relay"
    }
    assert relays == {
        "satellite_packet_relay": {
            "input": "/oasis/satellite/image_raw/h265",
            "output": "/oasis/satellite/hd/image_raw/h265",
        },
        "desk_packet_relay": {
            "input": "/oasis/desk/image_raw/h265",
            "output": "/oasis/desk/hd/image_raw/h265",
        },
        "falcon_packet_relay": {
            "input": "/oasis/falcon/image_raw/h264",
            "output": "/oasis/falcon/hd/image_raw/h264",
        },
    }
    nodes: list[ComposableNode] = container.call_args.args[2]
    requests: list[Any] = [
        get_composable_node_load_request(node, context) for node in nodes
    ]
    assert_precision_cameras(requests)
    preview: Any = next(r for r in requests if r.node_name == "vision_preview")
    assert preview.plugin_name == "oasis_perception::ImagePreviewPublisher"
    assert preview.node_namespace == "/oasis"
    options: dict[str, Any] = {p.name: p.value for p in preview.parameters}
    assert options["enable_video"].bool_value
    assert options["max_height"].integer_value == 128
    assert list(options["topics"].string_array_value) == [
        "desk/hd/train_image",
        "desk/hd/pose_image",
        "desk/sd/image_raw",
        "falcon/hd/train_image",
        "falcon/sd/image_raw",
        "falcon/sd/pose_image",
        "satellite/hd/annotated",
    ]
    assert_mac_camera(requests, "desk", 1920, 1080)
    assert_mac_camera(requests, "satellite", 1280, 720)
    assert all(r.node_name != "apriltag_detector_desk" for r in requests)
    (full,) = [
        call.kwargs
        for call in actions.call_args_list
        if call.kwargs.get("name") == "apriltag_detector_falcon_apriltags_full"
    ]
    assert full["executable"] == "apriltag_node"
    assert full["additional_env"] == {"CUDA_VISIBLE_DEVICES": "-1"}
    assert full["parameters"][0]["detector.local_search"]
    assert full["parameters"][0]["pose_estimation_method"] == ""
    assert dict(full["remappings"]) == {
        "image_rect": "falcon/hd/image_rect_full",
        "falcon/hd/camera_info": "falcon/hd/image_rect_full/camera_info",
        "detections": "falcon/hd/apriltags_full",
    }
    tag_actions: list[Mapping[str, Any]] = [full]
    for camera in ("desk", "satellite"):
        (tags,) = [
            call.kwargs
            for call in actions.call_args_list
            if call.kwargs.get("name") == f"apriltag_detector_{camera}"
        ]
        assert tags["executable"] == "apriltag_node"
        assert tags["namespace"] == "/oasis"
        assert tags["additional_env"] == {"CUDA_VISIBLE_DEVICES": "-1"}
        assert dict(tags["remappings"]) == {
            "image_rect": f"{camera}/hd/image_raw",
            "camera_info": f"{camera}/hd/camera_info",
            "detections": f"{camera}/hd/apriltags",
        }
        assert tags["parameters"][0]["pose_estimation_method"] == ""
        tag_actions.append(tags)
    for detector_action in tag_actions:
        registration: dict[str, Any] = detector_action["parameters"][0]
        assert registration["detector.decimate"] == 1.0
        assert registration["detector.refine"]
        assert registration["detector.local_search"]
        assert registration["family"] == "36h11"
        assert "tag.ids" not in registration and "tag.sizes" not in registration
    hud: Any = next(r for r in requests if r.node_name == "train_renderer_desk")
    assert hud.node_namespace == "/oasis/desk/hd"
    assert hud.plugin_name == "oasis_visualization::ImageAnnotator"
    assert hud.remap_rules == ["image:=image_raw"]
    output: dict[str, Any] = {p.name: p.value for p in hud.parameters}
    assert output["scene_view"].string_value == "desk"
    assert output["presentation_delay_ms"].integer_value == 110
    assert output["hud_visibility"].bool_value
    assert output["confirm_new_pose"].bool_value
    assert output["max_pose_age_ms"].integer_value == 300
    assert (
        "image_transport/h265"
        in output["train_image.enable_pub_plugins"].string_array_value
    )
    assert "zerolatency:1" in output["train_image.h265.encoder_av_options"].string_value
    assert any(
        p.name == "use_intra_process_comms" and p.value.bool_value
        for p in hud.extra_arguments
    )
    scaler: Any = requests[0]
    assert "falcon/image_raw/h264:=falcon/hd/image_raw/h264" in scaler.remap_rules
    assert "falcon/camera_info:=falcon/image_raw/h264/camera_info" in scaler.remap_rules
    plugins: set[str] = set(
        next(
            p.value.string_array_value
            for p in scaler.parameters
            if p.name == "falcon.hd.image_raw.enable_pub_plugins"
        )
    )
    assert "image_transport/h264" not in plugins
    assert {
        "image_transport/raw",
        "image_transport/compressed",
        "image_transport/h265",
    } <= plugins
    assert sum(r.node_name.startswith("train_decode_") for r in requests) == (
        2 if mode == "shadow" else 0
    )


@pytest.mark.parametrize("mode", ["0", "shadow", "1"])
def test_station_uses_vaapi_and_preserves_checkerboard_input(mode: str) -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(path))["generate_launch_description"]
    actions: Mock = Mock(wraps=launch.__globals__["Node"])
    with (
        patch.dict(os.environ, OASIS_BOXCAR_OPTICAL=mode),
        patch.dict(
            launch.__globals__, HOST_ID="oceanplatform", ZONE_ID="train", Node=actions
        ),
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
    ):
        launch()
    assert [
        call.kwargs["parameters"][0]["camera"]
        for call in actions.call_args_list
        if call.kwargs["executable"] == "boxcar_flow"
    ] == (["station"] if mode == "1" else [])
    assert all(
        call.kwargs["executable"] not in ("station_h264", "packet_relay")
        for call in actions.call_args_list
    )
    nodes: list[ComposableNode] = container.call_args.args[2]
    scaler: Any
    rectifier: Any
    detector: Any
    scaler, rectifier, detector, tracker, station, preview, landmarks, camera = [
        get_composable_node_load_request(node, LaunchContext()) for node in nodes
    ]
    params: dict[str, str] = {p.name: p.value.string_value for p in scaler.parameters}
    assert landmarks.plugin_name == "oasis_visualization::LandmarkMap"
    assert camera.node_namespace == "/oasis/station"
    assert camera.plugin_name == "oasis_visualization::WorldCamera"
    assert camera.parameters[0].value.string_value == "station"
    for component in (scaler, station):
        assert not any(
            arg.name == "use_intra_process_comms" and arg.value.bool_value
            for arg in component.extra_arguments
        )
    assert any(
        arg.name == "use_intra_process_comms" and arg.value.bool_value
        for arg in camera.extra_arguments
    )
    assert station.node_name == "station_renderer"
    assert station.node_namespace == "/oasis/station/sd"
    assert list(station.remap_rules) == ["image:=image_raw"]
    assert any(
        p.name == "scene_view" and p.value.string_value == "station"
        for p in station.parameters
    )
    assert preview.node_name == "station_preview"
    assert preview.node_namespace == "/oasis"
    assert preview.plugin_name == "oasis_perception::ImagePreviewPublisher"
    options: dict[str, Any] = {p.name: p.value for p in preview.parameters}
    assert list(options["topics"].string_array_value) == ["station/sd/train_image"]
    assert options["enable_video"].bool_value
    assert options["max_height"].integer_value == 128
    assert tracker.plugin_name == "oasis_visualization::TrainTracker"
    assert params["image_transport"] == "h264"
    assert not any(
        rule.startswith("station/image_raw/h264:=") for rule in scaler.remap_rules
    )
    plugins: list[str] = next(
        list(p.value.string_array_value)
        for p in scaler.parameters
        if p.name == "station.sd.image_raw.enable_pub_plugins"
    )
    assert plugins == ["image_transport/raw", "image_transport/compressed"]
    assert params["station.image_raw.h264.decoders.h264"] == "h264"
    assert "hwaccel:vaapi" in params["station.image_raw.h264.decoder_av_options"]
    assert params["station.image_raw.h264.output_encoding"] == "bgr8"
    assert (
        "station/camera_info:=station/image_raw/h264/camera_info" in scaler.remap_rules
    )
    assert rectifier.node_namespace == "/oasis/station/sd"
    assert rectifier.plugin_name == "oasis_perception::ImageRectifier"
    assert list(rectifier.remap_rules) == ["image:=image_raw"]
    assert detector.node_name == "checkerboard_detector_station"
    assert any(
        p.name == "check_cells" and p.value.bool_value for p in detector.parameters
    )
    assert any(
        p.name == "correct_shading" and p.value.bool_value for p in detector.parameters
    )
    assert "image:=station/sd/image_raw" in detector.remap_rules
    for topic in ("checkerboard_status", "checkerboard_detection"):
        assert f"{topic}:=station/{topic}" in detector.remap_rules


def test_satellite_loads_preview_into_camera_container() -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(path))["generate_launch_description"]
    with (
        patch.dict(launch.__globals__, HOST_ID="satellite", ZONE_ID="satellite"),
        patch(
            "oasis_perception.launch.perception_descriptions.LoadComposableNodes"
        ) as load,
        patch(
            "oasis_perception.launch.perception_descriptions.ComposableNodeContainer"
        ) as container,
    ):
        launch()
    container.assert_not_called()
    load.assert_called_once()
    assert (
        load.call_args.kwargs["target_container"]
        == "/oasis/perception_container_satellite"
    )
    nodes: list[ComposableNode] = load.call_args.kwargs["composable_node_descriptions"]
    assert len(nodes) == 1
    preview: Any = get_composable_node_load_request(nodes[0], LaunchContext())
    assert preview.plugin_name == "oasis_perception::ImagePreviewPublisher"
    assert preview.node_namespace == "/oasis"
    options: dict[str, Any] = {p.name: p.value for p in preview.parameters}
    assert list(options["topics"].string_array_value) == ["satellite/image_raw"]
    assert options["enable_video"].bool_value
    assert options["max_height"].integer_value == 128


def test_macbook_leaves_desk_processing_to_precision() -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(path))["generate_launch_description"]
    with (
        patch.dict(launch.__globals__, HOST_ID="macbook", ZONE_ID="desk"),
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
    ):
        launch()
    container.assert_called_once()
    assert container.call_args.args[1] == "macbook"
    nodes: list[ComposableNode] = container.call_args.args[2]
    assert not nodes


def test_macbook_hallway_pose_relay() -> None:
    path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(path))["generate_launch_description"]
    namespace: str = "/oasis/macbook/demo/hallway"
    node = Mock(wraps=launch.__globals__["Node"])
    with patch.dict(launch.__globals__, HOST_ID="macbook", ZONE_ID="desk", Node=node):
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


def test_wireless_relay_tracks_matched_readers() -> None:
    from oasis_perception.nodes import packet_relay

    node: Mock = Mock()
    with patch.object(packet_relay, "PublisherEventCallbacks") as callbacks:
        packet_relay.connect(node)
    change: Callable[[Mock], None] = callbacks.call_args.kwargs["matched"]
    node.create_subscription.assert_not_called()
    for count in (1, 2, 1):
        change(Mock(current_count=count))
    node.create_subscription.assert_called_once_with(
        packet_relay.FFMPEGPacket,
        "input",
        node.create_publisher.return_value.publish,
        5,
        raw=True,
    )
    node.destroy_subscription.assert_not_called()
    change(Mock(current_count=0))
    change(Mock(current_count=0))
    node.destroy_subscription.assert_called_once_with(
        node.create_subscription.return_value
    )
    change(Mock(current_count=1))
    assert node.create_subscription.call_count == 2


def test_optical_registration_preserves_discovery(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    launch_path: Path = Path(__file__).parents[1] / "launch" / "perception_launch.py"
    launch: Any = runpy.run_path(str(launch_path))["generate_launch_description"]
    profile: Path = tmp_path / "panel.yaml"
    profile.write_text(
        "/oasis/boxcar/train_tracker:\n  ros__parameters:\n"
        "    hallway_registration: [-0.14, 0.26, 0.16, -0.015, -0.05,"
        " -0.09, -0.01, -0.06, -0.08]\n"
    )
    monkeypatch.setenv("OASIS_BOXCAR_REGISTRATION", str(profile))
    monkeypatch.setenv("OASIS_BOXCAR_OPTICAL", "1")
    configure: Mock = Mock()
    with (
        patch.dict(
            launch.__globals__,
            HOST_ID="oceanplatform",
            ZONE_ID="train",
            configure_fastdds=configure,
        ),
        patch.object(PerceptionDescriptions, "add_perception_components") as container,
    ):
        launch()
        configure.assert_called_once_with()
        nodes: list[ComposableNode] = container.call_args.args[2]
        requests: list[Any] = [
            get_composable_node_load_request(node, LaunchContext()) for node in nodes
        ]
        tracker: Any
        (tracker,) = [r for r in requests if r.node_name == "train_tracker"]
        assert tracker.parameters[0].name == "hallway_registration"
        assert list(tracker.parameters[0].value.double_array_value)[5] == -0.09
        assert not any(
            rule.startswith("station/image_raw/h264:=")
            for rule in requests[0].remap_rules
        )
        profile.unlink()
        with pytest.raises(FileNotFoundError):
            launch()
        monkeypatch.delenv("OASIS_BOXCAR_REGISTRATION")
        launch()
        requests = [
            get_composable_node_load_request(node, LaunchContext())
            for node in container.call_args.args[2]
        ]
        (default,) = [r for r in requests if r.node_name == "train_tracker"]
        defaults = {p.name: p.value for p in default.parameters}
        assert defaults["rolling_stock"].string_value == "motor01-yellow-dual"
        assert len(defaults["hallway_registration"].double_array_value) == 18


def test_tracker_socket_profile(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Only the generated profile's receive buffer should change."""
    monkeypatch.setattr(fastdds, "profile_root", lambda: tmp_path)
    monkeypatch.delenv(fastdds.LEGACY, raising=False)
    monkeypatch.delenv("RMW_IMPLEMENTATION", raising=False)
    template = Path(__file__).parents[2] / "oasis_drivers_py/config/fastdds.xml"
    original = fastdds.render(template, ["enp86s0"])
    source = tmp_path / "version" / "fastdds.xml"
    source.parent.mkdir()
    source.write_bytes(original)
    monkeypatch.setenv(fastdds.PROFILE, str(source))
    profile = Path(tracker_environment()[fastdds.PROFILE])
    assert tracker_environment() == {fastdds.PROFILE: str(profile)}
    assert source.read_bytes() == original
    modified = ET.parse(profile).getroot()
    udp = modified.find(".//{*}transport_descriptor[{*}type='UDPv4']")
    assert udp is not None
    size = udp.find("{*}receiveBufferSize")
    assert size is not None and size.text == "1048576"
    udp.remove(size)
    ET.indent(modified)
    assert ET.tostring(modified) == ET.tostring(ET.fromstring(original))
    source.write_bytes(profile.read_bytes())
    assert not tracker_environment()
    source.write_bytes(original)
    monkeypatch.setenv(fastdds.LEGACY, "custom")
    assert not tracker_environment()
    monkeypatch.delenv(fastdds.LEGACY)
    for path in [tmp_path / "fastdds.xml", source.with_name("fastdds-kinect.xml")]:
        monkeypatch.setenv(fastdds.PROFILE, str(path))
        assert not tracker_environment()
