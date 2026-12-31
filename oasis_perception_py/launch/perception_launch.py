################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

import os
from pathlib import Path

from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.launch_context import LaunchContext
from launch.launch_description import LaunchDescription
from launch.substitutions import EnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from oasis_perception.launch.perception_descriptions import PerceptionDescriptions
from oasis_perception.launch.tag_detectors import detectors
from oasis_perception.launch.train_video import hallway_encoder
from oasis_perception.launch.train_video import observer_decoder
from oasis_perception.train.video import DESK
from oasis_perception.train.video import FALCON
from oasis_perception.train.video import FIXED_CAMERAS
from oasis_perception.train.video import STATION

from oasis_drivers.hardware.config import CameraConfig
from oasis_drivers.hardware.config import CameraImplementation
from oasis_drivers.hardware.config import HostHardwareConfig
from oasis_drivers.hardware.hosts import get_host_hardware_config
from oasis_drivers.launch.driver_nodes import DriverNodes
from oasis_drivers.launch.fastdds import configure as configure_fastdds
from oasis_home.utils.smarthome_config import SmarthomeConfig


################################################################################
# Smarthome parameters
################################################################################


CONFIG: SmarthomeConfig = SmarthomeConfig()

# Get the hostname
HOSTNAME: str = CONFIG.HOSTNAME

# Host aliases
HOST_ID: str = CONFIG.HOST_ID

# Zone configuration
ZONE_ID: str = CONFIG.ZONE_ID

# TODO: Select camera name from configuration
SLAM_CAMERA_NAME: str = (
    "imx708_wide__base_axi_pcie_120000_rp1_i2c_80000_imx708_1a_1920x1080_2304x1296_BGGR_PISP_COMP1_RAW"
)

print(f"Launching perception on {HOSTNAME} in zone {ZONE_ID}")


################################################################################
# Launch description
################################################################################


def world_camera(camera: str) -> ComposableNode:
    """Estimate the optical pose from the camera's local, calibrated grid."""
    return ComposableNode(
        namespace=f"/oasis/{camera}",
        package="oasis_visualization",
        plugin="oasis_visualization::WorldCamera",
        name="world_camera",
        parameters=[{"camera": camera}],
        extra_arguments=[{"use_intra_process_comms": True}],
    )


def optical_relay(camera: str, source: str, destination: str) -> Node:
    """Share one wireless uplink between local and wired consumers."""
    return Node(
        namespace="/oasis/vision",
        package="oasis_perception_py",
        executable="packet_relay",
        name=f"{camera}_packet_relay",
        remappings=[
            ("input", f"/oasis/{source}"),
            ("output", f"/oasis/{destination}"),
        ],
        output="screen",
        respawn=True,
        respawn_delay=2.0,
    )


def add_gpu_pose(
    nodes: list[ComposableNode],
    camera: str,
    resolution: str,
    model: str,
    hevc_options: str,
    *,
    scene: bool = False,
) -> None:
    """Share Precision's decoded frames with MediaPipe and its overlay."""
    namespace: str = f"/oasis/{camera}/{resolution}"
    output: str = "annotated" if scene else "pose_image"
    renderer: str = "ImageAnnotator" if scene else "DepthPoseRenderer"
    nodes.extend(
        [
            ComposableNode(
                namespace=namespace,
                package="oasis_perception_cpp",
                plugin="oasis_perception::PoseLandmarkerComponent",
                name=f"pose_landmarker_{camera}",
                parameters=[{"pose_model": model, "use_gpu": True, "lazy_input": True}],
                remappings=[("image", "image_raw")],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
            ComposableNode(
                namespace=namespace,
                package="oasis_visualization",
                plugin=f"oasis_visualization::{renderer}",
                name=f"pose_renderer_{camera}",
                parameters=[
                    {
                        **({"scene_view": camera} if scene else {}),
                        "presentation_delay_ms": 100,
                        # Confirm arrivals and bridge brief misses at 15 Hz.
                        "confirm_new_pose": scene,
                        "max_pose_age_ms": 400 if scene else 300,
                        f"{output}.enable_pub_plugins": [
                            "image_transport/raw",
                            "image_transport/compressed",
                            "image_transport/h265",
                        ],
                        f"{output}.h265.encoder_av_options": hevc_options,
                        f"{output}.h265.cv_bridge_target_format": "bgr8",
                    }
                ],
                remappings=[("image", "image_raw")],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
        ]
    )


def add_train_renderer(
    nodes: list[ComposableNode], camera: str, hevc_options: str
) -> None:
    """Draw on the detection grid, native for Desk and Full for Falcon."""
    desk: bool = camera == "desk"
    remaps: list[tuple[str, str]] = (
        [("image", "image_raw")]
        if desk
        else [("image", "image_rect_full"), ("apriltags", "apriltags_full")]
    )
    nodes.append(
        ComposableNode(
            namespace=f"/oasis/{camera}/hd",
            package="oasis_visualization",
            plugin="oasis_visualization::ImageAnnotator",
            name="train_renderer_desk" if desk else "train_renderer",
            remappings=remaps,
            parameters=[
                {
                    "scene_view": camera,
                    # Keep the original deadline as a fallback for late
                    # detections. Desk can submit a complete scene early.
                    "presentation_delay_ms": 110,
                    "hud_visibility": True,
                    # At 15 Hz bridge four Desk misses without delaying the
                    # video. Confirm arrivals so a single hit cannot flash.
                    "confirm_new_pose": desk,
                    "max_pose_age_ms": 300 if desk else 180,
                    "train_image.enable_pub_plugins": [
                        "image_transport/raw",
                        "image_transport/h265",
                    ],
                    "train_image.h265.encoder_av_options": hevc_options,
                    "train_image.h265.cv_bridge_target_format": "bgr8",
                }
            ],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
    )


def add_registration_detector(
    ld: LaunchDescription, nodes: list[ComposableNode], camera: str
) -> None:
    """Keep the exact-exposure detector off the decoder and pose GPU queue."""
    falcon = camera == "falcon"
    name = (
        "apriltag_detector_falcon_apriltags_full"
        if falcon
        else f"apriltag_detector_{camera}"
    )
    image = "falcon/hd/image_rect_full" if falcon else f"{camera}/hd/image_raw"
    # CameraSubscriber resolves the camera_info name from the remapped image.
    info_source = "falcon/hd/camera_info" if falcon else "camera_info"
    info = image + "/camera_info" if falcon else f"{camera}/hd/camera_info"
    topic = "falcon/hd/apriltags_full" if falcon else f"{camera}/hd/apriltags"
    for suffix, output, params in detectors(nodes, name, topic, publish_tf=False):
        ld.add_action(
            Node(
                namespace="/oasis",
                package="apriltag_ros",
                executable="apriltag_node",
                name=name + suffix,
                additional_env={"CUDA_VISIBLE_DEVICES": "-1"},
                parameters=[
                    {
                        "image_transport": "raw",
                        **params,
                        "max_hamming": 2,
                        "pose_estimation_method": "",
                        "qos_profile": "sensor_data",
                        "detector.threads": 5 if falcon else 4,
                        "detector.local_search": True,
                        "detector.decimate": 1.0,
                        "detector.refine": True,
                    }
                ],
                remappings=[
                    ("image_rect", image),
                    (info_source, info),
                    ("detections", output),
                ],
                output="screen",
                respawn=True,
                respawn_delay=2.0,
            )
        )


def add_mac_camera(
    ld: LaunchDescription,
    nodes: list[ComposableNode],
    camera: str,
    source: str,
    width: int,
    height: int,
) -> None:
    """Decode the native HD packets once and share the original HEVC stream."""
    packets: str = f"{camera}/hd/image_raw/h265"
    ld.add_action(optical_relay(camera, source, packets))
    PerceptionDescriptions.add_image_downscaler(
        nodes,
        [camera],
        input_topic="image_raw",
        input_resolution="",
        output_resolution="hd",
        image_transport="h265",
        max_width=width,
        max_height=height,
        output_transports=("raw", "compressed"),
        transport_parameters={
            # Decode HEVC with native NVDEC to avoid CUVID's display queue
            f"{camera}.image_raw.h265.decoders.hevc": "hevc",
            f"{camera}.image_raw.h265.output_encoding": "bgr8",
            f"{camera}.image_raw.h265.decoder_av_options": (
                "hwaccel:cuda,threads:1,flags:+low_delay"
            ),
        },
        transport_remappings=[(source, packets)],
        intra_process=True,
    )


def add_desk_camera(ld: LaunchDescription, nodes: list[ComposableNode]) -> None:
    add_mac_camera(ld, nodes, "desk", DESK.packets, 1920, 1080)
    add_registration_detector(ld, nodes, "desk")
    for resolution, width, height in (("hd720", 1280, 720), ("sd", 640, 360)):
        PerceptionDescriptions.add_image_downscaler(
            nodes,
            ["desk"],
            input_topic="image_raw",
            input_resolution="hd",
            output_resolution=resolution,
            image_transport="raw",
            max_width=width,
            max_height=height,
            intra_process=True,
        )
    for resolution in ("hd", "sd"):
        PerceptionDescriptions.add_image_rectifier(
            nodes, ["desk"], input_resolution=resolution, image_transport="raw"
        )


def boxcar_flow(camera: str) -> Node:
    """Track the boxcar on this host using only the named camera."""
    return Node(
        namespace="/oasis/boxcar",
        name=f"flow_{camera}",
        package="oasis_visualization",
        executable="boxcar_flow",
        parameters=[{"camera": camera}],
        additional_env={"OPENCV_FOR_THREADS_NUM": "2"},
        output="screen",
        respawn=True,
        respawn_delay=2.0,
    )


def launch_vision(context: LaunchContext) -> list[LaunchDescription]:
    stream: str = LaunchConfiguration("falcon_stream").perform(context)
    mode: str = os.environ.get("OASIS_BOXCAR_OPTICAL", "1")
    relay: bool = mode in ("1", "shadow")
    optical: bool = mode == "1"
    hd_packets: str = "falcon/hd/image_raw/h264"
    video: bool = stream in ("h264", "h265")
    nodes: list[ComposableNode] = []
    PerceptionDescriptions.add_image_downscaler(
        nodes,
        ["falcon"],
        input_topic="image_raw",
        input_resolution="",
        output_resolution="hd",
        image_transport=stream,
        max_width=1920,
        max_height=1080,
        # Only the packet relay may publish the H.264 stream we decode here
        output_transports=(
            ("raw", "compressed", "compressedDepth", "h265", "theora", "zstd")
            if relay
            else ()
        ),
        transport_parameters=(
            {
                # At 1080p15 Falcon's low-delay H.264 decodes on a single
                # CPU thread faster than the CUDA download alone on Precision.
                f"falcon.image_raw.{stream}.decoders.h264": "h264",
                f"falcon.image_raw.{stream}.decoders.hevc": "hevc_cuvid",
                f"falcon.image_raw.{stream}.output_encoding": "bgr8",
                f"falcon.image_raw.{stream}.decoder_av_options": (
                    "threads:1,flags:+low_delay"
                    if stream == "h264"
                    else "flags:+low_delay"
                ),
            }
            if video
            else None
        ),
        # The direct H.264 path has its own camera info. The image transport
        # plugins use the camera's shared calibration topic
        transport_remappings=(
            [("falcon/camera_info", FALCON.calibration)]
            + ([(FALCON.packets, hd_packets)] if relay else [])
            if stream == "h264"
            else None
        ),
        intra_process=True,
    )

    # Reuse the decoded HD camera pair for both smaller images
    for resolution, width, height in (("hd720", 1280, 720), ("sd", 640, 360)):
        PerceptionDescriptions.add_image_downscaler(
            nodes,
            ["falcon"],
            input_topic="image_raw",
            input_resolution="hd",
            output_resolution=resolution,
            image_transport="raw",
            max_width=width,
            max_height=height,
            intra_process=True,
        )

    # Disable NVENC's output queue and keep thin overlay lines legible.
    hevc_options: str = "tune:ull,zerolatency:1,delay:0,rc:constqp,qp:23"
    add_gpu_pose(nodes, "falcon", "sd", "full", hevc_options)

    for resolution in ("hd", "sd"):
        PerceptionDescriptions.add_image_rectifier(
            nodes, ["falcon"], input_resolution=resolution, image_transport="raw"
        )
    PerceptionDescriptions.add_apriltag_detector(
        nodes,
        ["falcon"],
        input_topic="image_rect",
        input_resolution="hd",
        image_transport="raw",
    )
    PerceptionDescriptions.add_monocular_slam(
        nodes,
        ["falcon"],
        image_transport="raw",
        camera_name=SLAM_CAMERA_NAME,
        input_resolution="hd720",
        hud_visibility=True,
    )
    # Preserve the HD aliases without sending the SLAM messages between processes.
    nodes.append(
        ComposableNode(
            namespace="/oasis/falcon",
            package="oasis_perception_cpp",
            plugin="oasis_perception::SlamResolutionRelayComponent",
            name="slam_resolution_relay_hd720_to_hd",
            remappings=[
                ("input/pose", "hd720/slam_pose"),
                ("output/pose", "hd/slam_pose"),
                ("input/point_cloud", "hd720/slam_point_cloud"),
                ("output/point_cloud", "hd/slam_point_cloud"),
            ],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
    )
    # The HUD needs corners in the full projection. Keep map detections
    # on the standard rectified grid and publish tag transforms only once.
    PerceptionDescriptions.add_apriltag_visualizer(
        nodes,
        ["falcon"],
        input_image="image_rect_full",
        detections="apriltags_full",
        input_resolution="hd",
        output_image="apriltags_image",
        image_transport="raw",
        transport_parameters={
            "falcon.hd.apriltags_image.h265.encoder_av_options": hevc_options,
        },
    )
    PerceptionDescriptions.add_map_viz(
        nodes,
        ["falcon"],
        camera_name=SLAM_CAMERA_NAME,
        camera_resolution="hd",
        image_transport="raw",
        transport_parameters={
            "falcon.hd.slam_map_image.h265.encoder_av_options": hevc_options,
        },
    )

    ld = LaunchDescription([SetEnvironmentVariable("EGL_PLATFORM", "surfaceless")])
    # Analyze the actual full rectification including its black borders
    hd: str = "/oasis/falcon/hd"
    nodes.append(
        ComposableNode(
            namespace=hd,
            package="oasis_perception_cpp",
            plugin="oasis_perception::PoseLandmarkerComponent",
            name="train_landmarker",
            parameters=[{"pose_model": "full", "use_gpu": True, "lazy_input": True}],
            remappings=[("image", "image_rect_full")],
            extra_arguments=[{"use_intra_process_comms": True}],
        )
    )
    add_train_renderer(nodes, "falcon", hevc_options)
    add_registration_detector(ld, nodes, "falcon")
    add_desk_camera(ld, nodes)
    add_gpu_pose(nodes, "desk", "hd", "heavy", hevc_options)
    add_train_renderer(nodes, "desk", hevc_options)
    # Use the original 720p grid for Satellite registration and rendering.
    add_mac_camera(ld, nodes, "satellite", "satellite/image_raw/h265", 1280, 720)
    add_registration_detector(ld, nodes, "satellite")
    add_gpu_pose(nodes, "satellite", "hd", "heavy", hevc_options, scene=True)
    if optical:
        for camera in ("desk", "falcon", "hallway"):
            ld.add_action(boxcar_flow(camera))
        # Satellite shares its existing stripe search with its own flow worker
        ld.add_action(
            Node(
                namespace="/oasis/vision",
                package="oasis_visualization",
                executable="satellite_optical",
                output="screen",
                respawn=True,
                respawn_delay=2.0,
            )
        )
    if relay:
        if stream != "h264":
            raise ValueError("Falcon optical tracking requires the original H.264 feed")
        ld.add_action(optical_relay("falcon", FALCON.packets, hd_packets))
    if not optical:
        for camera, feed in FIXED_CAMERAS.items():
            nodes.append(observer_decoder(camera, feed))
    # Keep the grid on small previews of Precision's local images
    nodes.append(
        ComposableNode(
            namespace="/oasis",
            package="oasis_perception_cpp",
            plugin="oasis_perception::ImagePreviewPublisher",
            name="vision_preview",
            parameters=[
                {
                    "topics": [
                        "desk/hd/train_image",
                        "desk/hd/pose_image",
                        "desk/sd/image_raw",
                        "falcon/hd/train_image",
                        "falcon/sd/image_raw",
                        "falcon/sd/pose_image",
                        "satellite/hd/annotated",
                    ],
                    "enable_video": True,
                    "max_height": 128,
                }
            ],
        )
    )
    nodes.append(world_camera("falcon"))
    nodes.append(world_camera("desk"))
    nodes.append(world_camera("satellite"))
    PerceptionDescriptions.add_perception_components(ld, "vision", nodes)
    if not optical:
        # Legacy boxcar comparisons consume the same WorldCamera pose.
        ld.add_action(
            Node(
                namespace=hd,
                package="oasis_perception_py",
                executable="train_observer",
                output="screen",
            )
        )
    return [ld]


def generate_launch_description() -> LaunchDescription:
    configure_fastdds()
    ld = LaunchDescription()

    # Vision pipeline
    if HOST_ID == "vision":
        ld.add_action(
            DeclareLaunchArgument(
                "falcon_stream",
                default_value=EnvironmentVariable(
                    "OASIS_FALCON_STREAM", default_value="h264"
                ),
                choices=["compressed", "h264", "h265"],
                description="Falcon camera transport on the Wi-Fi link",
            )
        )
        ld.add_action(OpaqueFunction(function=launch_vision))
        return ld

    composable_nodes: list[ComposableNode] = []

    if HOST_ID == "satellite":
        composable_nodes.append(
            ComposableNode(
                namespace="/oasis",
                package="oasis_perception_cpp",
                plugin="oasis_perception::ImagePreviewPublisher",
                name="satellite_preview",
                parameters=[
                    {
                        "topics": ["satellite/image_raw"],
                        "enable_video": True,
                        "max_height": 128,
                    }
                ],
            )
        )

    if HOST_ID == "macbook":
        # Keep the separate Hallway relay for remote video consumers
        ld.add_action(
            Node(
                namespace="/oasis/macbook/demo/hallway",
                package="oasis_perception_py",
                executable="pose_landmarker",
                name="demo_pose_hallway",
                output="screen",
                # The Mac Metal pose delegate retains an IOSurface per frame.
                # Video encoding and decoding use independent hardware paths.
                parameters=[
                    {
                        "image_transport": "compressed",
                        "lazy_input": True,
                        "use_gpu": False,
                    }
                ],
                remappings=[("image", "/oasis/hallway/sd/image_color")],
            )
        )

        # Keep the JPEG pose worker idle until a video reader connects
        ld.add_action(
            Node(
                namespace="/oasis/macbook/demo/hallway",
                package="image_transport",
                executable="republish",
                name="demo_video_hallway",
                parameters=[
                    {
                        "in_transport": "compressed",
                        "pose_image.enable_pub_plugins": [
                            "image_transport/h264",
                            "image_transport/h265",
                        ],
                    }
                ],
                remappings=[("in", "pose_image"), ("out", "pose_image")],
            )
        )

    if HOST_ID == "oceanplatform":
        if os.environ.get("OASIS_BOXCAR_OPTICAL", "1") == "1":
            ld.add_action(boxcar_flow("station"))
        ld.add_action(
            Node(
                namespace="/oasis/train_hud",
                package="oasis_perception_py",
                executable="hud_visibility",
                respawn=True,
                respawn_delay=2.0,
            )
        )
        # Decode the original Pi packets once for all local Station readers
        PerceptionDescriptions.add_image_downscaler(
            composable_nodes,
            ["station"],
            input_topic="image_raw",
            input_resolution="",
            output_resolution="sd",
            image_transport=STATION.transport,
            max_width=640,
            max_height=480,
            output_transports=("raw", "compressed"),
            transport_parameters={
                "station.image_raw.h264.decoders.h264": "h264",
                "station.image_raw.h264.output_encoding": "bgr8",
                "station.image_raw.h264.decoder_av_options": "hwaccel:vaapi,flags:+low_delay",
            },
            transport_remappings=[("station/camera_info", STATION.calibration)],
            # Mixed raw image_transport readers received two copies per stamp
            # with intra-process publication on the deployed ROS overlay
            intra_process=False,
        )

        PerceptionDescriptions.add_image_rectifier(
            composable_nodes,
            ["station"],
            input_resolution="sd",
            image_transport="raw",
            publish_standard=False,
        )

        # Checkerboard detection
        PerceptionDescriptions.add_checkerboard_detector(
            composable_nodes,
            system_id="station",
            camera_model="pinhole",
            input_resolution="sd",
            image_transport="raw",
        )

        """
        # Reuse the local Station JPEG relay for Falcon's battery gauge
        ld.add_action(
            Node(
                namespace="/oasis/station",
                package="oasis_perception_py",
                executable="battery_gauge",
                # Measured on Station at 15 Hz. Allow one exposure of edge
                # timing uncertainty on either side of the measured range.
                parameters=[
                    {
                        "flash_min_period_s": 0.86,
                        "flash_max_period_s": 1.08,
                        "flash_min_phase_s": 0.39,
                    }
                ],
                output="screen",
                remappings=[
                    ("image/compressed", "sd/image_raw/compressed"),
                    ("visual_battery_state", "/oasis/falcon/visual_battery_state"),
                ],
            )
        )
        """

        # A custom installation replaces the whole survey profile. Do not
        # silently apply Motor 01 dynamics to a different installation.
        root = Path(__file__).resolve().parent
        if root.name == "launch":
            root = root.parent
        registration = os.environ.get("OASIS_BOXCAR_REGISTRATION") or str(
            root / "config/train_tracker.yaml"
        )
        if not Path(registration).is_file():
            raise FileNotFoundError(registration)
        composable_nodes.append(
            ComposableNode(
                namespace="/oasis/boxcar",
                package="oasis_visualization",
                plugin="oasis_visualization::TrainTracker",
                name="train_tracker",
                parameters=[
                    registration,
                    {
                        "depth_transport": os.environ.get(
                            "OASIS_DEPTH_TRANSPORT", "metric_qhd_v1"
                        )
                    },
                ],
            )
        )

        composable_nodes.append(
            ComposableNode(
                namespace="/oasis/station/sd",
                package="oasis_visualization",
                plugin="oasis_visualization::ImageAnnotator",
                name="station_renderer",
                remappings=[("image", "image_raw")],
                parameters=[
                    {
                        "scene_view": "station",
                        "presentation_delay_ms": 67,
                        "train_image.enable_pub_plugins": ["image_transport/raw"],
                    }
                ],
                # Share the decoder's native frames with the other SD readers
                # through DDS to avoid duplicate exposures.
                extra_arguments=[{"use_intra_process_comms": False}],
            )
        )

        composable_nodes.append(
            ComposableNode(
                namespace="/oasis",
                package="oasis_perception_cpp",
                plugin="oasis_perception::ImagePreviewPublisher",
                name="station_preview",
                parameters=[
                    {
                        "topics": ["station/sd/train_image"],
                        "enable_video": True,
                        "max_height": 128,
                    }
                ],
            )
        )

        survey: Path = Path.home() / ".config/oasis/landmark_map.yaml"
        composable_nodes.append(
            ComposableNode(
                namespace="/oasis",
                package="oasis_visualization",
                plugin="oasis_visualization::LandmarkMap",
                parameters=[str(survey)] if survey.is_file() else [],
                name="landmark_map",
            )
        )
        composable_nodes.append(world_camera("station"))

    # Hallway pipeline
    kinect: CameraConfig | None = None
    if ZONE_ID == CONFIG.KINECT_V2_ZONE_ID:
        hardware: HostHardwareConfig = get_host_hardware_config(HOST_ID, ZONE_ID)
        if ZONE_ID in CONFIG.CAMERA_ZONES:
            kinect = next(
                (
                    camera
                    for camera in hardware.cameras
                    if camera.enabled
                    and camera.implementation is CameraImplementation.KINECT_V2
                ),
                None,
            )
        if kinect is not None:
            DriverNodes.add_camera(
                ld, composable_nodes, kinect, ZONE_ID, CONFIG.KINECT_V2_ZONE_ID
            )
            composable_nodes.append(hallway_encoder())
            if HOST_ID == "nas":
                composable_nodes.append(world_camera("hallway"))
                composable_nodes.append(
                    ComposableNode(
                        namespace="/oasis/hallway/qhd",
                        package="oasis_visualization",
                        plugin="oasis_visualization::MetricPublisher",
                        name="metric_depth",
                        extra_arguments=[{"use_intra_process_comms": True}],
                    )
                )

        PerceptionDescriptions.add_image_downscaler(
            composable_nodes,
            [ZONE_ID],
            input_topic="image_color",
            input_resolution="qhd",
            output_resolution="sd",
            image_transport="raw",
            max_width=640,
            max_height=480,
            output_camera_info="color_camera_info",
            intra_process=kinect is not None,
            output_transports=("raw", "compressed"),
        )

        # SD registered color uses the depth grid. Use the separate RGB
        # downscaler and its own camera model for the display projections.
        crop_previews: list[str] = []
        for resolution in ("hd", "qhd", "sd"):
            for source in (
                ("image_color",)
                if resolution == "sd"
                else ("image_color", "image_mono")
            ):
                PerceptionDescriptions.add_image_rectifier(
                    composable_nodes,
                    [ZONE_ID],
                    input_resolution=resolution,
                    image_transport="raw",
                    input_topic=source,
                    camera_info=(
                        "color_camera_info" if resolution == "sd" else "camera_info"
                    ),
                    publish_standard=False,
                    publish_full=False,
                )
                crop_previews.append(f"{resolution}/{source}_rect_crop")

        preview_topics: list[str] = [
            f"{resolution}/{image}"
            for resolution in ("hd", "qhd")
            for image in (
                "image_color",
                "image_color_rect",
                "image_mono",
                "image_mono_rect",
                "image_depth_rect",
            )
        ] + [
            f"sd/{image}"
            for image in (
                "image_color",
                "image_color_rect",
                "image_depth",
                "image_depth_rect",
                "image_ir",
                "image_ir_rect",
            )
        ]
        if kinect is not None and kinect.publish_viridis:
            preview_topics.append("hd/annotated")
        composable_nodes.append(
            ComposableNode(
                namespace=f"/oasis/{ZONE_ID}",
                package="oasis_perception_cpp",
                plugin="oasis_perception::ImagePreviewPublisher",
                name="hallway_preview",
                # Intel VAAPI requires at least 128 rows for HEVC
                parameters=[
                    {
                        "topics": preview_topics + crop_previews,
                        "enable_video": True,
                        "max_height": 128,
                    }
                ],
            )
        )

        # Native SD infrared and colorized depth share sd/camera_info.
        # HD and QHD depth are already registered on a pinhole grid.
        if kinect is not None:
            sd_sources: dict[str, str] = {"image_ir": "image_ir_rect"}
            if kinect.publish_viridis:
                sd_sources["image_depth_viridis"] = "image_depth_rect_viridis"
            sd_previews: list[str] = []
            for source, output in sd_sources.items():
                PerceptionDescriptions.add_image_rectifier(
                    composable_nodes,
                    [ZONE_ID],
                    input_resolution="sd",
                    image_transport="raw",
                    input_topic=source,
                    output_topic=output,
                    publish_standard=False,
                    publish_full=False,
                )
                sd_previews.append(f"sd/{output}_crop")

            composable_nodes.append(
                ComposableNode(
                    namespace=f"/oasis/{ZONE_ID}",
                    package="oasis_perception_cpp",
                    plugin="oasis_perception::ImagePreviewPublisher",
                    name="hallway_sd_rect_preview",
                    parameters=[
                        {
                            "topics": sd_previews,
                            "max_height": 128,
                            "enable_video": False,
                        }
                    ],
                )
            )

        # Keep the four colorized depth tiles alongside the numerical previews.
        # Preview publishers poll DDS with take(), so leave their inputs on DDS.
        if kinect is not None and kinect.publish_viridis:
            composable_nodes.append(
                ComposableNode(
                    namespace=f"/oasis/{ZONE_ID}",
                    package="oasis_perception_cpp",
                    plugin="oasis_perception::ImagePreviewPublisher",
                    name="hallway_viridis_preview",
                    parameters=[
                        {
                            "topics": [
                                "hd/image_depth_rect_viridis",
                                "qhd/image_depth_rect_viridis",
                                "sd/image_depth_viridis",
                                "sd/image_depth_rect_viridis",
                            ],
                            "max_height": 128,
                            "enable_video": True,
                        }
                    ],
                )
            )

            # Rectified mono and registered HD depth share the same pixel grid.
            # Only corners and IDs are needed, so avoid publishing tag transforms.
            PerceptionDescriptions.add_apriltag_detector(
                composable_nodes,
                [ZONE_ID],
                input_topic="image_mono_rect",
                input_resolution="hd",
                image_transport="raw",
                estimate_pose=False,
                intra_process=True,
            )
            composable_nodes.append(
                ComposableNode(
                    namespace=f"/oasis/{ZONE_ID}/hd",
                    package="oasis_visualization",
                    plugin="oasis_visualization::HallwayRegistration",
                    name="hallway_registration",
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )
            composable_nodes.append(
                ComposableNode(
                    namespace=f"/oasis/{ZONE_ID}/hd",
                    package="oasis_visualization",
                    plugin="oasis_visualization::ImageAnnotator",
                    name="image_annotator",
                    remappings=[
                        ("image", "image_depth_rect_viridis"),
                        ("train_hud/h265", "/oasis/train_hud/screen/h265"),
                    ],
                    parameters=[
                        {
                            "scene_view": "hallway",
                            "train_hud.h265.decoders.hevc": "hevc",
                            "train_hud.h265.decoder_av_options": "hwaccel:vaapi,flags:+low_delay",
                            "presentation_delay_ms": 67,
                            "max_pose_age_ms": 300,
                            "confirm_new_pose": True,
                            "annotated.enable_pub_plugins": [
                                "image_transport/raw",
                                "image_transport/compressed",
                                "image_transport/h264",
                                "image_transport/h265",
                            ],
                            "annotated.h264.encoder": "h264_vaapi",
                            "annotated.h264.encoder_av_options": "async_depth:1",
                            "annotated.h264.vaapi_rgb_conversion": True,
                            "annotated.h264.max_b_frames": 0,
                            "annotated.h264.cv_bridge_target_format": "bgr8",
                            "annotated.h265.cv_bridge_target_format": "bgr8",
                        }
                    ],
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )

        # Each resolution owns its graph and publishes in the source frame.
        # Keep the Python worker selectable for installations without the adapter.
        backend: str = os.environ.get(
            "OASIS_POSE_BACKEND", "off" if HOST_ID == "nas" else "cpp"
        )
        if backend not in ("cpp", "python", "off"):
            raise ValueError("OASIS_POSE_BACKEND must be cpp, python, or off")
        if backend == "python":
            PerceptionDescriptions.add_pose_landmarker(
                ld,
                ZONE_ID,
                input_topic="image_color_rect",
                input_resolution="sd",
                image_transport="raw",
                lazy_input=True,
                landmarks_only=True,
                use_lite_model=True,
            )

            ld.add_action(
                Node(
                    namespace=f"/oasis/{ZONE_ID}/hd",
                    package="oasis_perception_py",
                    executable="pose_landmarker",
                    name="pose_landmarker_hallway_hd",
                    output="screen",
                    parameters=[
                        {
                            "lazy_input": True,
                            "landmarks_only": True,
                            "use_lite_model": True,
                        }
                    ],
                    remappings=[("image", "pose_input/image_color_rect")],
                )
            )
        elif backend == "cpp":
            for resolution, source in (
                ("sd", "image_color_rect"),
                ("hd", "pose_input/image_color_rect"),
            ):
                pose_params: dict[str, bool | str] = {
                    "lazy_input": True,
                    "use_lite_model": resolution == "sd",
                    "use_gpu": HOST_ID == "nas" and resolution == "hd",
                }
                if pose_params["use_gpu"]:
                    pose_params["pose_model"] = "full"
                    pose_params["cpu_refinement"] = True
                composable_nodes.append(
                    ComposableNode(
                        namespace=f"/oasis/{ZONE_ID}/{resolution}",
                        package="oasis_perception_cpp",
                        plugin="oasis_perception::PoseLandmarkerComponent",
                        name=f"pose_landmarker_{ZONE_ID}_{resolution}",
                        parameters=[pose_params],
                        remappings=[("image", source)],
                        extra_arguments=[{"use_intra_process_comms": True}],
                    )
                )

    PerceptionDescriptions.add_perception_components(
        ld, HOST_ID, composable_nodes, has_kinect=kinect is not None
    )

    return ld
