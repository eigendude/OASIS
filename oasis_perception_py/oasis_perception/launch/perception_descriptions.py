################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from typing import Any
from typing import List

from launch.actions import TimerAction
from launch.launch_description import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from oasis_perception.utils.perception_paths import PerceptionPaths

from oasis_drivers.launch.driver_descriptions import DriverDescriptions
from oasis_home.utils.smarthome_config import SmarthomeConfig


################################################################################
# Smarthome parameters
################################################################################


CONFIG: SmarthomeConfig = SmarthomeConfig()

# The zone ID used for the Kinect V2 camera
KINECT_V2_ZONE_ID: str = CONFIG.KINECT_V2_ZONE_ID


################################################################################
# ROS parameters
################################################################################


ROS_NAMESPACE: str = "oasis"

CPP_PACKAGE_NAME: str = "oasis_perception_cpp"
PYTHON_PACKAGE_NAME: str = "oasis_perception_py"

# Component containers need logger names because one process can host many nodes
COMPONENT_CONSOLE_OUTPUT_FORMAT: str = "[{severity}] [{name}]: {message}"

# Give each component its own callback queue and two executor threads
COMPONENT_EXECUTOR_ARGS: tuple[str, ...] = (
    "--isolated",
    "--executor-type",
    "events-cbg",
    "--ros-args",
    "-p",
    "thread_num:=2",
)


################################################################################
# Node descriptions
################################################################################


class PerceptionDescriptions:
    #
    # Helper function
    #

    @staticmethod
    def add_perception_components(
        ld: LaunchDescription,
        container_id: str,
        composable_nodes: list[ComposableNode],
        *,
        has_kinect: bool = False,
    ) -> None:
        if not composable_nodes:
            return

        name: str = f"perception_container_{container_id}"
        environment: dict[str, str] = {
            "RCUTILS_CONSOLE_OUTPUT_FORMAT": COMPONENT_CONSOLE_OUTPUT_FORMAT,
        }
        if has_kinect:
            name = f"vision_container_{container_id}"
            environment.update(DriverDescriptions.kinect_environment())
            if container_id == "nas":
                # Ignore dark sensor noise below 24 grey levels on Hallway
                environment["APRILTAG_OPENCL"] = "1"
                environment["APRILTAG_OPENCL_MIN_CONTRAST"] = "24"

        load: LoadComposableNodes = LoadComposableNodes(
            target_container=f"/{ROS_NAMESPACE}/{name}",
            composable_node_descriptions=composable_nodes,
        )
        if container_id == "macbook":
            # The AVFoundation driver hosts the container. The load action
            # waits for its service even when perception launches first.
            ld.add_action(load)
            return

        perception_container: ComposableNodeContainer = ComposableNodeContainer(
            namespace=ROS_NAMESPACE,
            name=name,
            package="rclcpp_components",
            executable="component_container",
            output="screen",
            output_format="{line}",
            additional_env=environment,
            # Reduce noisy INFO logs when loading components while retaining node logs
            arguments=[
                *COMPONENT_EXECUTOR_ARGS,
                "--log-level",
                f"{ROS_NAMESPACE}.{name}:=warn",
            ],
            composable_node_descriptions=[],
        )
        ld.add_action(perception_container)
        ld.add_action(TimerAction(period=0.5, actions=[load]))

    @staticmethod
    def add_webcam_pose(composable_nodes: list[ComposableNode], zone_id: str) -> None:
        namespace: str = "/oasis/macbook/demo/macbook"
        # Both components consume the original BGR image with its capture stamp
        image: str = f"/oasis/{zone_id}/image_raw"
        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=namespace,
                    package="oasis_perception_cpp",
                    plugin="oasis_perception::PoseLandmarkerComponent",
                    name="demo_pose_macbook",
                    parameters=[
                        {
                            "lazy_input": True,
                            "use_lite_model": False,
                            "use_gpu": True,
                        }
                    ],
                    remappings=[("image", image)],
                    extra_arguments=[{"use_intra_process_comms": True}],
                ),
                ComposableNode(
                    namespace=namespace,
                    package="oasis_visualization",
                    plugin="oasis_visualization::DepthPoseRenderer",
                    name="webcam_pose_renderer",
                    parameters=[
                        {
                            "presentation_delay_ms": 100,
                            "max_pose_age_ms": 300,
                            "pose_image.enable_pub_plugins": [
                                "image_transport/raw",
                                "image_transport/compressed",
                                "image_transport/h264",
                                "image_transport/h265",
                            ],
                            "pose_image.h264.encoder": "h264_videotoolbox",
                            "pose_image.h264.encoder_av_options": "allow_sw:0,realtime:1",
                            "pose_image.h264.cv_bridge_target_format": "bgr8",
                            # Independent frames reduce Pi H.264 buffering and keep
                            # a lost reference from stalling HEVC playback.
                            "pose_image.h264.gop_size": 1,
                            "pose_image.h265.gop_size": 1,
                            "pose_image.h265.cv_bridge_target_format": "bgr8",
                        }
                    ],
                    remappings=[("image", image)],
                    extra_arguments=[{"use_intra_process_comms": True}],
                ),
            ]
        )

    #
    # AprilTag detector
    #

    @staticmethod
    def add_apriltag_detector(
        composable_nodes: list[ComposableNode],
        system_ids: List[str],
        input_topic: str,
        input_resolution: str,
        image_transport: str,
        *,
        camera_info: str = "camera_info",
        detections: str = "apriltags",
        estimate_pose: bool = True,
        intra_process: bool = False,
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""

        suffix: str = "" if detections == "apriltags" else f"_{detections}"
        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package="apriltag_ros",
                    plugin="AprilTagNode",
                    name=f"apriltag_detector_{system_id}{suffix}",
                    extra_arguments=[{"use_intra_process_comms": intra_process}],
                    parameters=[
                        {
                            "image_transport": image_transport,
                            "family": "36h11",
                            "size": 0.2,  # 200 mm tag edge size in meters (250mm total size with black border)
                            "max_hamming": 2,  # Good robustness/performance tradeoff
                            "pose_estimation_method": "pnp" if estimate_pose else "",
                            "qos_profile": "sensor_data",
                            #
                            # Tuning parameters
                            #
                            "detector.threads": 4,  # TODO: Detect this?
                            "detector.local_search": system_id == "falcon"
                            and detections == "apriltags_full",
                            "detector.decimate": 1.0,  # Process at full resolution
                            "detector.blur": 0.0,  # No blur before quad detection
                            "detector.refine": True,  # Refine edges (slightly slower, more accurate corners)
                            # How much sharpening to apply to the image used for decoding the tag bits.
                            # A small positive value (like 0.25) can help with low-contrast tags.
                            # Too high can amplify noise.
                            "detector.sharpening": 0.25,
                            "detector.debug": False,  # Disable writing debug images and info to disk
                            "profile": False,  # Noisy and useless in production
                        }
                    ],
                    remappings=[
                        # CameraSubscriber derives the info topic from the
                        # resolved image name before applying remaps.
                        (
                            (
                                "camera_info"
                                if camera_info == "camera_info"
                                else f"{system_id}/{RESOLUTION_PREFIX}camera_info"
                            ),
                            f"{system_id}/{RESOLUTION_PREFIX}{camera_info}",
                        ),
                        ("image_rect", f"{system_id}/{RESOLUTION_PREFIX}{input_topic}"),
                        ("detections", f"{system_id}/{RESOLUTION_PREFIX}{detections}"),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # AprilTag visualizer
    #

    @staticmethod
    def add_apriltag_visualizer(
        composable_nodes: list[ComposableNode],
        system_ids: List[str],
        input_image: str,
        input_resolution: str,
        output_image: str,
        image_transport: str,
        transport_parameters: dict[str, str] | None = None,
        *,
        detections: str = "apriltags",
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""

        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::AprilTagVizComponent",
                    name=f"apriltag_viz_{system_id}_from_{input_image}_to_{output_image}",
                    parameters=[
                        {
                            "system_id": system_id,
                            "image_transport": image_transport,
                            **(transport_parameters or {}),
                        }
                    ],
                    remappings=[
                        (
                            f"{system_id}_image",
                            f"{system_id}/{RESOLUTION_PREFIX}{input_image}",
                        ),
                        (
                            f"{system_id}_apriltags",
                            f"{system_id}/{RESOLUTION_PREFIX}{detections}",
                        ),
                        (
                            f"{system_id}_apriltags_image",
                            f"{system_id}/{RESOLUTION_PREFIX}{output_image}",
                        ),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Background modeler
    #

    @staticmethod
    def add_background_modeler(
        composable_nodes: list[ComposableNode], system_ids: List[str]
    ) -> None:
        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception_cpp::BackgroundModelerComponent",
                    name=f"background_modeler_{system_id}",
                    parameters=[{"system_id": system_id}],
                    remappings=[
                        (
                            f"{system_id}_image",
                            (
                                # Use different remappings for Kinect V2
                                f"{system_id}/sd/image_color"
                                if system_id == KINECT_V2_ZONE_ID
                                else f"{system_id}/image_rect"
                            ),
                        ),
                        (f"{system_id}_background", f"{system_id}/background"),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Background subtractor
    #

    @staticmethod
    def add_background_subtractor(
        composable_nodes: list[ComposableNode], system_ids: List[str]
    ) -> None:
        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception_cpp::BackgroundSubtractorComponent",
                    name=f"background_subtractor_{system_id}",
                    parameters=[{"system_id": system_id}],
                    remappings=[
                        (
                            f"{system_id}_image",
                            (
                                # Use different remappings for Kinect V2
                                f"{system_id}/sd/image_color"
                                if system_id == KINECT_V2_ZONE_ID
                                else f"{system_id}/image_rect"
                            ),
                        ),
                        (f"{system_id}_foreground", f"{system_id}/foreground"),
                        (f"{system_id}_subtracted", f"{system_id}/subtracted"),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Calibration node
    #

    @staticmethod
    def add_calibration(
        ld: LaunchDescription,
        system_id: str,
        camera_model: str,
        input_resolution: str = "",
        zone_id: str | None = None,
    ) -> None:
        camera_zone: str = zone_id or system_id
        RESOLUTION_PREFIX: str = f"{input_resolution}/" if input_resolution else ""

        # Get camera driver from smarthome configuration
        camera_driver: str = CONFIG.get_camera_driver(system_id)

        if camera_driver:
            camera_node: str = {
                "avfoundation": camera_zone,
                "libcamera": f"camera_ros_{system_id}",
                "v4l2": f"v4l2_camera_{system_id}",
            }[camera_driver]

            calibrator_node: Node = Node(
                namespace=ROS_NAMESPACE,
                package=PYTHON_PACKAGE_NAME,
                executable="camera_calibrator",
                name=f"camera_calibrator_{system_id}",
                output="screen",
                parameters=[{"camera_model": camera_model}],
                remappings=[
                    # Topics
                    (
                        "calibration_image",
                        f"{camera_zone}/{RESOLUTION_PREFIX}calibration_image",
                    ),
                    (
                        "calibration_status",
                        f"{camera_zone}/{RESOLUTION_PREFIX}calibration_status",
                    ),
                    ("image", f"{camera_zone}/{RESOLUTION_PREFIX}image_raw"),
                    # Services
                    ("camera/set_camera_info", f"{camera_node}/set_camera_info"),
                ],
            )
            ld.add_action(calibrator_node)

    #
    # Checkerboard detector
    #

    @staticmethod
    def add_checkerboard_detector(
        composable_nodes: list[ComposableNode],
        system_id: str,
        camera_model: str,
        input_resolution: str = "",
        image_transport: str = "",
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""

        # Get camera driver from smarthome configuration
        camera_driver: str = CONFIG.get_camera_driver(system_id)

        if camera_driver:
            parameters: dict[str, Any] = {
                "camera_model": camera_model,
                "checkerboard_width": 8,
                "checkerboard_height": 6,
                "check_cells": system_id == "station",
                "correct_shading": system_id == "station",
            }
            if image_transport:
                parameters["image_transport"] = image_transport

            checkerboard_detector_node: ComposableNode = ComposableNode(
                namespace=ROS_NAMESPACE,
                package=CPP_PACKAGE_NAME,
                plugin="oasis_perception::CheckerboardDetectorComponent",
                name=f"checkerboard_detector_{system_id}",
                parameters=[parameters],
                remappings=[
                    # Topics
                    (
                        "checkerboard_image",
                        f"{system_id}/{RESOLUTION_PREFIX}checkerboard_image",
                    ),
                    (
                        "checkerboard_status",
                        f"{system_id}/checkerboard_status",
                    ),
                    (
                        "checkerboard_detection",
                        f"{system_id}/checkerboard_detection",
                    ),
                    ("image", f"{system_id}/{RESOLUTION_PREFIX}image_raw"),
                ],
            )
            composable_nodes.append(checkerboard_detector_node)

    #
    # Image downscaler
    #

    @staticmethod
    def add_image_downscaler(
        composable_nodes: list[ComposableNode],
        system_ids: list[str],
        input_topic: str,
        input_resolution: str,
        output_resolution: str,
        image_transport: str,
        output_width: int = -1,
        output_height: int = -1,
        max_width: int = -1,
        max_height: int = -1,
        output_camera_info: str | None = None,
        output_transports: tuple[str, ...] = (),
        transport_parameters: dict[str, str] | None = None,
        transport_remappings: list[tuple[str, str]] | None = None,
        intra_process: bool = False,
    ) -> None:
        RESOLUTION_PREFIX: str = f"{input_resolution}/" if input_resolution else ""
        RESOLUTION_SUFFIX: str = f"_{output_resolution}" if output_resolution else ""

        size_params: dict[str, Any] = {}
        if output_width > 0:
            size_params["output_width"] = output_width
        if output_height > 0:
            size_params["output_height"] = output_height
        if max_width > 0:
            size_params["max_width"] = max_width
        if max_height > 0:
            size_params["max_height"] = max_height

        for system_id in system_ids:
            output_prefix: str = f"{system_id}/{output_resolution}"
            output_image: str = f"{output_prefix}/{input_topic}"
            parameters: dict[str, Any] = {
                "system_id": system_id,
                "image_transport": image_transport,
                "output_resolution": output_resolution,
                **size_params,
                **(transport_parameters or {}),
            }
            if output_transports:
                parameters[f"{output_image.replace('/', '.')}.enable_pub_plugins"] = [
                    f"image_transport/{transport}" for transport in output_transports
                ]
            remappings: list[tuple[str, str]] = [
                (f"{system_id}_image", f"{system_id}/{RESOLUTION_PREFIX}{input_topic}"),
                (f"{system_id}_image_{output_resolution}", output_image),
                *(transport_remappings or []),
            ]
            if output_camera_info:
                # CameraPublisher derives this sibling from the remapped image topic
                remappings.append(
                    (
                        f"{output_prefix}/camera_info",
                        f"{output_prefix}/{output_camera_info}",
                    )
                )
            composable_nodes.append(
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::ImageDownscalerComponent",
                    name=f"image_downscaler_{system_id}{RESOLUTION_SUFFIX}",
                    extra_arguments=[{"use_intra_process_comms": intra_process}],
                    parameters=[parameters],
                    remappings=remappings,
                )
            )

    #
    # Image rectifier
    #

    @staticmethod
    def add_image_rectifier(
        composable_nodes: list[ComposableNode],
        system_ids: list[str],
        input_resolution: str,
        image_transport: str,
        *,
        input_topic: str = "image_raw",
        output_topic: str | None = None,
        camera_info: str = "camera_info",
        publish_standard: bool = True,
        publish_full: bool = True,
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""
        RESOLUTION_SUFFIX = f"_{input_resolution}" if input_resolution else ""

        # Display projections use the native distorted pair. Keep the
        # calibrated projection used by detectors and registered depth separate.
        output: str = output_topic or (
            "image_rect" if input_topic == "image_raw" else f"{input_topic}_rect"
        )
        for system_id in system_ids:
            namespace: str = f"/{ROS_NAMESPACE}/{system_id}/{RESOLUTION_PREFIX}".rstrip(
                "/"
            )
            rules: list[tuple[str, str]] = [("image", input_topic)]
            if camera_info != "camera_info":
                rules.append(("camera_info", camera_info))
            composable_nodes.append(
                ComposableNode(
                    namespace=namespace,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::ImageRectifier",
                    name=f"rectify_{system_id}{RESOLUTION_SUFFIX}_{input_topic}",
                    parameters=[
                        {
                            "output": output,
                            "image_transport": image_transport,
                            "publish_full": publish_full,
                            **{
                                f"{output}_{mode}.enable_pub_plugins": [
                                    "image_transport/raw",
                                    "image_transport/compressed",
                                ]
                                for mode in (
                                    ("crop", "full") if publish_full else ("crop",)
                                )
                            },
                        }
                    ],
                    remappings=rules,
                    extra_arguments=[{"use_intra_process_comms": True}],
                )
            )

        if not publish_standard:
            return

        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name=f"rectify_node_{system_id}{RESOLUTION_SUFFIX}",
                    parameters=[
                        {
                            "interpolation": 1,  # Linear
                            "image_transport": image_transport,
                        },
                    ],
                    remappings=[
                        # Topics
                        ("camera_info", f"{system_id}/{RESOLUTION_PREFIX}camera_info"),
                        ("image", f"{system_id}/{RESOLUTION_PREFIX}image_raw"),
                        ("image_rect", f"{system_id}/{RESOLUTION_PREFIX}image_rect"),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Map visualization
    #

    @staticmethod
    def add_map_viz(
        composable_nodes: list[ComposableNode],
        system_ids: List[str],
        camera_name: str,
        camera_resolution: str,
        image_transport: str,
        transport_parameters: dict[str, str] | None = None,
    ) -> None:
        RESOLUTION_PREFIX = f"{camera_resolution}/" if camera_resolution else ""
        RESOLUTION_SUFFIX = f"_{camera_resolution}" if camera_resolution else ""

        settings_file: str | None = PerceptionPaths.find_orb_slam_oasis_settings(
            camera_name + RESOLUTION_SUFFIX
        )
        if settings_file is None:
            raise FileNotFoundError("ORB_SLAM_OASIS settings file not found.")

        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::MapVizComponent",
                    name=f"map_viz_{system_id}",
                    parameters=[
                        {"system_id": system_id},
                        {"settings_file": settings_file},
                        {"image_transport": image_transport},
                        transport_parameters or {},
                    ],
                    remappings=[
                        (
                            f"{system_id}_apriltags",
                            f"{system_id}/{RESOLUTION_PREFIX}apriltags",
                        ),
                        (
                            f"{system_id}_camera_info",
                            f"{system_id}/{RESOLUTION_PREFIX}camera_info",
                        ),
                        (
                            f"{system_id}_slam_pose",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_pose",
                        ),
                        (
                            f"{system_id}_slam_point_cloud",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_point_cloud",
                        ),
                        (
                            f"{system_id}_slam_map_image",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_map_image",
                        ),
                        (
                            f"{system_id}_image_raw",
                            f"{system_id}/{RESOLUTION_PREFIX}image_raw",
                        ),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Mesh viewer
    #

    @staticmethod
    def add_mesh_viewer(
        composable_nodes: list[ComposableNode],
        system_ids: list[str],
    ) -> None:
        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::MeshViewerComponent",
                    name=f"mesh_viewer_{system_id}",
                    parameters=[{"system_id": system_id}],
                    remappings=[
                        (
                            f"{system_id}_slam_mesh_image",
                            f"{system_id}/slam_mesh_image",
                        ),
                        (
                            f"{system_id}_slam_point_cloud",
                            f"{system_id}/slam_point_cloud",
                        ),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Monocular SLAM
    #

    @staticmethod
    def add_monocular_slam(
        composable_nodes: list[ComposableNode],
        system_ids: List[str],
        image_transport: str,
        camera_name: str,
        input_resolution: str,
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""
        RESOLUTION_SUFFIX = f"_{input_resolution}" if input_resolution else ""

        vocabulary_file: str | None = PerceptionPaths.find_orb_slam_oasis_vocabulary()
        if vocabulary_file is None:
            raise FileNotFoundError("ORB_SLAM_OASIS vocabulary file not found.")

        settings_file: str | None = PerceptionPaths.find_orb_slam_oasis_settings(
            camera_name + RESOLUTION_SUFFIX
        )
        if settings_file is None:
            raise FileNotFoundError("ORB_SLAM_OASIS settings file not found.")

        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::MonocularSlamComponent",
                    name=f"monocular_slam_{system_id}",
                    parameters=[
                        {
                            "system_id": system_id,
                            "image_transport": image_transport,
                            "vocabulary_file": vocabulary_file,
                            "settings_file": settings_file,
                        }
                    ],
                    remappings=[
                        (
                            f"{system_id}_image",
                            (
                                # Use different remappings for Kinect V2
                                f"{system_id}/sd/image_color"
                                if system_id == KINECT_V2_ZONE_ID
                                else f"{system_id}/{RESOLUTION_PREFIX}image_raw"
                            ),
                        ),
                        (
                            f"{system_id}_slam_point_cloud",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_point_cloud",
                        ),
                        (
                            f"{system_id}_slam_pose",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_pose",
                        ),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Monocular inertial SLAM
    #

    @staticmethod
    def add_monocular_inertial_slam(
        composable_nodes: list[ComposableNode],
        system_ids: List[str],
        image_transport: str,
        camera_name: str,
        input_resolution: str,
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""
        RESOLUTION_SUFFIX = f"_{input_resolution}" if input_resolution else ""

        vocabulary_file: str | None = PerceptionPaths.find_orb_slam_oasis_vocabulary()
        if vocabulary_file is None:
            raise FileNotFoundError("ORB_SLAM_OASIS vocabulary file not found.")

        settings_file: str | None = PerceptionPaths.find_orb_slam_oasis_settings(
            camera_name + RESOLUTION_SUFFIX
        )
        if settings_file is None:
            raise FileNotFoundError("ORB_SLAM_OASIS settings file not found.")

        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::MonocularInertialSlamComponent",
                    name=f"monocular_inertial_slam_{system_id}",
                    parameters=[
                        {
                            "system_id": system_id,
                            "image_transport": image_transport,
                            "vocabulary_file": vocabulary_file,
                            "settings_file": settings_file,
                        }
                    ],
                    remappings=[
                        (
                            f"{system_id}_image",
                            (
                                # Use different remappings for Kinect V2
                                f"{system_id}/sd/image_color"
                                if system_id == KINECT_V2_ZONE_ID
                                else f"{system_id}/{RESOLUTION_PREFIX}image_raw"
                            ),
                        ),
                        (f"{system_id}_imu", f"{system_id}/ahrs/imu_gravity"),
                        (
                            f"{system_id}_slam_point_cloud",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_point_cloud",
                        ),
                        (
                            f"{system_id}_slam_pose",
                            f"{system_id}/{RESOLUTION_PREFIX}slam_pose",
                        ),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Optical flow
    #

    @staticmethod
    def add_optical_flow(
        composable_nodes: list[ComposableNode],
        system_ids: List[str],
        image_transport: str,
    ) -> None:
        composable_nodes.extend(
            [
                ComposableNode(
                    namespace=ROS_NAMESPACE,
                    package=CPP_PACKAGE_NAME,
                    plugin="oasis_perception::OpticalFlowComponent",
                    name=f"optical_flow_{system_id}",
                    parameters=[
                        {
                            "system_id": system_id,
                            "image_transport": image_transport,
                        }
                    ],
                    remappings=[
                        (
                            f"{system_id}_image",
                            (
                                # Use different remappings for Kinect V2
                                f"{system_id}/sd/image_color"
                                if system_id == KINECT_V2_ZONE_ID
                                else f"{system_id}/sd/image_raw"
                            ),
                        ),
                        (f"{system_id}_flow_image", f"{system_id}/flow_image"),
                        (f"{system_id}_scene_score", f"{system_id}/scene_score"),
                    ],
                )
                for system_id in system_ids
            ]
        )

    #
    # Pose landmarker
    #

    @staticmethod
    def add_pose_landmarker(
        ld: LaunchDescription,
        zone_id: str,
        input_topic: str,
        input_resolution: str,
        image_transport: str,
        image_transport_config: str = "",
        rgb_overlay: bool = False,
        additional_env: dict[str, str] | None = None,
        lazy_input: bool = False,
        landmarks_only: bool = False,
        use_lite_model: bool = False,
    ) -> None:
        RESOLUTION_PREFIX = f"{input_resolution}/" if input_resolution else ""

        node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="pose_landmarker",
            name=f"pose_landmarker_{zone_id}",
            output="screen",
            additional_env=additional_env,
            parameters=[
                {
                    "image_transport": image_transport,
                    "image_transport_config": image_transport_config,
                    "rgb_overlay": rgb_overlay,
                    "lazy_input": lazy_input,
                    "landmarks_only": landmarks_only,
                    **({"use_lite_model": True} if use_lite_model else {}),
                }
            ],
            remappings=[
                # Topics
                ("camera_scene", f"{zone_id}/{RESOLUTION_PREFIX}camera_scene"),
                ("image", f"{zone_id}/{RESOLUTION_PREFIX}{input_topic}"),
                ("pose_landmarks", f"{zone_id}/{RESOLUTION_PREFIX}pose_landmarks"),
                ("pose_image", f"{zone_id}/{RESOLUTION_PREFIX}pose_image"),
            ],
        )
        ld.add_action(node)

    #
    # Pose renderer
    #

    @staticmethod
    def add_pose_renderer(
        ld: LaunchDescription, zone_ids: list[str], host_id: str
    ) -> None:
        """
        Launch a pose_renderer that subscribes to multiple
        /oasis/<zone>/pose topics and publishes transparent
        overlays on /oasis/<zone>/pose_image_<host_id>.
        """
        node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="pose_renderer",
            name=f"pose_renderer_{host_id}",
            output="screen",
            parameters=[
                {"host_id": host_id},
                {"zone_ids": zone_ids},
            ],
        )
        ld.add_action(node)

    #
    # SLAM resolution relay
    #

    @staticmethod
    def add_slam_resolution_relay(
        ld: LaunchDescription,
        system_ids: list[str],
        input_resolution: str,
        output_resolution: str,
    ) -> None:
        node: Node = Node(
            namespace=ROS_NAMESPACE,
            package=PYTHON_PACKAGE_NAME,
            executable="slam_resolution_relay",
            name=f"slam_resolution_relay_{input_resolution}_to_{output_resolution}",
            output="screen",
            parameters=[
                {"system_ids": system_ids},
                {"input_resolution": input_resolution},
                {"output_resolution": output_resolution},
            ],
        )
        ld.add_action(node)
