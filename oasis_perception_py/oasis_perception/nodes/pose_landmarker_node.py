################################################################################
#
#  Copyright (C) 2025-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import os
import sys
from array import array
from dataclasses import dataclass
from threading import Lock
from typing import Any

import cv2
import cv_bridge
import numpy as np
import rclpy.node
from ament_index_python import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from image_transport_py import ImageTransport
from mediapipe import Image as MediapipeImage  # type: ignore[attr-defined]
from mediapipe import ImageFormat as MediapipeImageFormat  # type: ignore[attr-defined]
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
from message_filters import ApproximateTimeSynchronizer
from message_filters import Subscriber
from oasis_perception.src.pose.depth_mask import prepare_masked_inference
from oasis_perception.src.pose.depth_mask import render_registered_depth
from oasis_perception.utils.bounding_box_smoother import BoundingBoxSmoother
from oasis_perception.utils.latest_frame_worker import LatestFrameWorker
from oasis_perception.utils.pose_drawing import draw_pose_landmarks
from rclpy.logging import LoggingSeverity
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.qos import qos_profile_default
from rclpy.subscription import Subscription
from rclpy.timer import Timer
from sensor_msgs.msg import CompressedImage as CompressedImageMsg
from sensor_msgs.msg import Image as ImageMsg
from std_msgs.msg import Header as HeaderMsg

from oasis_msgs.msg import BoundingBox as BoundingBoxMsg
from oasis_msgs.msg import CameraScene as CameraSceneMsg
from oasis_msgs.msg import Landmark as LandmarkMsg
from oasis_msgs.msg import PoseLandmarks as PoseLandmarksMsg
from oasis_msgs.msg import PoseLandmarksArray as PoseLandmarksArrayMsg


################################################################################
# ROS parameters
################################################################################


# ROS package name
PACKAGE_NAME = "oasis_perception_py"

# Default node name
NODE_NAME = "pose_landmarker"

# Parameters
IMAGE_TRANSPORT_PARAM = "image_transport"
IMAGE_TRANSPORT_DEFAULT = "raw"
IMAGE_TRANSPORT_CONFIG_PARAM = "image_transport_config"
PUBLISH_POSE_IMAGE_PARAM = "publish_pose_image"
PUBLISH_POSE_IMAGE_DEFAULT = True
USE_GPU_PARAM = "use_gpu"
LAZY_INPUT_PARAM = "lazy_input"
DEMAND_CHECK_SECONDS = 0.25

# Maximum color/depth capture skew at the Kinect's 30 Hz depth cadence
DEPTH_SYNC_SLOP_SECONDS: float = 1.0 / 30

# Maximum capture-time difference for reusing a pose on a newer depth frame
MAX_DEPTH_POSE_AGE_NS: int = 150_000_000

# Subscribers
IMAGE_SUB_TOPIC = "image"

# Publishers
CAMERA_SCENE_TOPIC = "camera_scene"
POSE_IMAGE_TOPIC = "pose_image"
POSE_LANDMARKS_TOPIC = "pose_landmarks"

################################################################################
# Pose landmarker parameters
################################################################################


# Number of poses to detect
NUM_POSES = 5

# Maximum source frames retained for in-flight MediaPipe results
STAMP_MAP_MAX_SIZE = 4


Box = tuple[float, float, float, float]


@dataclass(frozen=True)
class DepthOverlay:
    """Landmarks and normalized boxes from one color capture in its optical frame."""

    stamp_ns: int
    frame_id: str
    result: vision.PoseLandmarkerResult
    boxes: tuple[Box, ...]


@dataclass
class PreparedFrame:
    """
    Frame converted for MediaPipe live-stream processing.

    timestamp_ms: ROS header timestamp in milliseconds, strictly increasing
    header: Original ROS header used for publishing result messages
    image_msg: Source image backing any zero-copy NumPy or MediaPipe views
    mp_image: MediaPipe image in an encoding accepted by the detector
    overlay_source: Owned RGB canvas for result-driven rendering
    """

    timestamp_ms: int
    header: HeaderMsg
    image_msg: ImageMsg | CompressedImageMsg
    mp_image: MediapipeImage
    overlay_source: np.ndarray | None


@dataclass
class RenderJob:
    """
    Annotated pose image render work queued outside the detector result path.

    result: MediaPipe pose result used for landmark overlay drawing
    image: RGB canvas or MediaPipe image for this timestamp
    header: Original ROS header used for the annotated image message
    """

    result: vision.PoseLandmarkerResult
    image: np.ndarray | MediapipeImage
    header: HeaderMsg


################################################################################
# ROS node
################################################################################


class PoseLandmarkerNode(rclpy.node.Node):
    def __init__(self) -> None:
        super().__init__(NODE_NAME)

        # Enable debug logging
        self.get_logger().set_level(LoggingSeverity.DEBUG)

        self.get_logger().info("Pose landmarker node initializing")

        # Declare parameters
        self.declare_parameter(LAZY_INPUT_PARAM, False)
        self.declare_parameter(IMAGE_TRANSPORT_PARAM, IMAGE_TRANSPORT_DEFAULT)
        self.declare_parameter(IMAGE_TRANSPORT_CONFIG_PARAM, "")
        self.declare_parameter(PUBLISH_POSE_IMAGE_PARAM, PUBLISH_POSE_IMAGE_DEFAULT)

        image_transport_param: str = (
            self.get_parameter(IMAGE_TRANSPORT_PARAM).get_parameter_value().string_value
        )
        image_transport: str = image_transport_param or IMAGE_TRANSPORT_DEFAULT
        transport_config: str = (
            self.get_parameter(IMAGE_TRANSPORT_CONFIG_PARAM)
            .get_parameter_value()
            .string_value
        )
        config_path: str = (
            os.path.join(
                get_package_share_directory(PACKAGE_NAME), "config", transport_config
            )
            if transport_config
            else ""
        )
        self._publish_pose_image_enabled: bool = (
            self.get_parameter(PUBLISH_POSE_IMAGE_PARAM)
            .get_parameter_value()
            .bool_value
        )

        self._use_gpu: bool = self.declare_parameter(USE_GPU_PARAM, True).value

        # Pose detection state
        self._pose_count: int = 0

        # Initialize bounding box smoothers for each pose
        self._bbox_smoothers: list[BoundingBoxSmoother] = [
            BoundingBoxSmoother() for _ in range(NUM_POSES)
        ]

        # Detector scheduling state. At most one detection is in MediaPipe and
        # at most one newest prepared frame waits locally.
        self._stopping: bool = False
        self._detector_lock = Lock()
        self._detector_busy: bool = False
        self._pending_frame: PreparedFrame | None = None
        self._last_submitted_timestamp_ms: int = 0
        self._dropped_pending_frames: int = 0

        # Annotated image rendering state. Keep only the newest render job so
        # debug publishing cannot build an unbounded queue.
        self._render_lock = Lock()
        self._pending_render_job: RenderJob | None = None
        self._dropped_render_jobs: int = 0

        # Match asynchronous results to their header and writable overlay pixels
        self._stamp_map: dict[int, tuple[HeaderMsg, np.ndarray | None]] = {}

        # Initialize cv_bridge to convert between ROS and OpenCV images
        self._cv_bridge: cv_bridge.CvBridge = cv_bridge.CvBridge()

        # Subscribe to images without requiring synchronized camera info
        self._image_topic: str = self.resolve_topic_name(IMAGE_SUB_TOPIC)
        self._compressed: bool = image_transport == "compressed"
        rgb_overlay: bool = self.declare_parameter("rgb_overlay", False).value
        self._rgb_overlay: bool = rgb_overlay and not self._compressed
        self._image_qos: QoSProfile = QoSProfile(
            reliability=(
                ReliabilityPolicy.BEST_EFFORT
                if self._compressed
                else ReliabilityPolicy.RELIABLE
            ),
            history=HistoryPolicy.KEEP_LAST,
            depth=1 if self._compressed else 10,
        )
        self._image_subscription: Subscription | None = None

        self._depth_topic: str = self.declare_parameter(
            "registered_depth_topic", ""
        ).value
        self._depth_subscription: Subscription | None = None
        if self._depth_topic and (image_transport != "raw" or not self._rgb_overlay):
            raise ValueError(
                "Registered depth masking requires raw input and rgb_overlay"
            )

        # Publishers
        self._scene_pub = self.create_publisher(
            CameraSceneMsg,
            self.resolve_topic_name(CAMERA_SCENE_TOPIC),
            qos_profile_default,
        )
        pose_topic: str = self.resolve_topic_name(POSE_IMAGE_TOPIC)
        if self._compressed:
            self._pose_image_pub = self.create_publisher(
                CompressedImageMsg, f"{pose_topic}/compressed", 1
            )
        else:
            self._image_transport: ImageTransport = ImageTransport(
                self.get_name(),
                image_transport=image_transport,
                launch_params_filepath=config_path,
            )
            self._pose_image_pub = self._image_transport.advertise(
                base_topic=pose_topic, queue_size=1 if self._depth_topic else 10
            )
        self._pose_landmarks_pub = self.create_publisher(
            PoseLandmarksArrayMsg,
            POSE_LANDMARKS_TOPIC,
            qos_profile_default,
        )
        self._render_timer: Timer | None = None
        if self._publish_pose_image_enabled and not self._depth_topic:
            self._render_timer = self.create_timer(0.01, self._render_pending_image)

        # Initialize MediaPipe pose detector for live-stream processing
        self._detector = self.initialize_detector()

        self._latest_depth_overlay: DepthOverlay | None = None
        self._depth_worker: LatestFrameWorker[ImageMsg] | None = None
        if self._depth_topic and self._publish_pose_image_enabled:
            self._depth_worker = LatestFrameWorker(self._render_depth_image)

        if self.get_parameter(LAZY_INPUT_PARAM).value:
            self.create_timer(DEMAND_CHECK_SECONDS, self._update_input_demand)
        else:
            self._subscribe_to_image()

    def _subscribe_to_image(self) -> None:
        if self._depth_topic:
            qos: QoSProfile = QoSProfile(
                depth=2, reliability=ReliabilityPolicy.BEST_EFFORT
            )
            color: Subscriber = Subscriber(self, ImageMsg, self._image_topic, qos)
            depth: Subscriber = Subscriber(self, ImageMsg, self._depth_topic, qos)
            if self._depth_worker is not None:
                # Share the depth subscription with inference, before pairing with RGB
                depth.registerCallback(self._depth_worker.submit)
            sync: ApproximateTimeSynchronizer = ApproximateTimeSynchronizer(
                [color, depth], queue_size=4, slop=DEPTH_SYNC_SLOP_SECONDS
            )
            sync.registerCallback(self._image_callback)
            self._image_subscription = color.sub
            self._depth_subscription = depth.sub
            return

        self._image_subscription = self.create_subscription(
            CompressedImageMsg if self._compressed else ImageMsg,
            (
                f"{self._image_topic}/compressed"
                if self._compressed
                else self._image_topic
            ),
            self._image_callback,
            self._image_qos,
        )

    def _has_pose_image_readers(self) -> bool:
        if not self._publish_pose_image_enabled:
            return False
        if self._compressed:
            return self._pose_image_pub.get_subscription_count() > 0
        # image_transport counts matched readers across all enabled transports
        return self._pose_image_pub.get_num_subscribers() > 0

    def _update_input_demand(self) -> None:
        needed: bool = bool(
            self._has_pose_image_readers()
            or self._scene_pub.get_subscription_count()
            or self._pose_landmarks_pub.get_subscription_count()
        )
        if needed and self._image_subscription is None:
            self._subscribe_to_image()
        elif not needed and self._image_subscription is not None:
            self.destroy_subscription(self._image_subscription)
            self._image_subscription = None
            if self._depth_subscription is not None:
                self.destroy_subscription(self._depth_subscription)
                self._depth_subscription = None

    def initialize_detector(self) -> vision.PoseLandmarker:
        # Get model_asset_path as needed
        model_path = os.path.join(
            get_package_share_directory(PACKAGE_NAME),
            "mediapipe",
            "pose_landmarker.task",
        )
        if self._use_gpu and sys.platform.startswith("linux"):
            # The perception service has no graphical login session
            os.environ.setdefault("EGL_PLATFORM", "surfaceless")

        delegate: python.BaseOptions.Delegate = (
            python.BaseOptions.Delegate.GPU
            if self._use_gpu
            else python.BaseOptions.Delegate.CPU
        )
        base_options: python.BaseOptions = python.BaseOptions(
            model_asset_path=model_path, delegate=delegate
        )
        options = vision.PoseLandmarkerOptions(
            base_options=base_options,
            running_mode=vision.RunningMode.LIVE_STREAM,
            num_poses=NUM_POSES,
            min_pose_detection_confidence=0.75,
            min_pose_presence_confidence=0.4,
            min_tracking_confidence=0.4,
            result_callback=self._result_callback,
        )
        try:
            detector: vision.PoseLandmarker = vision.PoseLandmarker.create_from_options(
                options
            )
        except RuntimeError as err:
            if not self._use_gpu:
                raise
            self.get_logger().warning(
                f"MediaPipe GPU initialization failed, using CPU: {err}"
            )
            self._use_gpu = False
            base_options.delegate = python.BaseOptions.Delegate.CPU
            detector = vision.PoseLandmarker.create_from_options(options)
        self.get_logger().info(f"MediaPipe pose delegate: {base_options.delegate.name}")
        return detector

    def stop(self) -> None:
        with self._detector_lock:
            self._stopping = True
            self._pending_frame = None
            self._stamp_map.clear()
        if self._depth_worker is not None:
            self._depth_worker.stop()
        self._detector.close()
        if self._render_timer is not None:
            self._render_timer.cancel()
            self._render_timer = None
        with self._render_lock:
            self._pending_render_job = None
        self.destroy_node()

    def _image_callback(
        self,
        image_msg: ImageMsg | CompressedImageMsg,
        depth_msg: ImageMsg | None = None,
    ) -> None:
        frame = self._prepare_frame(image_msg, depth_msg)
        if frame is None:
            return

        with self._detector_lock:
            if self._detector_busy:
                if self._pending_frame is not None:
                    self._dropped_pending_frames += 1
                    if self._dropped_pending_frames % 100 == 0:
                        self.get_logger().debug(
                            "Dropped "
                            f"{self._dropped_pending_frames} pending pose frames"
                        )
                self._pending_frame = frame
                return

            self._detector_busy = True

        if not self._submit_prepared_frame(frame):
            self._submit_pending_frame_or_mark_idle()

    def _timestamp_ms_from_header(self, header: HeaderMsg) -> int:
        stamp = header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            raise ValueError("Camera driver did not provide a timestamp")

        return stamp.sec * 1000 + stamp.nanosec // 1_000_000

    def _make_header_from_timestamp(self, timestamp_ms: int) -> HeaderMsg:
        secs: int = timestamp_ms // 1000
        nsecs: int = (timestamp_ms % 1000) * 1_000_000

        header = HeaderMsg()
        header.stamp = TimeMsg(sec=secs, nanosec=nsecs)
        return header

    def _prepare_frame(
        self,
        image_msg: ImageMsg | CompressedImageMsg,
        depth_msg: ImageMsg | None = None,
    ) -> PreparedFrame | None:
        if not image_msg.data:
            self.get_logger().error("Received empty image message")
            return None

        try:
            timestamp_ms: int = self._timestamp_ms_from_header(image_msg.header)
        except ValueError as err:
            self.get_logger().error(str(err) + ". Cannot process image.")
            return None

        try:
            overlay_source: np.ndarray | None = None
            if depth_msg is not None:
                if (
                    not isinstance(image_msg, ImageMsg)
                    or image_msg.encoding not in ("bgr8", "rgb8")
                    or depth_msg.encoding != "16UC1"
                    or depth_msg.header.frame_id != image_msg.header.frame_id
                ):
                    raise ValueError(
                        "Expected RGB and registered depth in the same optical frame"
                    )
                depth_mm: np.ndarray = self._cv_bridge.imgmsg_to_cv2(depth_msg)
                color: np.ndarray = self._cv_bridge.imgmsg_to_cv2(image_msg)
                pixels = prepare_masked_inference(color, depth_mm)
                image_format = MediapipeImageFormat.SRGB
                if image_msg.encoding == "bgr8":
                    if self._use_gpu:
                        pixels = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGBA)
                        image_format = MediapipeImageFormat.SRGBA
                    else:
                        pixels = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
            else:
                image_format, pixels = self._mediapipe_pixels(image_msg)
                if (
                    self._rgb_overlay
                    and image_format == MediapipeImageFormat.SRGB
                    and self._has_pose_image_readers()
                ):
                    if not pixels.flags.owndata or not pixels.flags.writeable:
                        pixels = pixels.copy()
                    overlay_source = pixels
            if self._use_gpu and image_format == MediapipeImageFormat.SRGB:
                # Metal uploads camera frames through a four-channel CVPixelBuffer
                pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2RGBA)
                image_format = MediapipeImageFormat.SRGBA
            # MediaPipe reads packed rows from the pointer without a stride
            mp_image: MediapipeImage = MediapipeImage(
                image_format=image_format, data=np.ascontiguousarray(pixels)
            )
        except Exception as err:
            self.get_logger().error("Image conversion failed: " + str(err))
            return None

        return PreparedFrame(
            timestamp_ms=timestamp_ms,
            header=image_msg.header,
            image_msg=image_msg,
            mp_image=mp_image,
            overlay_source=overlay_source,
        )

    def _submit_prepared_frame(self, frame: PreparedFrame) -> bool:
        if frame.timestamp_ms <= self._last_submitted_timestamp_ms:
            self.get_logger().debug(
                f"Timestamp {frame.timestamp_ms} is not strictly increasing "
                f"from last {self._last_submitted_timestamp_ms}"
            )
            return False

        self._last_submitted_timestamp_ms = frame.timestamp_ms
        try:
            with self._detector_lock:
                if self._stopping:
                    return False
                self._stamp_map[frame.timestamp_ms] = (
                    frame.header,
                    frame.overlay_source,
                )
                while len(self._stamp_map) > STAMP_MAP_MAX_SIZE:
                    self._stamp_map.pop(next(iter(self._stamp_map)))
                self._detector.detect_async(frame.mp_image, frame.timestamp_ms)
        except Exception as err:
            with self._detector_lock:
                self._stamp_map.pop(frame.timestamp_ms, None)
            self.get_logger().error("MediaPipe detect_async failed: " + str(err))
            return False

        return True

    def _submit_pending_frame_or_mark_idle(self) -> None:
        while True:
            with self._detector_lock:
                next_frame: PreparedFrame | None = self._pending_frame
                self._pending_frame = None

                if next_frame is None:
                    self._detector_busy = False
                    return

            if self._submit_prepared_frame(next_frame):
                return

    @staticmethod
    def _get_mediapipe_image_format(encoding: str) -> MediapipeImageFormat:
        """
        Map ROS image encoding strings to MediaPipe image formats.
        :param encoding: The ROS image encoding string.
        :return: The corresponding MediaPipe image format.
        """
        if encoding == "rgb8":
            return MediapipeImageFormat.SRGB
        elif encoding == "rgba8":
            return MediapipeImageFormat.SRGBA
        elif encoding == "bgra8":
            return MediapipeImageFormat.SBGRA
        elif encoding == "mono8":
            return MediapipeImageFormat.GRAY8
        elif encoding == "mono16":
            return MediapipeImageFormat.GRAY16
        else:
            raise ValueError(f"Unsupported image encoding: {encoding}")

    @staticmethod
    def _get_numpy_encoding_info(encoding: str) -> tuple[np.dtype, int]:
        """
        Return the NumPy dtype and number of channels for a ROS image encoding.
        :param encoding: The ROS image encoding string.
        :return: Tuple of (dtype, channels).
        """
        if encoding in ("rgb8", "bgr8"):
            return (np.dtype(np.uint8), 3)
        if encoding in ("rgba8", "bgra8"):
            return (np.dtype(np.uint8), 4)
        if encoding == "mono8":
            return (np.dtype(np.uint8), 1)
        if encoding == "mono16":
            return (np.dtype(np.uint16), 1)

        raise ValueError(f"Unsupported image encoding: {encoding}")

    def _mediapipe_pixels(
        self, image_msg: ImageMsg | CompressedImageMsg
    ) -> tuple[MediapipeImageFormat, np.ndarray]:
        """
        Prepare the pixel array and format passed to MediaPipe.

        If the incoming encoding is supported by MediaPipe, a zero-copy NumPy view
        is created. Otherwise, the byte layout is converted for MediaPipe.
        """

        if isinstance(image_msg, CompressedImageMsg):
            pixels: np.ndarray = cv2.imdecode(
                np.frombuffer(image_msg.data, dtype=np.uint8), cv2.IMREAD_COLOR_RGB
            )
            if pixels is None:
                raise ValueError("Invalid compressed camera frame")
            return MediapipeImageFormat.SRGB, pixels

        encoding: str = image_msg.encoding.lower()
        if self._use_gpu and encoding in {"rgba8", "bgra8", "mono8", "mono16"}:
            return MediapipeImageFormat.SRGBA, self._cv_bridge.imgmsg_to_cv2(
                image_msg, desired_encoding="rgba8"
            )

        dtype, channels = self._get_numpy_encoding_info(encoding)

        # Build a NumPy view on top of the ROS image buffer to avoid copies.
        itemsize: int = np.dtype(dtype).itemsize
        if channels == 1:
            np_view: np.ndarray = np.ndarray(
                shape=(image_msg.height, image_msg.width),
                dtype=dtype,
                buffer=image_msg.data,
                strides=(image_msg.step, itemsize),
            )
        else:
            pixel_stride: int = itemsize * channels
            np_view = np.ndarray(
                shape=(image_msg.height, image_msg.width, channels),
                dtype=dtype,
                buffer=image_msg.data,
                strides=(image_msg.step, pixel_stride, itemsize),
            )

        if encoding in {"rgb8", "rgba8", "bgra8", "mono8", "mono16"}:
            mp_format = self._get_mediapipe_image_format(encoding)
            return mp_format, np_view

        # Convert unsupported byte layouts such as BGR to RGB byte order for
        # MediaPipe's sRGB input format.
        if encoding == "bgr8":
            rgb_image: np.ndarray = cv2.cvtColor(np_view, cv2.COLOR_BGR2RGB)
            return MediapipeImageFormat.SRGB, rgb_image

        raise ValueError(f"Unsupported image encoding for MediaPipe: {encoding}")

    def _result_callback(
        self,
        result: vision.PoseLandmarkerResult,
        output_image: MediapipeImage,
        timestamp_ms: int,
    ) -> None:
        """
        Called asynchronously when the detector finishes processing a frame.
        """
        if self._stopping or not self.context.ok():
            return

        # Log detected poses
        if result.pose_landmarks:
            # Log the number of detected poses
            if self._pose_count != len(result.pose_landmarks):
                self._pose_count = len(result.pose_landmarks)
                self.get_logger().debug(f"Detected {len(result.pose_landmarks)} poses")
        else:
            # Log when no poses are detected
            if self._pose_count > 0:
                self._pose_count = 0
                self.get_logger().debug("No poses detected")

        with self._detector_lock:
            source = self._stamp_map.pop(timestamp_ms, None)
        header, overlay_source = (
            source
            if source is not None
            else (self._make_header_from_timestamp(timestamp_ms), None)
        )

        self._publish_pose_messages(result, header)
        if self._depth_worker is not None:
            # Snapshot the boxes before the next detection updates the smoothers
            stamp = header.stamp
            overlay: DepthOverlay | None = None
            if source is not None and result.pose_landmarks:
                overlay = DepthOverlay(
                    stamp.sec * 1_000_000_000 + stamp.nanosec,
                    header.frame_id,
                    result,
                    tuple(
                        self._bbox_smoothers[i].get_smoothed_box()
                        for i in range(len(result.pose_landmarks))
                    ),
                )
            with self._render_lock:
                self._latest_depth_overlay = overlay
        self._submit_pending_frame_or_mark_idle()
        if self._depth_worker is not None:
            return
        self._queue_render_job(
            result,
            overlay_source if overlay_source is not None else output_image,
            header,
        )

    def _queue_render_job(
        self,
        result: vision.PoseLandmarkerResult,
        image: np.ndarray | MediapipeImage,
        header: HeaderMsg,
    ) -> None:
        with self._render_lock:
            if not self._has_pose_image_readers():
                self._pending_render_job = None
                return
            if self._pending_render_job is not None:
                self._dropped_render_jobs += 1
                if self._dropped_render_jobs % 100 == 0:
                    self.get_logger().debug(
                        "Dropped "
                        f"{self._dropped_render_jobs} pending pose render jobs"
                    )
            self._pending_render_job = RenderJob(
                result=result, image=image, header=header
            )

    def _render_pending_image(self) -> None:
        with self._render_lock:
            render_job: RenderJob | None = self._pending_render_job
            self._pending_render_job = None

        if render_job is None or not self._has_pose_image_readers():
            return

        self._publish_image(
            render_job.result,
            render_job.image,
            render_job.header,
        )

    def _publish_pose_messages(
        self, result: vision.PoseLandmarkerResult, header: HeaderMsg
    ) -> None:
        """
        Publish pose landmarks and bounding boxes.
        :param result: The result from the pose landmarker.
        :param header: The header to use for the published messages.
        """
        # Build and publish pose landmark messages
        pose_array_msg: PoseLandmarksArrayMsg = PoseLandmarksArrayMsg()
        scene_msg: CameraSceneMsg = CameraSceneMsg()

        pose_array_msg.header = header
        scene_msg.header = header

        i: int
        landmarks: Any
        for i, landmarks in enumerate(result.pose_landmarks or []):
            pose_msg: PoseLandmarksMsg = PoseLandmarksMsg()
            for landmark in landmarks:
                pose_msg.landmarks.append(
                    LandmarkMsg(x=landmark.x, y=landmark.y, z=landmark.z)
                )
            pose_array_msg.poses.append(pose_msg)

            # Compute raw normalized bounding box from landmark coords
            xs: list[float] = [landmark.x for landmark in landmarks]
            ys: list[float] = [landmark.y for landmark in landmarks]
            raw_box: tuple[float, float, float, float] = (
                min(xs),  # x_min
                min(ys),  # y_min
                max(xs),  # x_max
                max(ys),  # y_max
            )

            x0_n: float
            y0_n: float
            x1_n: float
            y1_n: float
            x0_n, y0_n, x1_n, y1_n = self._bbox_smoothers[i].update(raw_box)

            # 3) Append normalized box to CameraSceneMsg
            bbox_norm: BoundingBoxMsg = BoundingBoxMsg()
            bbox_norm.x_center = (x0_n + x1_n) * 0.5
            bbox_norm.y_center = (y0_n + y1_n) * 0.5
            bbox_norm.width = x1_n - x0_n
            bbox_norm.height = y1_n - y0_n
            scene_msg.bounding_boxes.append(bbox_norm)
        self._pose_landmarks_pub.publish(pose_array_msg)
        self._scene_pub.publish(scene_msg)

    def _render_depth_image(self, depth: ImageMsg) -> None:
        try:
            if self._stopping or not self._has_pose_image_readers():
                return
            if depth.encoding != "16UC1":
                raise ValueError(
                    f"Expected registered 16-bit depth, got {depth.encoding}"
                )
            with self._render_lock:
                overlay: DepthOverlay | None = self._latest_depth_overlay
            stamp = depth.header.stamp
            stamp_ns: int = stamp.sec * 1_000_000_000 + stamp.nanosec
            if overlay is not None and (
                overlay.frame_id != depth.header.frame_id
                or not 0 <= stamp_ns - overlay.stamp_ns <= MAX_DEPTH_POSE_AGE_NS
            ):
                overlay = None
            self._publish_image(
                overlay.result if overlay is not None else None,
                self._cv_bridge.imgmsg_to_cv2(depth),
                depth.header,
                boxes=overlay.boxes if overlay is not None else (),
            )
        except Exception as err:
            # A bad frame must not take down the render thread
            if not self._stopping:
                self.get_logger().error(f"Failed to render registered depth: {err}")

    def _publish_image(
        self,
        result: vision.PoseLandmarkerResult | None,
        image: np.ndarray | MediapipeImage,
        header: HeaderMsg,
        boxes: tuple[Box, ...] | None = None,
    ) -> None:
        try:
            annotated_image: np.ndarray
            depth_output: ImageMsg | None = None
            if isinstance(image, np.ndarray) and image.ndim == 2:
                # Colorize only the frame selected for display, into its final buffer
                height, width = image.shape
                step: int = width * 3
                depth_output = ImageMsg(
                    height=height,
                    width=width,
                    step=step,
                    encoding="rgb8",
                    data=array("B", [0]) * (height * step),
                )
                annotated_image = np.ndarray(
                    shape=(height, width, 3), dtype=np.uint8, buffer=depth_output.data
                )
                render_registered_depth(image, annotated_image)
            elif isinstance(image, np.ndarray):
                annotated_image = image
            else:
                pixels: np.ndarray = image.numpy_view()
                annotated_image = (
                    pixels[:, :, :3].copy()
                    if self._rgb_overlay
                    else cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
                )
        except Exception as e:
            self.get_logger().error("Failed to convert mediapipe image: " + str(e))
            return

        # Get image dimensions
        h: int
        w: int
        h, w, _ = annotated_image.shape

        for i, landmarks in enumerate(result.pose_landmarks if result else ()):
            draw_pose_landmarks(annotated_image, landmarks, rgb=self._rgb_overlay)

            # Get the last smoothed & padded box in normalized coords
            x0_n, y0_n, x1_n, y1_n = (
                boxes[i]
                if boxes is not None
                else self._bbox_smoothers[i].get_smoothed_box()
            )

            # Convert to pixel coordinates
            px0: int = int(x0_n * w)
            py0: int = int(y0_n * h)
            px1: int = int(x1_n * w)
            py1: int = int(y1_n * h)

            # Draw the rectangle
            cv2.rectangle(
                annotated_image,
                (px0, py0),
                (px1, py1),
                (0, 255, 255) if self._rgb_overlay else (255, 255, 0),  # Cyan
                thickness=3,
            )

        # The last reader can disconnect while the overlay is being drawn
        if not self._has_pose_image_readers():
            return

        # Convert the annotated image back to a ROS Image message
        try:
            ros_image_msg: ImageMsg | CompressedImageMsg
            if depth_output is not None:
                ros_image_msg = depth_output
            elif self._compressed:
                ros_image_msg = self._cv_bridge.cv2_to_compressed_imgmsg(
                    annotated_image
                )
            else:
                ros_image_msg = self._cv_bridge.cv2_to_imgmsg(
                    annotated_image, encoding="rgb8" if self._rgb_overlay else "bgr8"
                )
        except Exception as err:
            # If conversion fails, we can’t publish an image header, so bail
            self.get_logger().error(
                "Failed to convert annotated image to ROS msg: " + str(err)
            )
            return

        # Set the header for the annotated image
        ros_image_msg.header = header

        # Publish the annotated image
        self._pose_image_pub.publish(ros_image_msg)
