################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Visual Cortex renderer and jointly observed boxcar pose."""

from __future__ import annotations

from collections import deque
from pathlib import Path
from typing import Any

import cv2 as cv
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
from oasis_perception.nodes.boxcar_video import decode_jpeg
from oasis_perception.train.attitude import AttitudeFilter
from oasis_perception.train.registration import Registration
from oasis_perception.train.registration import camera_pose
from oasis_perception.train.renderer import CarRenderer
from oasis_perception.train.renderer import draw_person
from oasis_perception.train.renderer import draw_tags
from oasis_perception.train.timing import StationGate
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from sensor_msgs.msg import Imu
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from oasis_msgs.msg import CombinedPoseArray


def stamp(message: Any) -> int:
    return int(message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec)


def remember(cache: dict[int, Any], message: Any) -> None:
    cache[stamp(message)] = message
    if len(cache) > 12:
        del cache[min(cache)]


class TrainRenderer(Node):
    """Fuse exact Falcon image, calibration and detector stamps on Precision."""

    def __init__(self) -> None:
        super().__init__("train_renderer")
        share: Path = Path(get_package_share_directory("oasis_perception_py"))
        self.rig: Registration = Registration(share / "config/boxcar.npz")
        self.mesh: CarRenderer = CarRenderer()
        self.gate: StationGate = StationGate()
        self.filter: AttitudeFilter = AttitudeFilter()
        self.images: deque[Image] = deque(maxlen=8)
        self.tags: dict[int, AprilTagDetectionArray] = {}
        self.people: dict[int, CombinedPoseArray] = {}
        self.info: dict[int, CameraInfo] = {}
        self.station_info: dict[int, CameraInfo] = {}
        self.station_images: dict[int, CompressedImage] = {}
        self.last: int = 0
        self.create_subscription(
            CameraInfo,
            "/oasis/station/sd/camera_info",
            self.station_camera,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CompressedImage,
            "/oasis/station/sd/image_raw/compressed",
            self.station_frame,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            "image_rect_full/camera_info",
            lambda m: remember(self.info, m),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            AprilTagDetectionArray,
            "apriltags_full",
            lambda m: remember(self.tags, m),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CombinedPoseArray,
            "combined_pose",
            lambda m: remember(self.people, m),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            "image_rect_full",
            lambda msg: self.images.append(msg),
            qos_profile_sensor_data,
        )
        self.video = self.create_publisher(Image, "train_render", 1)
        self.pose = self.create_publisher(PoseStamped, "/oasis/boxcar/pose", 1)
        self.attitude = self.create_publisher(Imu, "/oasis/boxcar/ahrs/imu", 1)
        self.tf: TransformBroadcaster = TransformBroadcaster(self)
        self.create_timer(0.01, self.present)

    def station_camera(self, info: CameraInfo) -> None:
        remember(self.station_info, info)
        self.observe(stamp(info))

    def station_frame(self, frame: CompressedImage) -> None:
        remember(self.station_images, frame)
        self.observe(stamp(frame))

    def observe(self, t: int) -> None:
        if (
            t not in self.station_images
            or t not in self.station_info
            or t <= self.gate.latest
        ):
            return
        frame: CompressedImage = self.station_images.pop(t)
        info: CameraInfo = self.station_info.pop(t)
        if (
            frame.header.frame_id != "camera"
            or info.header.frame_id != "camera"
            or (info.width, info.height) != (640, 480)
            or info.distortion_model != "plumb_bob"
            or not np.allclose(info.k, self.rig.station_k.ravel())
            or len(info.d) != len(self.rig.station_d)
            or not np.allclose(info.d, self.rig.station_d)
        ):
            self.filter.reset()
            self.gate.update(t, None)
            return
        try:
            station: np.ndarray = decode_jpeg(
                bytes(frame.data), frame.format, (480, 640)
            )
            observation = self.rig.locate(station[:, :, 2])
            if observation is None:
                self.filter.reset()
            self.gate.update(t, observation)
        except (cv.error, ValueError):
            self.filter.reset()
            self.gate.update(t, None)

    def present(self) -> None:
        if not self.images:
            return
        image: Image = self.images[0]
        t: int = stamp(image)
        # Loaded HD tag latency can exceed 500 ms. Present immediately
        # once each ordered stream has reached this exposure, even when
        # MediaPipe skipped it. Never borrow a detection from another frame.
        if self.get_clock().now().nanoseconds - t < 600_000_000 and any(
            max(cache, default=0) < t for cache in (self.tags, self.people, self.info)
        ):
            return
        self.images.popleft()
        if (
            t <= self.last
            or image.header.frame_id != "camera_link"
            or image.encoding not in ("bgr8", "rgb8")
        ):
            return
        self.last = t
        pixels: np.ndarray = (
            np.frombuffer(image.data, np.uint8)
            .reshape(image.height, image.step)[:, : image.width * 3]
            .reshape(image.height, image.width, 3)
        )
        frame: np.ndarray = (
            pixels if image.encoding == "bgr8" else pixels[:, :, ::-1]
        ).copy()
        tags: AprilTagDetectionArray | None = self.tags.pop(t, None)
        info: CameraInfo | None = self.info.pop(t, None)
        people: CombinedPoseArray | None = self.people.pop(t, None)
        if tags is not None and tags.header.frame_id == image.header.frame_id:
            # AprilTag uses pixel edges instead of centers as its origin
            quads: dict[int, np.ndarray] = {
                d.id: np.array([(c.x, c.y) for c in d.corners]) - 0.5
                for d in tags.detections
                if d.family == "tag36h11"
                and d.hamming <= 2
                and 0 <= d.id < len(self.rig.tags)
            }
            if (
                info is not None
                and info.header.frame_id == image.header.frame_id
                and (info.width, info.height) == (image.width, image.height)
            ):
                try:
                    self.localize(image.header, t, frame, quads, info)
                except (cv.error, ValueError, np.linalg.LinAlgError) as error:
                    self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            draw_tags(frame, quads)
        if people is not None and people.header.frame_id == image.header.frame_id:
            for person in people.poses:
                draw_person(
                    frame,
                    [
                        np.array([(v.x, v.y) for v in group])
                        for group in (
                            person.body,
                            person.face,
                            person.left_hand,
                            person.right_hand,
                        )
                    ],
                )
        if self.video.get_subscription_count():
            video: Image = Image(
                header=image.header,
                height=image.height,
                width=image.width,
                encoding="bgr8",
                step=3 * image.width,
            )
            video.data = frame.tobytes()
            self.video.publish(video)

    def localize(
        self,
        header: Header,
        t: int,
        frame: np.ndarray,
        quads: dict[int, np.ndarray],
        info: CameraInfo,
    ) -> None:
        side = self.gate.match(t, self.get_clock().now().nanoseconds)
        if side is None:
            return
        k: np.ndarray = np.asarray(info.k).reshape(3, 3)
        camera = camera_pose(self.rig.tags, quads, k)
        if camera is None:
            return
        pose = self.rig.fuse(side, frame[:, :, 2], k, camera)
        if (
            pose is None
            or self.gate.match(t, self.get_clock().now().nanoseconds) is None
        ):
            return
        pose[:3, :3] = self.filter.update(t, side.travel, pose[:3, :3])
        self.mesh.draw(frame, camera @ pose, k)
        self.broadcast(header, pose)

    def broadcast(self, header: Header, pose: np.ndarray) -> None:
        result: PoseStamped = PoseStamped(
            header=Header(stamp=header.stamp, frame_id="world")
        )
        point = result.pose.position
        point.x, point.y, point.z = (pose[:3, 3] / 1000).tolist()
        rv: np.ndarray = cv.Rodrigues(pose[:3, :3])[0].ravel()
        half: float = float(np.linalg.norm(rv)) / 2
        q = result.pose.orientation
        q.x, q.y, q.z = (rv * np.sinc(half / np.pi) * 0.5).tolist()
        q.w = float(np.cos(half))
        tf: TransformStamped = TransformStamped(
            header=result.header, child_frame_id="boxcar/base_link"
        )
        (
            tf.transform.translation.x,
            tf.transform.translation.y,
            tf.transform.translation.z,
        ) = (point.x, point.y, point.z)
        tf.transform.rotation = q
        # Kodi's vehicle reader consumes orientation in an Imu envelope.
        # There is no measured angular velocity or acceleration on this path.
        hud: Imu = Imu(
            header=Header(stamp=header.stamp, frame_id="base_link"), orientation=q
        )
        hud.angular_velocity_covariance[0] = -1.0
        hud.linear_acceleration_covariance[0] = -1.0
        self.pose.publish(result)
        self.tf.sendTransform(tf)
        self.attitude.publish(hud)


def main() -> None:
    rclpy.init()
    node: TrainRenderer = TrainRenderer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
