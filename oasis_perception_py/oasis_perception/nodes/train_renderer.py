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
from functools import partial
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
from oasis_perception.train.flow import Fix
from oasis_perception.train.flow import Flow
from oasis_perception.train.panels import Panels
from oasis_perception.train.registration import Registration
from oasis_perception.train.registration import camera_pose
from oasis_perception.train.renderer import CarRenderer
from oasis_perception.train.renderer import draw_person
from oasis_perception.train.renderer import draw_tags
from oasis_perception.train.timing import Consensus
from oasis_perception.train.track import Track
from oasis_perception.train.track import View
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
        self.track: Track = Track(share / "config/track.npz")
        self.gate: Consensus = Consensus(self.track)
        self.panels: Panels = Panels(self.track, self.rig)
        self.station: View = View(
            self.rig.station, self.rig.station_k, self.rig.station_d
        )
        self.flow: dict[str, Flow] = {
            name: Flow(self.track) for name in ("station", "hallway", "falcon")
        }
        self.emitted: int = 0
        self.filter: AttitudeFilter = AttitudeFilter()
        self.images: deque[Image] = deque(maxlen=8)
        self.tags: dict[int, AprilTagDetectionArray] = {}
        self.people: dict[int, CombinedPoseArray] = {}
        self.info: dict[int, CameraInfo] = {}
        self.last: int = 0
        self.calibration: dict[str, dict[int, CameraInfo]] = {}
        self.frames: dict[str, dict[int, CompressedImage]] = {}
        for name, topic in (
            ("station", "/oasis/station/sd/image_raw"),
            ("hallway", "/oasis/hallway/hd/image_color"),
        ):
            self.calibration[name] = {}
            self.frames[name] = {}
            self.create_subscription(
                CameraInfo,
                topic.rsplit("/", 1)[0] + "/camera_info",
                partial(self.input_frame, name),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                CompressedImage,
                topic + "/compressed",
                partial(self.input_frame, name),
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

    def input_frame(self, name: str, message: CameraInfo | CompressedImage) -> None:
        t: int = stamp(message)
        if t <= self.gate.latest.get(name, 0):
            return
        frames: dict[int, CompressedImage] = self.frames[name]
        infos: dict[int, CameraInfo] = self.calibration[name]
        if isinstance(message, CameraInfo):
            remember(infos, message)
        else:
            remember(frames, message)
        if t not in frames or t not in infos:
            return
        frame: CompressedImage = frames.pop(t)
        info: CameraInfo = infos.pop(t)
        station: bool = name == "station"
        view: View = self.station if station else self.panels.hall
        shape: tuple[int, int] = (480, 640) if station else (1080, 1920)
        frame_id: str = "camera" if station else "kinect2_rgb_optical_frame"
        fix: Fix | None = None
        try:
            if (
                frame.header.frame_id == info.header.frame_id == frame_id
                and (info.height, info.width) == shape
                and info.distortion_model == "plumb_bob"
                and np.allclose(info.k, view.k.ravel())
                and view.d is not None
                and len(info.d) == view.d.size
                and np.allclose(info.d, view.d.ravel())
            ):
                image: np.ndarray = decode_jpeg(bytes(frame.data), frame.format, shape)
                if station:
                    travel = self.rig.locate(image[:, :, 2])
                    if travel is not None:
                        # Station red panel has a 0.5 mm sampling pitch
                        fix = Fix(float(self.track.along[1]) + travel, 0.7)
                else:
                    fix = self.panels.locate(image)
                if fix is not None:
                    fix = self.flow[name].update(t, image, view, fix)
        except (cv.error, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            fix = None
        self.record(name, t, fix)
        # Station and Hallway must also work with Falcon disconnected.
        # Prefer the HD exposure clock whenever that video is live.
        if (
            name == "station"
            and self.get_clock().now().nanoseconds - self.last > 650_000_000
        ):
            self.output(frame.header, t)

    def record(self, name: str, t: int, fix: Fix | None) -> None:
        if fix is None:
            self.flow[name].reset()
        self.gate.update(name, t, fix)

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
        quads: dict[int, np.ndarray] = {}
        if tags is not None and tags.header.frame_id == image.header.frame_id:
            # AprilTag uses pixel edges instead of centers as its origin
            quads = {
                d.id: np.array([(c.x, c.y) for c in d.corners]) - 0.5
                for d in tags.detections
                if d.family == "tag36h11"
                and d.hamming <= 2
                and 0 <= d.id < len(self.rig.tags)
            }
        camera: np.ndarray | None = None
        k: np.ndarray | None = None
        fix: Fix | None = None
        if (
            info is not None
            and info.header.frame_id == image.header.frame_id
            and (info.width, info.height) == (image.width, image.height)
        ):
            try:
                k = np.asarray(info.k).reshape(3, 3)
                camera = camera_pose(self.rig.tags, quads, k)
                if camera is not None:
                    view: View = View(camera @ self.track.world, k)
                    now: int = self.get_clock().now().nanoseconds
                    auxiliary = self.gate.sample("station", t, now) or self.gate.sample(
                        "hallway", t, now
                    )
                    if auxiliary is not None:
                        located = self.panels.confirm(frame, view, auxiliary[1])
                        if located is not None:
                            fix, offset = located
                            # Only the boxcar projection uses the residual.
                            # Keep tag and person pixels on the original grid.
                            k = k.copy()
                            k[:2, 2] += offset
                            view = View(camera @ self.track.world, k)
                    if fix is not None:
                        fix = self.flow["falcon"].update(t, frame, view, fix)
            except (cv.error, ValueError, np.linalg.LinAlgError) as error:
                self.get_logger().warning(str(error), throttle_duration_sec=5.0)
                fix = None
        self.record("falcon", t, fix)
        pose = self.output(image.header, t)
        if pose is not None and camera is not None and k is not None:
            self.mesh.draw(frame, camera @ pose, k)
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

    def output(self, header: Header, t: int) -> np.ndarray | None:
        if t <= self.emitted:
            return None
        fix = self.gate.match(t, self.get_clock().now().nanoseconds)
        if fix is None:
            self.filter.reset()
            return None
        pose: np.ndarray = self.track.pose(fix.s)
        pose[:3, :3] = self.filter.update(t, fix.s, pose[:3, :3])
        self.broadcast(header, pose)
        self.emitted = t
        return pose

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
    cv.setNumThreads(1)
    rclpy.init()
    node: TrainRenderer = TrainRenderer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
