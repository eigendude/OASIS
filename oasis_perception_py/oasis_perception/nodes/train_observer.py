################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Visual observations for the train world model on MegaPegasus."""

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
from geometry_msgs.msg import PoseWithCovarianceStamped
from oasis_perception.nodes.boxcar_video import decode_jpeg
from oasis_perception.train.flow import Fix
from oasis_perception.train.flow import Flow
from oasis_perception.train.panels import Panels
from oasis_perception.train.registration import Registration
from oasis_perception.train.registration import camera_pose
from oasis_perception.train.timing import Consensus
from oasis_perception.train.track import Track
from oasis_perception.train.track import View
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from oasis_msgs.msg import BoxcarEstimate


def stamp(message: Any) -> int:
    return int(message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec)


def remember(cache: dict[int, Any], message: Any) -> None:
    cache[stamp(message)] = message
    if len(cache) > 12:
        del cache[min(cache)]


class TrainObserver(Node):
    """Fuse exact Falcon image, calibration and detector stamps on Precision."""

    def __init__(self) -> None:
        super().__init__("train_observer")
        share: Path = Path(get_package_share_directory("oasis_perception_py"))
        self.rig: Registration = Registration(share / "config/boxcar.npz")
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
        self.images: deque[Image] = deque(maxlen=8)
        self.tags: dict[int, AprilTagDetectionArray] = {}
        self.info: dict[int, CameraInfo] = {}
        self.registered: dict[int, View] = {}
        self.last_camera: int = 0
        self.last: int = 0
        self.hallway: dict[int, PoseWithCovarianceStamped] = {}
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/oasis/hallway/optical_pose",
            partial(self.input_frame, "hallway"),
            qos_profile_sensor_data,
        )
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
            self.registration_input,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            AprilTagDetectionArray,
            "apriltags_full",
            self.registration_input,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            "image_rect_full",
            lambda msg: self.images.append(msg),
            qos_profile_sensor_data,
        )
        self.observations = self.create_publisher(
            BoxcarEstimate, "/oasis/boxcar/observation", 5
        )
        self.cameras = self.create_publisher(
            PoseWithCovarianceStamped, "/oasis/falcon/optical_pose", 5
        )
        self.create_timer(0.01, self.present)

    def input_frame(
        self,
        name: str,
        message: CameraInfo | CompressedImage | PoseWithCovarianceStamped,
    ) -> None:
        t: int = stamp(message)
        if t <= self.gate.latest.get(name, 0):
            return
        frames: dict[int, CompressedImage] = self.frames[name]
        infos: dict[int, CameraInfo] = self.calibration[name]
        if isinstance(message, CameraInfo):
            remember(infos, message)
        elif isinstance(message, PoseWithCovarianceStamped):
            if message.header.frame_id != "world":
                return
            remember(self.hallway, message)
        else:
            remember(frames, message)
        if (
            t not in frames
            or t not in infos
            or (name == "hallway" and t not in self.hallway)
        ):
            return
        frame: CompressedImage = frames.pop(t)
        info: CameraInfo = infos.pop(t)
        station: bool = name == "station"
        view: View = self.station
        if not station:
            # Rectified mono corners and raw color share an optical frame
            # and timestamp. Raw lens distortion belongs only in the scan.
            pose = self.hallway.pop(t).pose.pose
            q = pose.orientation
            point = pose.position
            quat: np.ndarray = np.array([q.x, q.y, q.z, q.w])
            if not np.isclose(quat @ quat, 1.0):
                self.record(name, t, None)
                return
            world: np.ndarray = np.eye(4)
            world[:3, :3] = np.eye(3) + 2 * np.array(
                [
                    [
                        -q.y * q.y - q.z * q.z,
                        q.x * q.y - q.w * q.z,
                        q.x * q.z + q.w * q.y,
                    ],
                    [
                        q.x * q.y + q.w * q.z,
                        -q.x * q.x - q.z * q.z,
                        q.y * q.z - q.w * q.x,
                    ],
                    [
                        q.x * q.z - q.w * q.y,
                        q.y * q.z + q.w * q.x,
                        -q.x * q.x - q.y * q.y,
                    ],
                ]
            )
            world[:3, 3] = np.array([point.x, point.y, point.z]) * 1000
            if not np.isfinite(world).all():
                self.record(name, t, None)
                return
            view = self.panels.register_hallway(np.linalg.inv(world) @ self.track.world)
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

    def registration_input(self, message: CameraInfo | AprilTagDetectionArray) -> None:
        """Register on matching metadata even when the full HD image drops."""
        if isinstance(message, CameraInfo):
            remember(self.info, message)
        else:
            remember(self.tags, message)
        t: int = stamp(message)
        tags: AprilTagDetectionArray | None = self.tags.get(t)
        info: CameraInfo | None = self.info.get(t)
        if (
            t <= self.last_camera
            or info is None
            or tags is None
            or info.header.frame_id != "camera_link"
            or tags.header.frame_id != info.header.frame_id
            or (info.width, info.height) != (1920, 1080)
        ):
            return
        # AprilTag measures from pixel edges. OpenCV uses pixel centers.
        quads: dict[int, np.ndarray] = {
            d.id: np.array([(c.x, c.y) for c in d.corners]) - 0.5
            for d in tags.detections
            if d.family in ("tag36h11", "36h11")
            and d.hamming <= 2
            and 0 <= d.id < len(self.rig.tags)
        }
        try:
            k: np.ndarray = np.asarray(info.k).reshape(3, 3)
            camera: np.ndarray | None = camera_pose(self.rig.tags, quads, k)
            if camera is None:
                return
            self.camera_observation(info.header, camera)
            self.last_camera = t
            self.registered[t] = View(camera @ self.track.world, k)
            if len(self.registered) > 12:
                del self.registered[min(self.registered)]
        except (cv.error, ValueError, np.linalg.LinAlgError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)

    def present(self) -> None:
        if not self.images:
            return
        image: Image = self.images[0]
        t: int = stamp(image)
        # Loaded HD tag latency can exceed 500 ms. Present immediately
        # once calibration and detections have reached this exposure.
        if self.get_clock().now().nanoseconds - t < 600_000_000 and any(
            max(cache, default=0) < t for cache in (self.tags, self.info)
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
        frame: np.ndarray = pixels if image.encoding == "bgr8" else pixels[:, :, ::-1]
        view: View | None = self.registered.pop(t, None)
        offset: np.ndarray = np.zeros(2)
        fix: Fix | None = None
        if view is not None and (image.width, image.height) == (1920, 1080):
            now: int = self.get_clock().now().nanoseconds
            auxiliary = self.gate.sample("station", t, now) or self.gate.sample(
                "hallway", t, now
            )
            if auxiliary is not None:
                try:
                    located = self.panels.confirm(frame, view, auxiliary[1])
                    if located is not None:
                        fix, offset = located
                        fix = self.flow["falcon"].update(t, frame, view, fix)
                except (cv.error, ValueError, np.linalg.LinAlgError) as error:
                    self.get_logger().warning(str(error), throttle_duration_sec=5.0)
                    fix = None
        self.record("falcon", t, fix)
        self.output(image.header, t, offset)

    def camera_observation(self, header: Header, optical: np.ndarray) -> None:
        world: np.ndarray = np.linalg.inv(optical)
        obs: PoseWithCovarianceStamped = PoseWithCovarianceStamped(
            header=Header(stamp=header.stamp, frame_id="world")
        )
        point = obs.pose.pose.position
        point.x, point.y, point.z = (world[:3, 3] * 0.001).tolist()
        rv: np.ndarray = cv.Rodrigues(world[:3, :3])[0].ravel()
        half: float = float(np.linalg.norm(rv)) * 0.5
        q = obs.pose.pose.orientation
        q.x, q.y, q.z = (rv * np.sinc(half / np.pi) * 0.5).tolist()
        q.w = float(np.cos(half))
        # Approximate survey floors in m and radians shared across frames
        obs.pose.covariance = (
            np.diag(np.square([0.014, 0.028, 0.018, 0.015, 0.018, 0.015]))
            .ravel()
            .tolist()
        )
        self.cameras.publish(obs)

    def output(
        self, header: Header, t: int, offset: np.ndarray | None = None
    ) -> Fix | None:
        if t <= self.emitted:
            return None
        fix = self.gate.match(t, self.get_clock().now().nanoseconds)
        if fix is None:
            return None
        msg: BoxcarEstimate = BoxcarEstimate(
            header=Header(stamp=header.stamp, frame_id="track")
        )
        msg.position_m = fix.s * 0.001
        msg.velocity_mps = fix.speed * 0.001
        msg.covariance = [
            (fix.sigma * 0.001) ** 2,
            0.0,
            0.0,
            (fix.speed_sigma * 0.001) ** 2 if fix.speed_sigma > 0 else -1.0,
        ]
        msg.cameras = fix.cameras
        if fix.cameras & BoxcarEstimate.FALCON and offset is not None:
            msg.offset_u_px, msg.offset_v_px = offset.tolist()
        self.observations.publish(msg)
        self.emitted = t
        return fix


def main() -> None:
    cv.setNumThreads(1)
    rclpy.init()
    node: TrainObserver = TrainObserver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
