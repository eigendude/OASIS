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
from collections.abc import Callable
from functools import partial
from hashlib import sha256
from pathlib import Path
from time import time_ns
from typing import Any

import cv2 as cv
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from apriltag_msgs.msg import AprilTagDetectionArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from oasis_perception.train.diagnostic import Bridge
from oasis_perception.train.diagnostic import Continuity
from oasis_perception.train.evidence import Sidecar
from oasis_perception.train.evidence import Trace
from oasis_perception.train.flow import BODY
from oasis_perception.train.flow import Fix
from oasis_perception.train.flow import Flow
from oasis_perception.train.panels import Panels
from oasis_perception.train.registration import Registration
from oasis_perception.train.registration import camera_pose
from oasis_perception.train.station import Station
from oasis_perception.train.timing import Consensus
from oasis_perception.train.track import Track
from oasis_perception.train.track import View
from oasis_perception.train.video import FIXED_CAMERAS
from oasis_perception.train.video import decoded_bgr
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image
from std_msgs.msg import Header

from oasis_msgs.msg import BoxcarEstimate


def stamp(message: Any) -> int:
    return int(message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec)


def remember(
    cache: dict[int, Any], message: Any, log: Sidecar | None, name: str
) -> None:
    if log and stamp(message) in cache:
        log.emit("duplicate", name, stamp(message), channel=type(message).__name__)
    cache[stamp(message)] = message
    if len(cache) > 12:
        if log:
            log.emit("eviction", name, min(cache), channel=type(message).__name__)
        del cache[min(cache)]


class TrainObserver(Node):
    """Fuse exact Falcon image, calibration and detector stamps on Precision."""

    def __init__(self) -> None:
        super().__init__("train_observer")
        share: Path = Path(get_package_share_directory("oasis_perception_py"))
        self.rig: Registration = Registration(share / "config/boxcar.npz")
        self.track: Track = Track(share / "config/track.npz")
        path: str = self.declare_parameter("evidence_path", "").value
        self.log: Sidecar | None = Sidecar(Path(path)) if path else None
        if self.log:
            self.log.emit(
                "calibration",
                "all",
                time_ns(),
                schema=1,
                hashes={
                    f: sha256((share / "config" / f).read_bytes()).hexdigest()
                    for f in ("track.npz", "boxcar.npz")
                },
                station=self.rig.station,
                clock="ROS",
                clock_sigma_ns=None,
            )
            self.create_subscription(
                DiagnosticArray, "/diagnostics", self.settings, qos_profile_sensor_data
            )
        self.tags: dict[int, AprilTagDetectionArray] = {}
        self.info: dict[int, CameraInfo] = {}
        self.registered: dict[int, View] = {}
        self.last_camera: int = 0
        self.create_subscription(
            CameraInfo,
            "image_rect_full/camera_info",
            self.receive("falcon", self.registration_input),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            AprilTagDetectionArray,
            "apriltags_full",
            self.receive("falcon", self.registration_input),
            qos_profile_sensor_data,
        )
        self.cameras = self.create_publisher(
            PoseWithCovarianceStamped, "/oasis/falcon/optical_pose", 5
        )
        if self.declare_parameter("registration_only", False).value:
            return
        independent: bool = self.declare_parameter("independent_bridge", False).value
        self.gate: Consensus = Consensus(self.track, conservative=independent)
        self.continuity: Continuity = Continuity(self.track)
        self.panels: Panels = Panels(self.track, self.rig)
        self.bridge: Bridge | None = Bridge(self.panels) if independent else None
        self.station: Station = Station(self.track, self.rig)
        self.flow: dict[str, Flow] = {
            name: Flow(self.track) for name in ("station", "hallway", "falcon")
        }
        self.images: deque[Image] = deque(maxlen=8)
        self.last: int = 0
        self.hallway: dict[int, PoseWithCovarianceStamped] = {}
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/oasis/hallway/optical_pose",
            self.receive("hallway", partial(self.input_frame, "hallway")),
            qos_profile_sensor_data,
        )
        self.calibration: dict[str, dict[int, CameraInfo]] = {}
        self.frames: dict[str, dict[int, Image]] = {}
        for name, feed in FIXED_CAMERAS.items():
            self.calibration[name] = {}
            self.frames[name] = {}
            self.create_subscription(
                CameraInfo,
                "/oasis/" + feed.camera_info,
                self.receive(name, partial(self.input_frame, name)),
                qos_profile_sensor_data,
            )
            # Local raw images span many DDS fragments. Reliable delivery
            # recovers missing fragments before the calibration expires.
            self.create_subscription(
                Image,
                "/oasis/" + feed.decoded,
                self.receive(name, partial(self.input_frame, name)),
                QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE),
            )
        self.create_subscription(
            Image,
            "image_rect_full",
            self.receive("falcon", self.enqueue),
            qos_profile_sensor_data,
        )
        self.observations = self.create_publisher(
            BoxcarEstimate, "/oasis/boxcar/observation", 5
        )
        self.create_timer(0.01, self.present)

    def settings(self, message: DiagnosticArray) -> None:
        if self.log:
            for status in message.status:
                values: dict[str, str] = {v.key: v.value for v in status.values}
                if "SensorTimestamp" in values or "ExposureTime" in values:
                    self.log.emit(
                        "settings",
                        message.header.frame_id,
                        stamp(message),
                        hardware=status.hardware_id,
                        values=values,
                    )

    def receive(
        self, name: str, callback: Callable[[Any], None]
    ) -> Callable[..., None]:
        if not self.log:
            return callback

        def dispatch(message: Any, info: MessageInfo) -> None:
            assert self.log is not None
            start: int = time_ns()
            fields: Trace = {}
            if isinstance(message, Image):
                fields.update(
                    encoding=message.encoding,
                    bytes=len(message.data),
                    width=message.width,
                    height=message.height,
                )
            else:
                fields["metadata"] = message_to_ordereddict(message)
            self.log.emit(
                "receipt",
                name,
                stamp(message),
                channel=type(message).__name__,
                frame=message.header.frame_id,
                dispatch_ns=start,
                dds_ns=info.get("received_timestamp"),
                publication_ns=info.get("source_timestamp"),
                **fields,
            )
            callback(message)

        return dispatch

    def enqueue(self, message: Image) -> None:
        if self.log and len(self.images) == self.images.maxlen:
            self.log.emit("eviction", "falcon", stamp(self.images[0]), channel="Image")
        self.images.append(message)

    def input_frame(
        self,
        name: str,
        message: CameraInfo | Image | PoseWithCovarianceStamped,
    ) -> None:
        t: int = stamp(message)
        if t <= self.gate.latest.get(name, 0):
            if self.log:
                self.log.emit(
                    "late or duplicate", name, t, channel=type(message).__name__
                )
            return
        frames: dict[int, Image] = self.frames[name]
        infos: dict[int, CameraInfo] = self.calibration[name]
        if isinstance(message, CameraInfo):
            remember(infos, message, self.log, name)
        elif isinstance(message, PoseWithCovarianceStamped):
            if message.header.frame_id != "world":
                if self.log:
                    self.log.emit("invalid pose frame", name, t)
                return
            remember(self.hallway, message, self.log, name)
        else:
            remember(frames, message, self.log, name)
        if (
            t not in frames
            or t not in infos
            or (name == "hallway" and t not in self.hallway)
        ):
            return
        frame: Image = frames.pop(t)
        info: CameraInfo = infos.pop(t)
        station: bool = name == "station"
        view: View = self.station.view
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
        trace: Trace | None = (
            {"reason": "calibration", "start_ns": time_ns(), "shape": shape}
            if self.log
            else None
        )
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
                image: np.ndarray = decoded_bgr(
                    frame.data,
                    frame.encoding,
                    frame.height,
                    frame.width,
                    frame.step,
                    shape,
                )
                if trace is not None:
                    trace.update(decoded_ns=time_ns(), reason="detector")
                if station:
                    fix = self.station.locate(image, trace)
                else:
                    fix = self.panels.locate(image, trace)
                    history = self.gate.history.get("station")
                    if fix and history:
                        reference = min(history, key=lambda pair: abs(pair[0] - t))
                        checked: int = self.get_clock().now().nanoseconds
                        conflict: bool = self.continuity.conflicts(
                            t, fix, reference, checked
                        )
                        if trace is not None:
                            trace.update(
                                station_reference_ns=reference[0],
                                checked_ns=checked,
                                station_conflict=conflict,
                            )
                        if conflict:
                            if trace is not None:
                                trace.update(raw=fix, reason="station disagreement")
                            fix = None
                    if fix and not self.continuity.accept(t, fix):
                        if trace is not None:
                            trace.update(raw=fix, reason="disconnected panel")
                        fix = None
                if fix is not None:
                    fix = self.refine(name, t, image, view, fix, trace)
        except (cv.error, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            fix = None
            if trace is not None:
                trace["reason"] = str(error)
        self.record(name, t, fix, trace)
        # Station has its own exposure clock. A live Falcon stream can
        # lack a registered panel or arrive after this view has cleared.
        if station and fix is not None:
            self.output(frame.header, t)

    def refine(
        self,
        name: str,
        t: int,
        image: np.ndarray,
        view: View,
        fix: Fix,
        trace: Trace | None,
    ) -> Fix:
        flow: Flow = self.flow[name]
        if trace is not None:
            trace.update(
                raw=fix, previous_ns=flow.t if flow.image is not None else None
            )
            uv: np.ndarray = view.project(
                self.track.poses(fix.s + np.array([-4, 4])), BODY
            )
            trace["px_per_mm"] = np.linalg.norm((uv[1] - uv[0]).mean(0)) / 8
        result: Fix = flow.update(t, image, view, fix)
        if trace is not None and result.flow_from_ns:
            duration: float = (t - result.flow_from_ns) * 1e-9
            trace.update(
                flow_mm=result.speed * duration,
                flow_sigma_mm=result.speed_sigma * duration,
            )
        return result

    def record(
        self, name: str, t: int, fix: Fix | None, trace: Trace | None = None
    ) -> None:
        if self.log:
            fields: Trace = trace or {"reason": "invalid pose"}
            if fix is not None:
                fields["reason"] = "accepted"
            self.log.emit(
                "detection", name, t, done_ns=time_ns(), refined=fix, **fields
            )
        if fix is None:
            self.flow[name].reset()
        self.gate.update(name, t, fix)

    def registration_input(self, message: CameraInfo | AprilTagDetectionArray) -> None:
        """Register on matching metadata even when the full HD image drops."""
        if isinstance(message, CameraInfo):
            remember(self.info, message, self.log, "falcon")
        else:
            remember(self.tags, message, self.log, "falcon")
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
            trace: Trace | None = {} if self.log else None
            camera: np.ndarray | None = camera_pose(self.rig.tags, quads, k, trace)
            if self.log:
                self.log.emit(
                    "registration", "falcon", t, optical=camera, quality=trace
                )
            if camera is None:
                return
            self.camera_observation(info.header, camera)
            self.last_camera = t
            self.registered[t] = View(camera @ self.track.world, k)
            if len(self.registered) > 12:
                if self.log:
                    self.log.emit(
                        "eviction",
                        "falcon",
                        min(self.registered),
                        channel="registration",
                    )
                del self.registered[min(self.registered)]
        except (cv.error, ValueError, np.linalg.LinAlgError) as error:
            if self.log:
                self.log.emit("registration failure", "falcon", t, reason=str(error))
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
            or image.step < image.width * 3
            or len(image.data) != image.height * image.step
        ):
            if self.log:
                self.log.emit("invalid or late image", "falcon", t)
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
        trace: Trace | None = (
            {"reason": "missing pose or geometry", "start_ns": time_ns()}
            if self.log
            else None
        )
        if view is not None and (image.width, image.height) == (1920, 1080):
            now: int = self.get_clock().now().nanoseconds
            auxiliary = (
                None
                if self.bridge
                else (
                    self.gate.sample("station", t, now)
                    or self.gate.sample("hallway", t, now)
                )
            )
            if trace is not None:
                trace.update(seed=auxiliary, reason="panel" if auxiliary else "no seed")
            if self.bridge is not None:
                result: Trace = trace if trace is not None else {}
                try:
                    fix = self.bridge.update(t, frame, view, result)
                    offset[0] = result.get("x_offset", 0)
                except (cv.error, ValueError, np.linalg.LinAlgError) as error:
                    result["reason"] = str(error)
            elif auxiliary is not None:
                try:
                    located = self.panels.confirm(frame, view, auxiliary[1], trace)
                    if located is not None:
                        fix, offset = located
                        fix = self.refine("falcon", t, frame, view, fix, trace)
                except (cv.error, ValueError, np.linalg.LinAlgError) as error:
                    self.get_logger().warning(str(error), throttle_duration_sec=5.0)
                    fix = None
                    if trace is not None:
                        trace["reason"] = str(error)
        self.record("falcon", t, fix, trace)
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
        if self.log:
            self.log.emit(
                "pose", "falcon", stamp(obs), pose=message_to_ordereddict(obs)
            )
        self.cameras.publish(obs)

    def output(
        self, header: Header, t: int, offset: np.ndarray | None = None
    ) -> Fix | None:
        trace: Trace | None = {} if self.log else None
        fix = self.gate.match(t, self.get_clock().now().nanoseconds, trace)
        if self.log and not fix:
            self.log.emit(
                "attempt",
                "falcon" if offset is not None else "station",
                t,
                fusion=trace,
            )
        if fix is None:
            return None
        msg: BoxcarEstimate = BoxcarEstimate(header=Header(frame_id="track"))
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
            self.gate.epoch, 1_000_000_000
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
        if self.log:
            self.log.emit(
                "attempt",
                "falcon" if offset is not None else "station",
                t,
                fusion=trace,
                emitted_ns=time_ns(),
                estimate=message_to_ordereddict(msg),
            )
        return fix


def main() -> None:
    cv.setNumThreads(1)
    rclpy.init()
    node: TrainObserver = TrainObserver()
    try:
        rclpy.spin(node)
    finally:
        if node.log:
            node.log.close()
            if node.log.error or node.log.lost:
                node.get_logger().warning(
                    f"Optical evidence incomplete: {node.log.error}, {node.log.lost} dropped"
                )
        node.destroy_node()
        rclpy.try_shutdown()
