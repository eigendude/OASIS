################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Archive native JPEGs and optionally publish source-timed measurements."""

from __future__ import annotations

import argparse
import json
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import rclpy
from oasis_perception.cli.boxcar_motion_cli import read_frame
from oasis_perception.motion.archive import Clip
from oasis_perception.motion.archive import verify
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.checkerboard import NS
from oasis_perception.motion.flying import BoxcarTracker
from oasis_perception.motion.flying import Observation
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from oasis_msgs.msg import CheckerboardDetection


def decode_jpeg(payload: bytes, encoding: str, shape: tuple[int, int]) -> np.ndarray:
    """Accept only complete Station JPEGs at the calibrated height and width."""
    if (
        encoding.lower() not in ("jpeg", "jpg", "bgr8; jpeg compressed bgr8")
        or not payload.startswith(b"\xff\xd8")
        or not payload.endswith(b"\xff\xd9")
    ):
        raise ValueError("Expected a complete Station BGR JPEG")
    pixels: np.ndarray = cv2.imdecode(
        np.frombuffer(payload, np.uint8), cv2.IMREAD_UNCHANGED
    )
    if pixels is None or pixels.dtype != np.uint8 or pixels.shape != (*shape, 3):
        raise ValueError("Invalid Station JPEG or geometry")
    return pixels


def timing(channel: str, msg: Any, info: MessageInfo) -> dict[str, Any]:
    now: int = time.time_ns()
    stamp: int = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
    return {
        "channel": channel,
        "exposure_ns": stamp,
        "published_ns": info.get("source_timestamp"),
        "dds_ns": info.get("received_timestamp"),
        "dispatch_ns": now,
        "age_ns": now - stamp,
        "decoded_ns": None,
        "tracked_ns": None,
        "motion_sent_ns": None,
        "order": "",
        "file": "",
        "sha256": "",
        "error": "",
    }


class Recorder:
    """Never feed reordered images to a stateful tracker."""

    def __init__(self, clip: Clip, publish: Callable[[str], None]) -> None:
        self.clip: Clip = clip
        self.publish: Callable[[str], None] = publish
        self.camera: dict[str, Any] = {}
        self.tracker: BoxcarTracker | None = None
        self.latest: int = 0
        self.seen: set[int] = set()

    def image(self, msg: CompressedImage, delivery: MessageInfo) -> None:
        row: dict[str, Any] = timing("image", msg, delivery)
        stamp: int = row["exposure_ns"]
        line: str | None = None
        payload: bytes = bytes(msg.data)
        try:
            if (
                not self.camera
                or msg.header.frame_id != self.camera["frame"]
                or not 0 < stamp <= row["dispatch_ns"]
            ):
                raise ValueError(
                    "Missing intrinsics, frame mismatch or invalid exposure"
                )
            pixels: np.ndarray = decode_jpeg(
                payload, msg.format, (self.camera["height"], self.camera["width"])
            )
            row["decoded_ns"] = time.time_ns()
            if stamp in self.seen:
                row["order"] = "duplicate"
                self.clip.duplicates += 1
            elif stamp < self.latest:
                row["order"] = "reordered"
                self.clip.reordered += 1
            else:
                row["order"] = "forward"
                self.latest = stamp
            self.seen.add(stamp)
            if self.tracker and row["order"] == "forward":
                observation: Observation = self.tracker.sample(stamp, pixels)
                row["tracked_ns"] = time.time_ns()
                line = json.dumps(observation, allow_nan=False)
                self.publish(line)
                row["motion_sent_ns"] = time.time_ns()
        except (ValueError, cv2.error, RuntimeError) as exc:
            row["error"] = self.clip.error = str(exc)
            self.clip.rejected += 1
        self.clip.save(row, payload if row["order"] else None, line)

    def detection(self, msg: CheckerboardDetection, delivery: MessageInfo) -> None:
        row: dict[str, Any] = timing("board", msg, delivery)
        data: dict[str, Any] = message_to_ordereddict(msg)
        if msg.header.frame_id != self.camera["frame"]:
            row["error"] = self.clip.error = "Unexpected board frame"
            self.clip.rejected += 1
        self.clip.save(row, board=data)


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--seconds", type=int, default=20)
    parser.add_argument("--topic", default="/oasis/station/sd")
    parser.add_argument("--detections", default="/oasis/station/checkerboard_detection")
    parser.add_argument("--motion", default="/oasis/station/boxcar_motion")
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--current-board", type=Path)
    parser.add_argument("--tilted-from", type=Path)
    args: argparse.Namespace = parser.parse_args()
    if args.verify:
        print(json.dumps(verify(args.output)))
        return
    if (
        args.seconds <= 0
        or bool(args.reference) != (args.seed is not None)
        or (args.current_board and not args.reference)
        or (args.tilted_from and not args.current_board)
    ):
        parser.error(
            "Use a positive duration, paired reference and seed, and a current board for tilt"
        )
    rclpy.init(args=[])
    node: Node = rclpy.create_node("boxcar_camera_recorder")
    try:
        with Clip(args.output) as clip:
            publisher: Publisher[String] | None = (
                node.create_publisher(String, args.motion, 10)
                if args.reference
                else None
            )

            def publish(line: str) -> None:
                if publisher:
                    publisher.publish(String(data=line))

            camera: Recorder = Recorder(clip, publish)

            def info(msg: CameraInfo) -> None:
                values: dict[str, Any] = {
                    "model": msg.distortion_model,
                    "width": msg.width,
                    "height": msg.height,
                    "frame": msg.header.frame_id,
                    "topic": args.topic,
                    "transport": "jpeg",
                    "k": list(msg.k),
                    "r": list(msg.r),
                    "d": list(msg.d),
                    "p": list(msg.p),
                }
                if camera.camera:
                    if camera.camera != values:
                        raise ValueError("Calibration changed during recording")
                    return
                camera.camera = values
                clip.store("intrinsics.json", values)
                if args.reference:
                    view: SideView = SideView.calibrate(
                        values, read_frame(args.reference)
                    )
                    if args.current_board:
                        anchor: SideView | None = (
                            SideView.calibrate(values, read_frame(args.tilted_from))
                            if args.tilted_from
                            else None
                        )
                        current: SideView = SideView.calibrate(
                            values, read_frame(args.current_board), tilted_from=anchor
                        )
                        view = (
                            view.registered_tilt(anchor, current)
                            if anchor
                            else view.registered(current)
                        )
                    camera.tracker = BoxcarTracker(view, args.seed)
                    clip.store(
                        "registration.json",
                        {
                            "seed": args.seed,
                            "residual_px": view.residual_px,
                            "board_mm": view.board_mm,
                            "face_mm": view.face_mm,
                            "camera_from_board": view.camera_from_board.tolist(),
                            "tracking_pixel_to_board_right_down": view.inverse.tolist(),
                        },
                    )

            stop: float = time.monotonic() + args.seconds
            node.create_subscription(
                CameraInfo, args.topic + "/camera_info", info, qos_profile_sensor_data
            )
            while not camera.camera and time.monotonic() < stop:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not camera.camera:
                raise ValueError("No camera calibration received")
            node.create_subscription(
                CheckerboardDetection,
                args.detections,
                camera.detection,
                qos_profile_sensor_data,
            )
            node.create_subscription(
                CompressedImage, args.topic + "/image_raw/compressed", camera.image, 10
            )
            stop = time.monotonic() + args.seconds
            while time.monotonic() < stop:
                rclpy.spin_once(node, timeout_sec=0.1)
        print(json.dumps(verify(args.output)))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
