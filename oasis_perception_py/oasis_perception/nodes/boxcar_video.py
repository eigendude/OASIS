################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Record a bounded, timestamped camera clip without any train subscriptions."""

import argparse
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image


TOPIC: str = "/oasis/station/sd"
NS: int = 1_000_000_000
# Three reliable frames absorb brief disk stalls at the nominal 15 Hz
QUEUE: int = 3


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, default=20)
    parser.add_argument("--topic", default=TOPIC)
    args: argparse.Namespace = parser.parse_args()
    if not 1 <= args.seconds <= 300:
        parser.error("choose 1 to 300 seconds")
    root: Path = args.output
    root.mkdir(mode=0o700, parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    node: Node = rclpy.create_node(
        "boxcar_camera_recorder", enable_rosout=False, start_parameter_services=False
    )
    camera: dict[str, object] = {}
    last: int = 0
    count: int = 0
    longest: int = 0

    def info(msg: CameraInfo) -> None:
        values: dict[str, object] = {
            "model": msg.distortion_model,
            "width": msg.width,
            "height": msg.height,
            "frame": msg.header.frame_id,
            "topic": args.topic,
            "k": list(msg.k),
            "r": list(msg.r),
            "d": list(msg.d),
            "p": list(msg.p),
        }
        if camera and values != camera:
            raise ValueError("Camera calibration changed")
        if not camera:
            camera.update(values)
            (root / "intrinsics.json").write_text(json.dumps(camera) + "\n")

    def image(msg: Image) -> None:
        nonlocal last, longest, count
        receipt: int = time.time_ns()
        if not camera:
            return
        stamp: int = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
        if (
            stamp <= last
            or msg.encoding != "bgr8"
            or msg.width != camera["width"]
            or msg.height != camera["height"]
            or msg.header.frame_id != camera["frame"]
        ):
            raise ValueError("Unexpected frame geometry, encoding or timestamp")
        pixels: np.ndarray = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.step
        )
        pixels = pixels[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        if not cv2.imwrite(
            str(root / f"{stamp}.jpg"), pixels, [cv2.IMWRITE_JPEG_QUALITY, 97]
        ):
            raise OSError("Could not write camera frame")
        if last:
            longest = max(longest, stamp - last)
        last = stamp
        count += 1
        writer.writerow((stamp, receipt))
        stream.flush()
        if count == 1 or count % 150 == 0:
            print(count, stamp, "max gap ms", longest / 1e6, flush=True)

    try:
        with (root / "frames.csv").open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("camera_ns", "received_ns"))
            node.create_subscription(
                CameraInfo, args.topic + "/camera_info", info, QUEUE
            )
            node.create_subscription(Image, args.topic + "/image_raw", image, QUEUE)
            end: float = time.monotonic() + args.seconds
            while time.monotonic() < end and not (root / "stop").exists():
                rclpy.spin_once(node, timeout_sec=0.2)
        if count < 2:
            raise RuntimeError("No usable camera sequence")
        print("Closed", count, "frames, max gap ms", longest / 1e6)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
