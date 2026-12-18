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
from collections import deque
from pathlib import Path
from typing import cast

import cv2
import numpy as np
import rclpy
from oasis_perception.motion.archive import Archive
from oasis_perception.motion.boxcar import SideView
from oasis_perception.motion.edge import Panel
from oasis_perception.motion.flying import FlyingPanel
from oasis_perception.motion.lap import LapPanel
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import MessageInfo
from rclpy.subscription import Subscription
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from std_msgs.msg import String

from oasis_msgs.msg import CheckerboardDetection


TOPIC: str = "/oasis/station/sd"
NS: int = 1_000_000_000
# Three reliable frames absorb brief disk stalls at the nominal 15 Hz
QUEUE: int = 3
# Allow up to three nominal frame periods for the last detector result
DRAIN_SECONDS: float = 0.2


def decode_jpeg(payload: bytes, encoding: str, shape: tuple[int, int]) -> np.ndarray:
    """Accept only complete Station JPEGs at the calibrated height and width."""
    if (
        encoding != "bgr8; jpeg compressed bgr8"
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


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    interval = parser.add_mutually_exclusive_group()
    interval.add_argument("--seconds", type=int, default=20)
    interval.add_argument(
        "--until-stop",
        action="store_true",
        help="Keep recording until the campaign writes the output/stop marker",
    )
    parser.add_argument("--topic", default=TOPIC)
    parser.add_argument(
        "--retain-all",
        action="store_true",
        help="Keep native frames throughout the bounded clip, including idle time",
    )
    parser.add_argument(
        "--jpeg",
        action="store_true",
        help="Record the native Station JPEG stream without recompression",
    )
    parser.add_argument(
        "--detections",
        default="/oasis/station/checkerboard_detection",
        help="Stamped corner topic for the same raw camera",
    )
    parser.add_argument(
        "--reference", type=Path, help="Empty Station board calibration JPEG"
    )
    parser.add_argument(
        "--seed", type=int, help="Initial near panel edge in rectified pixels"
    )
    parser.add_argument(
        "--current-board",
        type=Path,
        help="Visible board at the current camera pose, registered to --reference",
    )
    parser.add_argument(
        "--tilted-from",
        type=Path,
        help="Earlier empty board to anchor the top four visible rows of --current-board",
    )
    parser.add_argument(
        "--lap",
        action="store_true",
        help="Observe leading and trailing edges independently",
    )
    parser.add_argument(
        "--flying",
        action="store_true",
        help="Record continuous crossings with optical handoff evidence",
    )
    args: argparse.Namespace = parser.parse_args()
    if args.flying and not (args.lap and args.retain_all and args.current_board):
        parser.error("--flying requires --lap, --current-board and --retain-all")
    if args.lap and not args.reference:
        parser.error("--lap requires a calibrated reference")
    if args.tilted_from and not args.current_board:
        parser.error("--tilted-from requires --current-board")
    if args.current_board and not args.reference:
        parser.error("--current-board requires --reference")
    if args.until_stop and not args.retain_all:
        parser.error("--until-stop requires --retain-all")
    if not 1 <= args.seconds <= 300:
        parser.error("choose 1 to 300 seconds or use --until-stop")
    if bool(args.reference) != (args.seed is not None) or (
        args.seed is not None and not 35 <= args.seed < 610
    ):
        parser.error("provide both --reference and --seed between 35 and 609")
    root: Path = args.output
    root.mkdir(mode=0o700, parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    node: Node = rclpy.create_node(
        "boxcar_camera_recorder", enable_rosout=False, start_parameter_services=False
    )
    camera: dict[str, object] = {}
    tracker: Panel | None = None
    motion: Publisher[String] | None = None
    history: deque[int] = deque()
    triggered: bool = False
    if args.reference:
        motion = node.create_publisher(String, "/oasis/station/boxcar_motion", QUEUE)
    last: int = 0
    count: int = 0
    longest: int = 0
    latest_result: int = 0

    def info(msg: CameraInfo) -> None:
        nonlocal tracker
        values: dict[str, object] = {
            "model": msg.distortion_model,
            "width": msg.width,
            "height": msg.height,
            "frame": msg.header.frame_id,
            "topic": args.topic,
            "transport": "jpeg" if args.jpeg else "raw",
            "k": list(msg.k),
            "r": list(msg.r),
            "d": list(msg.d),
            "p": list(msg.p),
        }
        if camera and values != camera:
            raise ValueError("Camera calibration changed")
        if not camera:
            camera.update(values)
            if args.reference:
                board: np.ndarray | None = cv2.imread(str(args.reference))
                if board is None:
                    raise ValueError("Unreadable empty board reference")
                view: SideView = SideView.calibrate(camera, board)
                if args.current_board:
                    current: np.ndarray | None = cv2.imread(str(args.current_board))
                    if current is None:
                        raise ValueError("Unreadable current board reference")
                    anchor = None
                    if args.tilted_from:
                        empty = cv2.imread(str(args.tilted_from))
                        if empty is None:
                            raise ValueError("Missing pre-tilt full board")
                        anchor = SideView.calibrate(camera, empty)
                    pose = SideView.calibrate(camera, current, tilted_from=anchor)
                    view = (
                        view.registered_tilt(anchor, pose)
                        if anchor
                        else view.registered(pose)
                    )
                    (root / "registration.json").write_text(
                        json.dumps(
                            {
                                "reference": str(args.reference),
                                "current": str(args.current_board),
                                "tilted_from": (
                                    str(args.tilted_from) if anchor else None
                                ),
                                "calibration_rows": 4 if anchor else 6,
                                "residual_px": view.residual_px,
                                "board_mm": view.board_mm,
                                "seed": args.seed,
                                "camera_from_board": view.camera_from_board.tolist(),
                                "face_mm": view.face_mm,
                                "tracking_pixel_to_board_right_down": view.inverse.tolist(),
                            }
                        )
                        + "\n"
                    )
                tracker = (
                    FlyingPanel if args.flying else LapPanel if args.lap else Panel
                )(view, args.seed)
            (root / "intrinsics.json").write_text(json.dumps(camera) + "\n")

    def image(msg: Image | CompressedImage, delivery: MessageInfo) -> None:
        nonlocal last, longest, count
        receipt: int = time.time_ns()
        if not camera:
            return
        stamp: int = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
        if stamp <= 0 or stamp > receipt or msg.header.frame_id != camera["frame"]:
            raise ValueError("Unexpected camera frame or timestamp")
        # Preserve reordered camera evidence off the live timeline.
        # Never overwrite a prior exposure, advance optical flow, or
        # terminate the tracking publisher on a retransmission.
        if stamp <= last:
            if isinstance(msg, CompressedImage):
                original = bytes(msg.data)

                def retain_late() -> None:
                    target = root / "late"
                    target.mkdir(exist_ok=True)
                    (target / f"{stamp}-{receipt}.jpg").write_bytes(original)

                archive.submit(retain_late)
            return
        path: Path = root / f"{stamp}.jpg"
        pixels: np.ndarray
        payload: bytes | None = None
        if isinstance(msg, CompressedImage):
            payload = bytes(msg.data)
            pixels = decode_jpeg(
                payload,
                msg.format,
                (cast(int, camera["height"]), cast(int, camera["width"])),
            )
        else:
            if (
                msg.encoding != "bgr8"
                or msg.width != camera["width"]
                or msg.height != camera["height"]
            ):
                raise ValueError("Unexpected frame geometry or encoding")
            pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            pixels = pixels[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        decoded: int = time.time_ns()
        observed: int = decoded
        sent: int = decoded
        line: str = ""
        remove: list[int] = []
        archive.check()
        if tracker and motion and decoded - stamp < 250_000_000:
            reading: dict[str, int | float | None] = tracker.sample(stamp, pixels)
            observed = time.time_ns()
            reading["recording"] = triggered
            line = json.dumps(reading, allow_nan=False)
            motion.publish(String(data=line))
            sent = time.time_ns()
            if not triggered and not args.retain_all:
                history.append(stamp)
                while history[0] < stamp - 5 * NS:
                    remove.append(history.popleft())
        published: int = int(delivery.get("source_timestamp") or 0)
        arrival: int = int(delivery.get("received_timestamp") or 0)
        depth: int = archive.pending.qsize()

        def persist() -> None:
            if payload is not None:
                if path.write_bytes(payload) != len(payload):
                    raise OSError("Short camera frame write")
            elif not cv2.imwrite(str(path), pixels, [cv2.IMWRITE_JPEG_QUALITY, 97]):
                raise OSError("Could not write camera frame")
            for old in remove:
                (root / f"{old}.jpg").unlink()
            if line:
                trace.write(line + "\n")
                trace.flush()
            writer.writerow((stamp, receipt))
            stream.flush()
            timings.writerow(
                (
                    "image",
                    stamp,
                    published,
                    arrival,
                    receipt,
                    decoded,
                    observed,
                    sent,
                    time.time_ns(),
                    depth,
                )
            )

        archive.submit(persist)
        if last:
            longest = max(longest, stamp - last)
        last = stamp
        count += 1
        if count == 1 or count % 150 == 0:
            print(count, stamp, "max gap ms", longest / 1e6, flush=True)

    def detection(msg: CheckerboardDetection, delivery: MessageInfo) -> None:
        nonlocal latest_result
        stamp: int = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
        receipt: int = time.time_ns()
        latest_result = max(latest_result, stamp)

        def persist() -> None:
            detections.write(json.dumps(message_to_ordereddict(msg)) + "\n")
            timings.writerow(
                (
                    "board",
                    stamp,
                    delivery.get("source_timestamp"),
                    delivery.get("received_timestamp"),
                    receipt,
                    None,
                    None,
                    None,
                    time.time_ns(),
                    None,
                )
            )

        archive.submit(persist)

    def trigger(event: String) -> None:
        nonlocal triggered
        if json.loads(event.data).get("phase") == "ready":
            triggered = True

    try:
        with (root / "frames.csv").open("x", newline="") as stream, (
            root / "motion.jsonl"
        ).open("x") as trace, (root / "checkerboard.jsonl").open("x") as detections, (
            root / "delivery.csv"
        ).open(
            "x", newline=""
        ) as timeline, Archive() as archive:
            timings = csv.writer(timeline)
            timings.writerow(
                (
                    "channel",
                    "exposure_ns",
                    "published_ns",
                    "dds_ns",
                    "dispatch_ns",
                    "decoded_ns",
                    "tracked_ns",
                    "motion_sent_ns",
                    "archived_ns",
                    "queued",
                )
            )
            node.create_subscription(
                CheckerboardDetection,
                args.detections,
                detection,
                qos_profile_sensor_data,
            )
            if motion:
                node.create_subscription(
                    String, "/oasis/station/traction_event", trigger, QUEUE
                )
            writer = csv.writer(stream)
            writer.writerow(("camera_ns", "received_ns"))
            node.create_subscription(
                CameraInfo, args.topic + "/camera_info", info, QUEUE
            )
            images: Subscription[Image] | Subscription[CompressedImage]
            if args.jpeg:
                images = node.create_subscription(
                    CompressedImage,
                    args.topic + "/image_raw/compressed",
                    image,
                    # SD is a reliable publisher on this host. Best effort
                    # dropped locally even when the matching detector result
                    # and CameraInfo both arrived. Bound the queue as for raw.
                    QUEUE,
                )
            else:
                images = node.create_subscription(
                    Image, args.topic + "/image_raw", image, QUEUE
                )
            end: float = time.monotonic() + args.seconds
            while (args.until_stop or time.monotonic() < end) and not (
                root / "stop"
            ).exists():
                archive.check()
                rclpy.spin_once(node, timeout_sec=0.2)
            # Stop image and motion output before waiting for trailing metadata
            node.destroy_subscription(images)
            deadline: float = time.monotonic() + DRAIN_SECONDS
            while latest_result < last and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=max(0.0, deadline - time.monotonic()))
        if motion and history:
            # Keep the timestamp table aligned with the retained prehistory
            table: Path = root / "frames.csv"
            lines: list[str] = table.read_text().splitlines()
            table.write_text(
                "\n".join(
                    [
                        lines[0],
                        *(l for l in lines[1:] if int(l.split(",")[0]) >= history[0]),
                    ]
                )
                + "\n"
            )
        if count < 2:
            raise RuntimeError("No usable camera sequence")
        print("Closed", count, "frames, max gap ms", longest / 1e6)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
