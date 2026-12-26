# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Optional passive receiver in a separate Mac process. No command topics."""

from __future__ import annotations

import json
import select
import sys
import time
from typing import Any

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String

from oasis_control.train.stop_location import Estimate
from oasis_control.train.stop_location import StopHistory
from oasis_msgs.msg import BoxcarEstimate
from oasis_msgs.msg import TrackSurvey


TRACK: str = "/oasis/boxcar/track"
STATUS: str = "/oasis/boxcar/optical/status"
SURVEY: str = "/oasis/track/survey"


def collect(node: Node, check: bool) -> int:
    history: StopHistory = StopHistory()

    def track(message: BoxcarEstimate) -> None:
        if message.header.frame_id == "track":
            stamp: Time = message.header.stamp
            history.tracks.append(
                Estimate(
                    stamp.sec * 1_000_000_000 + stamp.nanosec,
                    message.position_m,
                    message.velocity_mps,
                    message.covariance[0],
                    message.cameras,
                    tuple(float(x) for x in message.covariance),
                )
            )

    def support(message: String) -> None:
        history.status(message.data)

    frames: set[str] = set()

    def survey(message: TrackSurvey) -> None:
        frames.add(message.header.frame_id)
        history.receive_survey(
            message.header.frame_id, tuple(j.distance_m for j in message.joints)
        )

    live: QoSProfile = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    fixed: QoSProfile = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    node.create_subscription(BoxcarEstimate, TRACK, track, live)
    node.create_subscription(String, STATUS, support, live)
    node.create_subscription(TrackSurvey, SURVEY, survey, fixed)
    started: int = time.time_ns()
    # Allow four seconds for discovery in the passive installation check
    deadline: float = time.monotonic() + 4
    next_check: float = 0.0
    # A single low-rate console line, independent of the resident heartbeat
    display: float = time.monotonic() + 5
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.04)
        if time.monotonic() >= next_check:
            if any(node.count_publishers(name) > 1 for name in (TRACK, STATUS, SURVEY)):
                history.conflict = True
            next_check = time.monotonic() + 0.5
        if check:
            # Status can arrive one callback before its matching estimate.
            # Let discovery and the two streams settle before diagnosing gaps.
            remaining: float = deadline - time.monotonic()
            if remaining > 2 or (remaining > 0 and not history.joints):
                continue
            now: int = time.time_ns()
            row: dict[str, Any] = history.current(started, now)
            if remaining > 0 and not row:
                continue
            joined: set[int] = {e.ns for e in history.tracks} & {
                s.ns for s in history.support
            }
            print(
                f"Tracker check · {len(history.tracks)} estimates · "
                f"{len(history.support)} statuses · {len(joined)} exact joins · "
                f"{len(history.joints)} survey joints · frames {sorted(frames)}"
            )
            if row:
                print(
                    f"Current rear estimate {row['location']} · {row['state']} · "
                    f"query age {(now - row['ns']) / 1e6:.1f} ms · observation age "
                    f"{(now - row['observed_ns']) / 1e6:.1f} ms"
                )
                return 0 if history.joints else 1
            print(
                "No current supported position. Check visibility, tracker, ROS domain and clocks."
            )
            return 1
        if time.monotonic() >= display:
            display = time.monotonic() + 15
            current: dict[str, Any] = history.current(started, time.time_ns())
            print(
                (
                    f"Optical {current['state']} · {current['location']} · "
                    f"{current['velocity_mps']:+.3f} m/s"
                    if current
                    else "Optical · no fresh supported estimate"
                ),
                file=sys.stderr,
                flush=True,
            )
        if select.select([sys.stdin], [], [], 0)[0]:
            command: str = sys.stdin.readline()
            if command:
                start, stop, end = json.loads(command)
                print(
                    json.dumps(history.report(start, stop, end), allow_nan=False),
                    flush=True,
                )
            return 0
    return 1


def main() -> int:
    rclpy.init(args=[])
    node: Node = Node(
        "train_stop_listener", enable_rosout=False, start_parameter_services=False
    )
    try:
        return collect(node, "--check" in sys.argv)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
