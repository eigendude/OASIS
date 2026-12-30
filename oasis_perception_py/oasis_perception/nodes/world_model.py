################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""MegaPegasus writer for accepted T0 surveys and optical priors."""

from __future__ import annotations

import json
import os
import sqlite3
from pathlib import Path

import cv2 as cv
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from oasis_perception.world.archive import Record
from oasis_perception.world.archive import encode
from oasis_perception.world.evidence import Evidence
from oasis_perception.world.runtime import World
from oasis_perception.world.runtime import authority
from oasis_perception.world.station import Station
from oasis_perception.world.survey import load
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import String


def message(row: Record) -> String:
    return String(data=encode(row).decode())


class Coordinator:
    """One serialized callback group. ROS input can never accept a revision."""

    def __init__(self, node: Node, owner: World) -> None:
        self.node: Node = node
        self.owner: World = owner
        self.runtime: Evidence = Evidence(owner, self.now())
        self.station: Station = Station(self.runtime)
        retained: QoSProfile = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        node.create_subscription(String, "/oasis/world/map_source", self.bind, retained)
        self.priors: Publisher = node.create_publisher(
            String, "/oasis/world/priors", retained
        )
        self.geometry: Publisher = node.create_publisher(
            String, "/oasis/world/geometry", retained
        )
        self.vehicle: Publisher = node.create_publisher(
            String, "/oasis/world/vehicle", 3
        )
        self.observations: Publisher = node.create_publisher(
            String, "/oasis/world/observation", 5
        )
        node.create_subscription(String, "/oasis/world/visual_evidence", self.visual, 5)
        node.create_subscription(String, "/oasis/boxcar/state_evidence", self.boxcar, 3)
        self.relative: Publisher = node.create_publisher(
            String, "/oasis/world/station_relative", 3
        )
        node.create_subscription(
            PoseWithCovarianceStamped, "/oasis/station/pose", self.pose, 5
        )
        node.create_subscription(
            String, "/oasis/station/mount_evidence", self.support, 5
        )
        # Poll only the local decision file, outside frame processing
        node.create_timer(1.0, self.poll)
        self.publish()

    def now(self) -> int:
        return self.node.get_clock().now().nanoseconds

    def publish(self) -> None:
        self.geometry.publish(
            message(
                {
                    "schema": "oasis.geometry/1",
                    "revision": self.owner.revision,
                    "world": self.owner.world if self.owner.attached else None,
                }
            )
        )
        self.priors.publish(message(self.owner.status()))

    def poll(self) -> None:
        try:
            if self.owner.poll():
                self.runtime = Evidence(self.owner, self.now())
                source: Record | None = self.station.source
                self.station = Station(self.runtime)
                if source:
                    self.station.bind(source)
                self.publish()
        except (
            ValueError,
            KeyError,
            IndexError,
            TypeError,
            AttributeError,
            ArithmeticError,
            OSError,
            sqlite3.Error,
            np.linalg.LinAlgError,
            cv.error,
        ) as exc:
            self.node.get_logger().error(
                f"World decision rejected ({exc})", throttle_duration_sec=10.0
            )

    def bind(self, msg: String) -> None:
        try:
            self.station.bind(json.loads(msg.data))
        except (ValueError, KeyError, TypeError):
            self.station.source = None
            self.node.get_logger().warning(
                "Unmatched landmark survey", throttle_duration_sec=5.0
            )

    def pose(self, msg: PoseWithCovarianceStamped) -> None:
        if msg.header.frame_id == "T0" and self.relative.get_subscription_count():
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            self.pair(
                "pose",
                stamp,
                {
                    "xyz_xyzw": [p.x, p.y, p.z, q.x, q.y, q.z, q.w],
                    "covariance": list(map(float, msg.pose.covariance)),
                },
            )

    def support(self, msg: String) -> None:
        if self.relative.get_subscription_count():
            try:
                stamp: int = int(msg.data.split(maxsplit=2)[1])
            except (IndexError, ValueError):
                return
            self.pair("support", stamp, {"wire": msg.data})

    def pair(self, key: str, stamp: int, item: Record) -> None:
        try:
            result: Record | None = self.station.push(key, stamp, item, self.now())
            if result is not None:
                self.relative.publish(message(result))
        except (
            ValueError,
            IndexError,
            KeyError,
            ArithmeticError,
            np.linalg.LinAlgError,
        ) as exc:
            self.node.get_logger().warning(
                f"Station evidence rejected ({exc})", throttle_duration_sec=5.0
            )

    def visual(self, msg: String) -> None:
        self.receive(msg, False)

    def boxcar(self, msg: String) -> None:
        if self.vehicle.get_subscription_count():
            self.receive(msg, True)

    def receive(self, msg: String, vehicle: bool) -> None:
        before: set[str] = set(self.owner.quarantined)
        try:
            row: Record = json.loads(msg.data)
            if (row["schema"] == "oasis.boxcar/1") != vehicle:
                raise ValueError("Unexpected evidence topic")
            data: Record = self.runtime.consume(row, self.now())
            output: Publisher = self.vehicle if vehicle else self.observations
            output.publish(message(data))
        except (
            ValueError,
            KeyError,
            IndexError,
            TypeError,
            AttributeError,
            ArithmeticError,
            np.linalg.LinAlgError,
            cv.error,
        ) as exc:
            self.node.get_logger().warning(
                f"World evidence rejected ({exc})", throttle_duration_sec=5.0
            )
        finally:
            if self.owner.quarantined != before:
                self.priors.publish(message(self.owner.status()))


def main() -> None:
    state: Path = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
    archive: Path = state / "oasis/world/world.db"
    root: Path = Path(get_package_share_directory("oasis_visualization"))
    override: str | None = os.environ.get("OASIS_LANDMARKS")
    world: Record = load(
        root / "config/train.yml.gz", Path(override) if override else None
    )
    with authority(archive, world) as owner, rclpy.init():
        node: Node = rclpy.create_node("world_model")
        try:
            Coordinator(node, owner)
            rclpy.spin(node)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main()
