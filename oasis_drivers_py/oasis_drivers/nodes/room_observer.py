################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Standalone DDS room context, independent of the traction graph."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Float32
from std_msgs.msg import String

from oasis_drivers.system.apple_smc import read_fan_rpm
from oasis_drivers.system.room import linux_fans
from oasis_drivers.system.room import load_references
from oasis_drivers.system.room import speed_metadata


class Room(Node):
    def __init__(self, host: str) -> None:
        super().__init__(
            "room_observer", namespace=f"/oasis/{host}", start_parameter_services=False
        )
        self.room_pub: Any = self.create_publisher(String, "room/context", 5)
        self.fans: Any = self.create_publisher(String, "fans/rpm", 2)
        self.create_timer(1.0, self.fan_sample)
        if sys.platform == "darwin":
            self.output: Any = self.create_publisher(
                String, "properties/speaker_source", 1
            )
            self.volume: Any = self.create_publisher(
                Float32, "properties/internal_speaker_volume_pct", 1
            )
        self.host: str = host
        self.references: dict[str, dict[str, Any]] = load_references(
            Path.home() / ".local/state/oasis/noise-fans/references.json", host
        )

    def send(self, data: dict[str, Any]) -> String:
        data["host"] = self.host
        message: String = String(data=json.dumps(data, allow_nan=False))
        self.room_pub.publish(message)
        return message

    def fan_sample(self) -> None:
        try:
            readings: dict[str, float] = (
                read_fan_rpm() if sys.platform == "darwin" else linux_fans(time.time_ns)
            )
        except (ValueError, OSError, AttributeError):
            readings = {}
        self.fans.publish(
            self.send(
                {
                    "kind": "fans",
                    "rpm": readings,
                    "stamp_ns": time.time_ns(),
                    **speed_metadata(readings, self.references),
                }
            )
        )

    def watch(self, executable: str) -> None:
        with subprocess.Popen([executable], stdout=subprocess.PIPE, text=True) as proc:
            assert proc.stdout is not None
            for line in proc.stdout:
                row: dict[str, Any] = json.loads(line)
                self.send(row)
                if row["kind"] == "output":
                    self.output.publish(String(data=row.get("name", "")))
                    self.volume.publish(
                        Float32(
                            data=float(row.get("internal_volume_pct", float("nan")))
                        )
                    )
            if rclpy.ok():
                rclpy.try_shutdown()


def main() -> None:
    parser: argparse.ArgumentParser = argparse.ArgumentParser()
    parser.add_argument("host")
    parser.add_argument("--core-audio")
    args: argparse.Namespace = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    with rclpy.init():
        node: Room = Room(args.host)
        if args.core_audio:
            threading.Thread(
                target=node.watch, args=(args.core_audio,), daemon=True
            ).start()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main()
