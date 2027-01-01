################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Publish GPU utilization independently of safety and host telemetry."""

import json
import subprocess
from dataclasses import asdict

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.publisher import Publisher
from std_msgs.msg import Float32
from std_msgs.msg import String

from oasis_drivers.system.gpu import Radeon
from oasis_drivers.system.gpu import Reader
from oasis_drivers.system.gpu import Sample
from oasis_drivers.system.gpu import detect
from oasis_home.utils.smarthome_config import SmarthomeConfig


class GPUMonitor(Node):
    def __init__(self, host: str, reader: Reader) -> None:
        super().__init__(f"gpu_monitor_{host}", namespace=f"/oasis/{host}")
        self.reader: Reader = reader
        self.percent: Publisher = self.create_publisher(Float32, "gpu_utilization", 1)
        self.observations: Publisher = self.create_publisher(String, "gpu_sample", 1)
        if isinstance(reader, Radeon):
            # Keep the sampling cadence distinct from common display refresh rates
            self.create_timer(1 / 103, reader.tick)
        self.create_timer(1.0, self.publish_sample)

    def publish_sample(self) -> None:
        stamp_ns: int = self.get_clock().now().nanoseconds
        try:
            sample: Sample | None = self.reader()
        except (
            OSError,
            ValueError,
            KeyError,
            TypeError,
            subprocess.SubprocessError,
        ) as exc:
            self.get_logger().warning(
                f"GPU read failed: {exc}", throttle_duration_sec=60
            )
            return
        if sample is None:
            return
        self.observations.publish(
            String(data=json.dumps({"stamp_ns": stamp_ns, **asdict(sample)}))
        )
        self.percent.publish(Float32(data=sample.percent))


def main() -> None:
    reader: Reader | None = detect()
    if reader is None:
        print("No supported GPU utilization counter")
        return
    try:
        with rclpy.init():
            monitor: GPUMonitor = GPUMonitor(SmarthomeConfig().HOST_ID, reader)
            try:
                rclpy.spin(monitor)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            except rclpy_implementation.RCLError:
                # SIGTERM can invalidate the wait set while spin is waking
                if monitor.context.ok():
                    raise
            finally:
                monitor.destroy_node()
    finally:
        if isinstance(reader, Radeon):
            reader.close()


if __name__ == "__main__":
    main()
