################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from oasis_perception.battery_gauge.detector import BatteryGaugeDetector
from oasis_perception.battery_gauge.sequence import FlashCalibration
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from sensor_msgs.msg import CompressedImage


# Limit the age of observations to one second at the 15 Hz Station camera
MAX_FRAME_AGE_NS: int = 1_000_000_000


class BatteryGaugeNode(Node):
    def __init__(self) -> None:
        super().__init__("battery_gauge")
        share: Path = Path(get_package_share_directory("oasis_perception_py"))
        reference: str = (
            self.declare_parameter(
                "reference_path",
                str(share / "config" / "falcon_battery_gauge.npz"),
                ParameterDescriptor(read_only=True),
            )
            .get_parameter_value()
            .string_value
        )
        self._detector: BatteryGaugeDetector = BatteryGaugeDetector(
            reference, flash=self._flash_calibration()
        )

        input_qos: QoSProfile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos: QoSProfile = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            lifespan=Duration(nanoseconds=MAX_FRAME_AGE_NS),
            durability=DurabilityPolicy.VOLATILE,
        )
        self._publisher: Publisher[BatteryState] = self.create_publisher(
            BatteryState, "visual_battery_state", output_qos
        )
        self.create_subscription(
            CompressedImage, "image/compressed", self._observe, input_qos
        )

    def _flash_calibration(self) -> FlashCalibration | None:
        # Zero defaults keep steady and flashing one-bar states unreported
        names: tuple[str, ...] = (
            "flash_min_period_s",
            "flash_max_period_s",
            "flash_min_phase_s",
        )
        bounds: list[float] = [
            self.declare_parameter(name, 0.0, ParameterDescriptor(read_only=True))
            .get_parameter_value()
            .double_value
            for name in names
        ]
        return FlashCalibration(*bounds) if any(bounds) else None

    def _observe(self, frame: CompressedImage) -> None:
        stamp_ns: int = (
            frame.header.stamp.sec * 1_000_000_000 + frame.header.stamp.nanosec
        )
        stamp_seconds: float = stamp_ns / 1_000_000_000
        if not self._fresh(stamp_ns):
            # Break the track without committing an invalid camera timestamp
            self._detector.update(None, math.nan)
            return

        pixels: np.ndarray | None = None
        if frame.data:
            try:
                pixels = cv2.imdecode(
                    np.frombuffer(frame.data, dtype=np.uint8), cv2.IMREAD_COLOR
                )
            except cv2.error:
                pass

        # Missing pixels break the streak just like an out-of-view observation
        percent: int | None = self._detector.update(pixels, stamp_seconds)
        if percent is None:
            return
        if not self._fresh(stamp_ns):
            self._detector.update(None, stamp_seconds)
            return

        self._publisher.publish(
            BatteryState(
                header=frame.header,
                present=True,
                percentage=percent / 100.0,
                voltage=math.nan,
                temperature=math.nan,
                current=math.nan,
                charge=math.nan,
                capacity=math.nan,
                design_capacity=math.nan,
            )
        )

    def _fresh(self, stamp_ns: int) -> bool:
        age_ns: int = self.get_clock().now().nanoseconds - stamp_ns
        return 0 <= age_ns <= MAX_FRAME_AGE_NS
