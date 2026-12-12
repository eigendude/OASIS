################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Opt-in, single-motor station measurement node."""

import csv
import json
import math
import os
import statistics
import time
from pathlib import Path
from typing import Optional
from typing import TextIO

import rclpy
import rclpy.client
import rclpy.node
import rclpy.publisher
import rclpy.qos
import rclpy.subscription
import rclpy.task
import rclpy.timer
from std_msgs.msg import Bool as BoolMsg
from std_msgs.msg import Float32 as Float32Msg
from std_msgs.msg import String as StringMsg
from std_srvs.srv import SetBool as SetBoolSvc

from oasis_control.input.motor_voltage import NOMINAL_MOTOR_VOLTAGE
from oasis_control.lego_models.motor_study import Passage
from oasis_control.lego_models.motor_study import PassageDetector
from oasis_msgs.msg import ConductorState as ConductorStateMsg
from oasis_msgs.msg import PowerMeter as PowerMeterMsg


class MotorStudyNode(rclpy.node.Node):
    """Record one setpoint for one motor; never drive without an explicit arm."""

    def __init__(self) -> None:
        super().__init__("motor_study")
        self._motor_id: str = str(self.declare_parameter("motor_id", "").value)
        self._drive: bool = bool(self.declare_parameter("drive", False).value)
        self._voltage: float = float(
            self.declare_parameter("target_voltage", 3.0).value
        )
        self._passes: int = int(self.declare_parameter("passes", 5).value)
        self._studs: float = float(
            self.declare_parameter("boxcar_studs", 20.0).value
        )
        self._gate_m: float = float(
            self.declare_parameter("effective_gate_length_m", 0.0).value
        )
        self._loop_m: float = float(
            self.declare_parameter("loop_length_m", 0.0).value
        )
        self._timeout: float = float(
            self.declare_parameter("pass_timeout_s", 30.0).value
        )
        self._run_limit: float = float(
            self.declare_parameter("run_timeout_s", 120.0).value
        )
        self._camera_timeout: float = float(
            self.declare_parameter("camera_timeout_s", 1.0).value
        )
        self._require_meters: bool = bool(
            self.declare_parameter("require_power_meters", True).value
        )
        self._current_limit: float = float(
            self.declare_parameter("max_current_a", 0.0).value
        )
        frames: int = int(self.declare_parameter("confirm_frames", 2).value)
        output: str = str(self.declare_parameter("output_csv", "").value)
        if (
            not self._motor_id.strip()
            or not 0 < self._passes <= 100
            or not 1 <= frames <= 10
            or not all(
                math.isfinite(value)
                for value in (
                    self._voltage,
                    self._studs,
                    self._gate_m,
                    self._loop_m,
                    self._timeout,
                    self._run_limit,
                    self._camera_timeout,
                    self._current_limit,
                )
            )
            or not 0 < abs(self._voltage) <= NOMINAL_MOTOR_VOLTAGE
            or self._studs <= 0
            or min(self._gate_m, self._loop_m, self._current_limit) < 0
            or (self._current_limit > 0.0 and not self._require_meters)
            or not 0 < self._timeout <= self._run_limit <= 600
            or not 0 < self._camera_timeout <= 5
        ):
            raise ValueError("Invalid motor study parameters (motor_id is required)")

        self._detector: PassageDetector = PassageDetector(frames)
        self._started: float = time.monotonic()
        self._run_started: Optional[float] = None
        self._last_pass: float = self._started
        self._last_camera: float = 0.0
        self._last_camera_stamp: float = 0.0
        self._last_state: float = 0.0
        self._last_estop: float = 0.0
        self._estop: bool = True
        self._station_active: bool = False
        self._last_active: float = 0.0
        self._arm_future: Optional[rclpy.task.Future] = None
        self._armed: bool = False
        self._armed_at: float = 0.0
        self._seen_active: bool = False
        self._faults: Optional[tuple[int, int]] = None
        self._duty: float = 0.0
        self._samples: list[tuple[float, float, float, float]] = []
        self._meter_samples: list[list[tuple[float, float]]] = [[], []]
        self._meter_received: list[float] = [0.0, 0.0]
        self._meter_current: list[float] = [0.0, 0.0]
        self._count: int = 0
        self.done: bool = False
        self.success: bool = False

        # All commands use the station's normal voltage conversion and watchdog
        self._command_pub: rclpy.publisher.Publisher[Float32Msg] = (
            self.create_publisher(Float32Msg, "motor_study_command", 1)
        )
        self._result_pub: rclpy.publisher.Publisher[StringMsg] = (
            self.create_publisher(StringMsg, "motor_study_result", 10)
        )
        self._arm_client: rclpy.client.Client[
            SetBoolSvc.Request, SetBoolSvc.Response
        ] = self.create_client(SetBoolSvc, "arm_motor_study")
        sensor_qos: rclpy.qos.QoSProfile = (
            rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value
        )
        self.create_subscription(
            BoolMsg, "checkerboard_status", self._on_camera, sensor_qos
        )
        self.create_subscription(
            ConductorStateMsg, "conductor_state", self._on_state, 10
        )
        self.create_subscription(BoolMsg, "estop", self._on_estop, 10)
        self.create_subscription(
            BoolMsg, "motor_study_active", self._on_active, 10
        )
        self.create_subscription(
            PowerMeterMsg, "power/power_meter_0", self._on_meter_0, sensor_qos
        )
        self.create_subscription(
            PowerMeterMsg, "power/power_meter_1", self._on_meter_1, sensor_qos
        )

        path: Path = Path(
            output or f"motor-study-{time.time_ns()}-{os.getpid()}.csv"
        ).expanduser()
        # Never silently overwrite an earlier motor's measurements
        self._file: TextIO = path.open("x", encoding="utf-8", newline="")
        self._writer: Optional[csv.DictWriter] = None
        self._timer: rclpy.timer.Timer = self.create_timer(0.05, self._tick)
        self.get_logger().info(f"Motor {self._motor_id}; results: {path}")

    @staticmethod
    def _fresh_stamp(
        info: rclpy.subscription.MessageInfo, max_age: float
    ) -> Optional[float]:
        # Bool has no frame header. DDS publication time is not exposure time
        stamp: int = info["source_timestamp"]
        age: float = (time.time_ns() - stamp) * 1e-9
        if stamp <= 0 or not -max_age < age < max_age:
            return None
        return stamp * 1e-9

    def _on_camera(
        self, msg: BoolMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        stamp: Optional[float] = self._fresh_stamp(info, self._camera_timeout)
        if stamp is None or stamp <= self._last_camera_stamp or self.done:
            return
        if (
            self._last_camera_stamp
            and stamp - self._last_camera_stamp > self._camera_timeout
        ):
            if self._run_started is not None or self._armed:
                self._finish("checkerboard publication gap")
                return
            self._detector.reset()
        self._last_camera_stamp = stamp
        self._last_camera = time.monotonic()
        passage: Optional[Passage] = self._detector.update(msg.data, stamp)
        if passage is not None and self._run_started is not None:
            self._last_pass = time.monotonic()
            self._record(passage)
            if self._count >= self._passes:
                self._finish("requested passages completed", success=True)

    def _on_state(
        self, msg: ConductorStateMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        stamp: Optional[float] = self._fresh_stamp(info, 0.5)
        if stamp is None or self.done:
            return
        if not all(
            math.isfinite(value)
            for value in (msg.supply_voltage, msg.motor_voltage, msg.duty_cycle)
        ):
            self._finish("invalid conductor telemetry")
            return
        self._last_state = time.monotonic()
        self._duty = float(msg.duty_cycle)
        faults: tuple[int, int] = (msg.motor_ff1_count, msg.motor_ff2_count)
        if (
            (self._armed or self._run_started is not None)
            and self._faults is not None
            and faults != self._faults
        ):
            self._finish("motor driver fault counter changed")
            return
        self._faults = faults
        if self._run_started is not None:
            self._samples.append(
                (stamp, msg.motor_voltage, msg.supply_voltage, msg.duty_cycle)
            )

    def _on_estop(
        self, msg: BoolMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        if self._fresh_stamp(info, 0.5) is None or self.done:
            return
        self._last_estop = time.monotonic()
        self._estop = msg.data
        if msg.data and (self._armed or self._run_started is not None):
            self._finish("emergency stop engaged")

    def _on_active(
        self, msg: BoolMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        if self._fresh_stamp(info, 0.5) is None or self.done:
            return
        self._station_active = msg.data
        self._last_active = time.monotonic()
        if self._armed and msg.data:
            self._seen_active = True
        if self._armed and self._seen_active and not msg.data:
            self._finish("conductor revoked study ownership")

    def _on_meter_0(
        self, msg: PowerMeterMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        self._on_meter(0, msg, info)

    def _on_meter_1(
        self, msg: PowerMeterMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        self._on_meter(1, msg, info)

    def _on_meter(
        self, index: int, msg: PowerMeterMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        stamp: Optional[float] = self._fresh_stamp(info, 0.5)
        if stamp is None or self.done:
            return
        if msg.overcurrent and (self._armed or self._run_started is not None):
            self._finish("power meter overcurrent")
            return
        if (
            msg.status != PowerMeterMsg.STATUS_OK
            or not math.isfinite(msg.current)
            or msg.current < 0.0
            or msg.overcurrent
        ):
            self._meter_received[index] = 0.0
            return
        self._meter_received[index] = time.monotonic()
        self._meter_current[index] = msg.current
        if self._run_started is not None:
            self._meter_samples[index].append((stamp, msg.current))

    def _ready(self, now: float) -> bool:
        return (
            now - self._last_camera <= self._camera_timeout
            and now - self._last_state <= 0.5
            and now - self._last_estop <= 0.5
            and not self._estop
            and (
                not self._require_meters
                or all(now - received <= 0.5 for received in self._meter_received)
            )
        )

    def _begin(self, now: float) -> None:
        self._run_started = now
        self._last_pass = now
        # Establish a new lap baseline instead of using pre-run passages
        self._detector.start_run()
        self.get_logger().info("Study recording started")

    def _tick(self) -> None:
        if self.done:
            return
        now: float = time.monotonic()
        if self._run_started is not None:
            if (
                now - self._run_started >= self._run_limit
                or now - self._last_pass >= self._timeout
            ):
                self._finish("run or passage timeout")
                return
            if not self._ready(now):
                self._finish("stale or invalid station telemetry")
                return
        elif now - self._started >= 15.0:
            self._finish("startup timeout")
            return

        if (
            self._current_limit > 0.0
            and (self._armed or self._run_started is not None)
            and all(now - received <= 0.5 for received in self._meter_received)
            and sum(self._meter_current) > self._current_limit
        ):
            self._finish("configured current limit exceeded")
            return

        if not self._drive:
            if self._run_started is None and self._ready(now) and self._detector.clear:
                self._begin(now)
            return

        if not self._armed:
            if self._arm_future is None:
                if (
                    self._ready(now)
                    and self._detector.clear
                    and abs(self._duty) < 0.001
                    and self._arm_client.service_is_ready()
                    and self._command_pub.get_subscription_count() > 0
                ):
                    self._arm_future = self._arm_client.call_async(
                        SetBoolSvc.Request(data=True)
                    )
                return
            if not self._arm_future.done():
                return
            try:
                response: Optional[SetBoolSvc.Response] = self._arm_future.result()
            except Exception as error:
                self._finish(f"arm service failed: {error}")
                return
            if response is None or not response.success:
                self._finish("conductor refused study ownership")
                return
            self._armed = True
            self._armed_at = now
            self._seen_active = False

        if not self._ready(now):
            self._finish("stale or invalid station telemetry")
            return

        if self._run_started is None:
            if not self._detector.clear:
                self._finish("checkerboard interrupted before drive")
                return
            if now - self._armed_at > 1.0:
                self._finish("conductor arm acknowledgement timed out")
                return
            if self._station_active and self._last_active >= self._armed_at:
                self._seen_active = True
                self._begin(now)
            else:
                self._command_pub.publish(Float32Msg(data=0.0))
                return

        if not self._station_active or now - self._last_active > 0.5:
            self._finish("conductor ownership lost")
            return
        self._command_pub.publish(
            Float32Msg(data=self._voltage / NOMINAL_MOTOR_VOLTAGE)
        )

    def _record(self, passage: Passage) -> None:
        self._count += 1
        samples: list[tuple[float, float, float, float]] = [
            sample
            for sample in self._samples
            if passage.entry <= sample[0] <= passage.exit
        ]
        currents: list[list[float]] = [
            [
                current
                for stamp, current in meter
                if passage.entry <= stamp <= passage.exit
            ]
            for meter in self._meter_samples
        ]
        current: Optional[float] = (
            sum(statistics.mean(meter) for meter in currents)
            if all(currents)
            else None
        )
        voltage: Optional[float] = (
            statistics.mean(sample[1] for sample in samples) if samples else None
        )
        row: dict[str, str | int | float | None] = {
            "motor_id": self._motor_id,
            "pass": self._count,
            "mode": "drive" if self._drive else "observe",
            "target_voltage_v": self._voltage if self._drive else None,
            "boxcar_studs": self._studs,
            "entry_dds_seconds": passage.entry,
            "exit_dds_seconds": passage.exit,
            "occlusion_s": passage.occlusion_seconds,
            "lap_s": passage.lap_seconds,
            "effective_gate_m": self._gate_m or None,
            "loop_m": self._loop_m or None,
            "gate_speed_m_s": passage.gate_speed(self._gate_m),
            "lap_speed_m_s": passage.lap_speed(self._loop_m),
            "motor_voltage_v": voltage,
            "supply_voltage_v": (
                statistics.mean(sample[2] for sample in samples) if samples else None
            ),
            "duty_cycle": (
                statistics.mean(sample[3] for sample in samples) if samples else None
            ),
            "meter_current_sum_a": current,
            "estimated_traction_power_w": (
                abs(voltage) * current
                if voltage is not None and current is not None
                else None
            ),
            "conductor_samples": len(samples),
            "meter_0_samples": len(currents[0]),
            "meter_1_samples": len(currents[1]),
        }
        if self._writer is None:
            self._writer = csv.DictWriter(self._file, fieldnames=list(row))
            self._writer.writeheader()
        self._writer.writerow(row)
        self._file.flush()
        result: StringMsg = StringMsg()
        result.data = json.dumps(row, allow_nan=False)
        self._result_pub.publish(result)
        self.get_logger().info(
            f"Pass {self._count}: occlusion={passage.occlusion_seconds:.3f}s"
        )

    def _finish(self, reason: str, success: bool = False) -> None:
        if self.done:
            return
        self.done = True
        self.success = success
        if self._armed:
            self._command_pub.publish(Float32Msg(data=0.0))
        self.get_logger().info(f"Motor study finished: {reason}")

    def stop(self) -> Optional[rclpy.task.Future]:
        """Release ownership on exit; the conductor also has a watchdog."""
        try:
            if self._armed and rclpy.ok():
                self._command_pub.publish(Float32Msg(data=0.0))
                return self._arm_client.call_async(SetBoolSvc.Request(data=False))
            return None
        finally:
            self._file.close()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[MotorStudyNode] = None
    try:
        node = MotorStudyNode()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                future: Optional[rclpy.task.Future] = node.stop()
                if future is not None and rclpy.ok():
                    rclpy.spin_until_future_complete(node, future, timeout_sec=0.5)
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node is None or not node.success:
        raise SystemExit(1)
