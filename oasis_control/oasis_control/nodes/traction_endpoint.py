################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Supervised traction endpoints on the existing Station executor."""

from __future__ import annotations

import json
import time
from dataclasses import asdict
from typing import Any

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.subscription import MessageInfo
from std_msgs.msg import String
from std_srvs.srv import Trigger

from oasis_control.input.motor_voltage import NOMINAL_MOTOR_VOLTAGE
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.traction.control import TIMEOUT_NS
from oasis_control.traction.control import Command
from oasis_control.traction.control import Control
from oasis_control.traction.control import Limits
from oasis_control.traction.control import Observation
from oasis_control.train.initialization import CAMPAIGN_STANDBY_NS
from oasis_control.train.initialization import SETTLE_SECONDS
from oasis_control.train.initialization import Initialization
from oasis_control.train.placement import PROMPTS
from oasis_control.train.placement import Placement
from oasis_msgs.msg import TractionCommand
from oasis_msgs.msg import TractionStatus


def load_limits(node: Node) -> Limits:
    """Read once at startup. Misconfiguration leaves manual control available."""

    def param(name: str, default: bool | float | str) -> Any:
        return node.declare_parameter(
            "autonomy." + name, default, ParameterDescriptor(read_only=True)
        ).value

    defaults: Limits = Limits()
    try:
        return Limits(
            enabled=param("enabled", False),
            driver=param("driver_gid", ""),
            supervisor=param("supervisor_gid", ""),
            max_voltage=param("max_voltage", defaults.max_voltage),
            acceleration=param("acceleration", defaults.acceleration),
            deceleration=param("deceleration", defaults.deceleration),
            immediate_zero=param("immediate_zero", False),
        )
    except ValueError as error:
        node.get_logger().error(f"Autonomous traction disabled. {error}")
        return defaults


def decode(msg: TractionCommand, info: MessageInfo) -> Command:
    """Use publisher identity and write time from the transport only."""
    gid: Any = info.get("publisher_gid")
    writer: str = ""
    if gid and gid.get("implementation_identifier") == "rmw_fastrtps_cpp":
        data: bytes = bytes(gid.get("data") or b"")
        if len(data) == 16 and any(data):
            writer = data.hex()
    stamp: int = 0
    if 0 <= msg.header.stamp.nanosec < 10**9:
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    return Command(
        msg.operation,
        msg.token,
        msg.sequence,
        msg.voltage,
        stamp,
        int(info.get("source_timestamp") or 0),
        writer,
    )


class TractionEndpoint:
    """Use the conductor's default mutually exclusive callback group."""

    def __init__(
        self, node: Node, station: StationInput, motor: StationManager
    ) -> None:
        self.node: Node = node
        self.station: StationInput = station
        self.motor: StationManager = motor
        self.control: Control = station.control
        if self.control.limits.enabled:
            # On Station, rclpy's first caller lookup blocked for over 250 ms.
            # Initialize logging before accepting any time-limited requests.
            node.get_logger().info(
                "Initializing supervised traction, awaiting authorization"
            )
        self.placement: Placement = Placement()
        period: float = node.declare_parameter(
            "autonomy.settle_seconds",
            SETTLE_SECONDS,
            ParameterDescriptor(read_only=True),
        ).value
        batch: int = node.declare_parameter(
            "autonomy.batch_limit", 0, ParameterDescriptor(read_only=True)
        ).value
        if batch and (
            not 1 <= batch <= 5
            or not self.control.limits.immediate_zero
            or self.control.limits.max_voltage > 3.0
            or self.control.limits.acceleration > 1.0
            or period < SETTLE_SECONDS
        ):
            raise ValueError("Invalid preapproved session limits")
        self.entry: str = node.declare_parameter(
            "autonomy.campaign_start", "", ParameterDescriptor(read_only=True)
        ).value
        if self.entry and (
            self.entry not in ("clear", "covered")
            or batch != 5
            or not self.control.limits.enabled
            or self.control.limits.max_voltage != 3.0
        ):
            raise ValueError("Invalid campaign starting policy")
        self._standby_until: int = time.monotonic_ns() + CAMPAIGN_STANDBY_NS
        self.initialization: Initialization = Initialization(
            period, preapproved=bool(batch)
        )
        self.control.gate = self.initialization
        motor.feedback_listener = self.initialization.feedback
        self.events: Publisher[String] = node.create_publisher(
            String, "traction_event", 20
        )
        self._prompt: str = ""
        self.publisher: Publisher[TractionStatus] = node.create_publisher(
            TractionStatus, "traction_status", 10
        )
        node.create_subscription(TractionCommand, "traction_command", self._receive, 10)
        node.create_service(Trigger, "engage_estop", self._engage)

    def visibility(self, visible: bool, info: MessageInfo) -> None:
        if not self.control.session:
            return
        gid: Any = info.get("publisher_gid")
        writer: bytes = bytes(gid["data"]) if gid else b""
        source: int = int(info.get("source_timestamp") or 0)
        if source > self.initialization.opened_wall:
            self.placement.observe(
                visible, source, writer, time.monotonic_ns(), time.time_ns()
            )

    def _fresh(self, wall_ns: int) -> bool:
        stamp: int = self.motor.motor_feedback_ns
        return stamp > 0 and 0 <= wall_ns - stamp < TIMEOUT_NS

    def _placement(self, now: int) -> int:
        # Clear entry authorizes only the initial recovery. Once output
        # starts, stable placement again requires an obscured board.
        return self.placement.evidence(
            now, visible=self.entry == "clear" and not self.initialization.running
        )

    def _sample(self) -> Observation:
        now: int = time.monotonic_ns()
        wall: int = time.time_ns()
        inhibit: str = self.station.inhibit
        unavailable: str = ""
        if inhibit in ("manual_mode", "neutral_required"):
            unavailable, inhibit = inhibit, ""
        if not inhibit:
            if self.node.get_parameter("use_sim_time").value:
                inhibit = "simulated_clock"
            elif self.motor.motor_fault:
                inhibit = "driver_fault"
            elif not self._fresh(wall):
                unavailable = "feedback_stale"
            elif self.control.session and not self.placement.fresh(now):
                unavailable = "placement_stream_timeout"
        self.initialization.evidence(self._placement(now), self.motor.motor_voltage)
        return Observation(
            now,
            wall,
            inhibit,
            self.motor.motor_fault_count,
            unavailable,
            self.placement.faults,
            self.placement.last_fault,
        )

    def _expire_standby(self, now: int) -> bool:
        # An unused campaign can lose both standby writers before ACQUIRE.
        # Drop the read-only policy's runtime privileges even in that case.
        if (
            self.entry
            and self.control.limits.enabled
            and not self.control.session
            and now >= self._standby_until
        ):
            self.control.revoke("standby_timeout")
            self.control.limits = Limits()
            return True
        return False

    def _receive(self, msg: TractionCommand, info: MessageInfo) -> None:
        self._expire_standby(time.monotonic_ns())
        cmd: Command = decode(msg, info)
        if (
            self.control.receive(cmd, self._sample())
            and cmd.operation == TractionCommand.ACQUIRE
        ):
            self.placement.reset()
        self.publish()

    def _engage(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.station.engage_estop("engage_estop service")
        self.publish()
        response.success = self.station.estop
        response.message = "Station E-stop latched"
        return response

    def tick(self) -> None:
        """Check expiry before any output refresh, even with ROS time paused."""
        expired: bool = self._expire_standby(time.monotonic_ns())
        self.control.tick(self._sample())
        if expired or self.control.limits.enabled:
            self.publish()

    def publish(self) -> None:
        try:
            while self.initialization.events:
                event: String = String()
                event.data = json.dumps(asdict(self.initialization.events.pop(0)))
                self.events.publish(event)
                self.node.get_logger().info(event.data)
            status: TractionStatus = self.snapshot()
            self.publisher.publish(status)
            if self._prompt != status.prompt:
                self._prompt = status.prompt
                if status.prompt:
                    self.node.get_logger().info(status.prompt)
        except Exception as error:
            self.node.get_logger().warning(
                f"Traction status failed: {error}", throttle_duration_sec=5.0
            )

        finally:
            if (
                self.entry
                and self.initialization.consumed
                and self.control.limits.enabled
            ):
                # The serialized conductor already revoked the lease and stopped.
                # Discard both identities and reject any later requests without
                # restarting the process or touching manual control or the latch.
                self.control.limits = Limits()

    def snapshot(self) -> TractionStatus:
        control: Control = self.control
        msg: TractionStatus = TractionStatus()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.enabled = control.limits.enabled
        msg.owner = control.owner
        msg.owner_id = (
            control.limits.driver if control.exclusive else control.manual.owner
        )
        msg.phase = self.initialization.phase
        msg.prompt = PROMPTS.get(msg.phase, "")
        if self.entry == "clear" and msg.phase == "positioning":
            msg.prompt = "Checking the clear starting pose. Keep controls neutral."
        if self.initialization.preapproved and msg.phase == "ready":
            msg.prompt = "LEGO AI is READY for one approved session. Keep controls neutral. B stops."
        if control.session:
            msg.operator_address = self.initialization.operator
            msg.placement_stable = bool(self._placement(time.monotonic_ns()))
        msg.mode = self.station.mode
        msg.estop = self.station.estop
        msg.awaiting_neutral = self.station.awaiting_neutral
        msg.permitted = control.permitted
        msg.epoch = control.epoch
        msg.session = control.session
        cmd: Command | None = control.command
        if cmd is not None:
            msg.writer_gid = cmd.writer
            msg.operation = cmd.operation
            msg.sequence = cmd.sequence
            msg.command_stamp_ns = cmd.stamp_ns
        msg.accepted = control.accepted
        msg.reason = control.reason
        msg.manual_reason = control.manual.reason
        msg.stop_reason = control.stop_reason
        msg.requested_voltage = control.output.request * NOMINAL_MOTOR_VOLTAGE
        msg.limited_voltage = control.output.limited
        msg.ramped_voltage = control.output.voltage
        msg.duty_cycle = self.motor.motor_duty_cycle
        msg.measured_voltage = self.motor.motor_voltage
        msg.feedback_fresh = self._fresh(time.time_ns())
        msg.driver_fault = self.motor.motor_fault
        return msg
