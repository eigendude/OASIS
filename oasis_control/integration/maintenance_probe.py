################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Read-only Station checks for isolated MCU maintenance."""

import sys
import time
from pathlib import Path
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from oasis_msgs.msg import ConductorState
from oasis_msgs.msg import DigitalWriteCommand
from oasis_msgs.msg import PWMWriteCommand
from oasis_msgs.msg import TractionStatus


PWM: str = "/oasis/conductor/pwm_write_cmd"
DIR: str = "/oasis/conductor/digital_write_cmd"
STATUS: str = "/oasis/station/traction_status"
STATE: str = "/oasis/station/conductor_state"
# Require two seconds of uninterrupted feedback at the existing freshness limit
GAP_NS: int = 250_000_000
WINDOW_NS: int = 2_000_000_000


def require(valid: bool, message: str) -> None:
    if not valid:
        raise RuntimeError(message)


def observe(node: Node, mode: str, path: Path) -> None:
    """Listen before shutdown or across service restoration. Never publish."""
    require(mode in ("startup", "before", "latched"), "Invalid maintenance check")
    startup: bool = mode == "startup"
    first: dict[str, int] = {}
    last: dict[str, int] = {}
    since: int = 0
    latched: bool | None = None
    end: float = time.monotonic() + (120 if startup else 20)
    topics: dict[str, Any] = {
        PWM: PWMWriteCommand,
        DIR: DigitalWriteCommand,
        STATUS: TractionStatus,
        STATE: ConductorState,
    }

    def callback(topic: str) -> Any:
        def receive(msg: Any, info: Any) -> None:
            nonlocal since, latched
            stamp: int = info["source_timestamp"]
            now: int = time.time_ns()
            if topic == PWM:
                if msg.digital_pin != 5:
                    return
                require(msg.duty_cycle == 0, "Nonzero PWM")
            elif topic == DIR:
                if msg.digital_pin != 4:
                    return
                require(not msg.digital_value, "Unexpected reverse")
            elif topic == STATUS:
                require(
                    not msg.session
                    and not msg.permitted
                    and not msg.driver_fault
                    and not msg.duty_cycle
                    and not msg.ramped_voltage
                    and not msg.requested_voltage
                    and not msg.limited_voltage,
                    "Station busy or faulted",
                )
                if mode == "latched":
                    require(msg.estop, "Expected isolated E-stop")
                if startup or mode == "latched":
                    require(not msg.enabled, "Unexpected autonomous grant")
                if latched is True:
                    require(msg.estop, "Latch cleared")
                latched = bool(msg.estop)
                if not msg.feedback_fresh or not abs(msg.measured_voltage) <= 0.1:
                    since = 0
                    return
            else:
                require(
                    not msg.duty_cycle
                    and not msg.motor_ff1_count
                    and not msg.motor_ff2_count,
                    "Conductor fault or duty",
                )
                if not abs(msg.motor_voltage) <= 0.1:
                    since = 0
                    return
            if topic not in first:
                print(topic, stamp, flush=True)
                first[topic] = stamp
            if topic in (STATUS, STATE):
                if not 0 <= now - stamp < GAP_NS or stamp <= last.get(topic, 0):
                    since = 0
                    return
                if stamp - last.get(topic, 0) >= GAP_NS:
                    since = 0
                last[topic] = stamp

        return receive

    for name, kind in topics.items():
        node.create_subscription(kind, name, callback(name), qos_profile_sensor_data)
    if startup:
        (path / "listening").touch(exist_ok=False)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        now: int = time.time_ns()
        if not all(0 <= now - last.get(name, 0) < GAP_NS for name in (STATUS, STATE)):
            since = 0
            continue
        if not since:
            since = now
        if now - since < WINDOW_NS:
            continue
        if startup:
            require(
                PWM in first and DIR in first and first[PWM] < first[DIR],
                "Missing zero before forward",
            )
            if (path / "latched").exists():
                require(latched is True, "E-stop was not preserved")
        elif latched:
            (path / "latched").touch()
        for topic in topics:
            writers: list[Any] = node.get_publishers_info_by_topic(topic)
            require(
                len(writers) == 1
                and writers[0].node_name == "conductor_manager_telemetrix_station",
                f"Unexpected writers on {topic}",
            )
        require(
            not node.get_publishers_info_by_topic("/oasis/station/traction_command"),
            "Live experiment writer",
        )
        print(f"PASS {mode} zero, fresh feedback, one conductor, estop={latched}")
        return
    raise RuntimeError("No continuous fresh zero window")


if __name__ == "__main__":
    rclpy.init(args=[])
    listener: Node = rclpy.create_node(
        "maintenance_observer", enable_rosout=False, start_parameter_services=False
    )
    try:
        observe(listener, sys.argv[1], Path(sys.argv[2]))
    finally:
        listener.destroy_node()
        rclpy.try_shutdown()
