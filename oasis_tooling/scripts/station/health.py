################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Fresh measurements and actual endpoints for Station service transitions."""

import math
import sys
import time
from collections import Counter
from typing import Any

import rclpy
from ffmpeg_image_transport_msgs.msg import FFMPEGPacket
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from std_msgs.msg import Float32

from oasis_drivers.hardware.station_meter import BANKS
from oasis_drivers.hardware.station_meter import verified_scan
from oasis_msgs.msg import AnalogReadings
from oasis_msgs.msg import ConductorState
from oasis_msgs.msg import PeripheralInput
from oasis_msgs.msg import PowerMeterV3
from oasis_msgs.msg import PWMWriteCommand


def check(mode: str) -> None:
    rclpy.init(args=[])
    node: Node = Node(
        "station_maintenance", enable_rosout=False, start_parameter_services=False
    )
    since: dict[str, int] = {}
    counts: Counter[str] = Counter()
    last: dict[str, int] = {}
    meter: dict[tuple[int, int], set[str]] = {}
    epoch: int | None = None
    stop: bool | None = None
    start: int = time.time_ns()
    camera: str = "station/image_raw/h264"
    checkpoint: int = 0

    def watch(name: str, kind: type) -> None:
        def receive(msg: Any, info: Any) -> None:
            nonlocal stop, epoch
            stamp: int = info["source_timestamp"]
            if hasattr(msg, "header"):
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp < start or stamp <= last.get(name, 0):
                return
            ok: bool = True
            if kind is AnalogReadings:
                taps: dict[int, float] = {
                    r.analog_pin: r.analog_value for r in msg.readings
                }
                # Pin modes are replayed one by one. Never infer rail
                # voltage from a partial scan or combine different scans
                if 3 not in taps or 4 not in taps:
                    counts[name] = 0
                    last.pop(name, None)
                    return
                ok = abs(taps[3] - taps[4]) < 0.004
            elif kind is ConductorState:
                ok = msg.duty_cycle == 0 and not (
                    msg.motor_ff1_count or msg.motor_ff2_count
                )
            elif kind is Float32:
                ok = abs(msg.data) <= 0.05
            elif kind is PWMWriteCommand:
                if msg.digital_pin != 5:
                    return
                ok = msg.duty_cycle == 0
            elif kind is Bool:
                if stop is not None and stop != msg.data:
                    raise RuntimeError("operator stop changed")
                stop = msg.data
            elif kind is PowerMeterV3:
                board: int = int(name.endswith("power_meter_1/v3"))
                if (
                    msg.contract != 3
                    or msg.header.frame_id != f"power_meter_{board}"
                    or (msg.mux_channel, msg.range_amperes, *msg.bank) != BANKS[board]
                    or msg.epoch_ns <= 0
                    or epoch not in (None, msg.epoch_ns)
                    or msg.sequence <= 0
                    or msg.verified_scan != verified_scan(msg.sequence)
                ):
                    raise RuntimeError(f"{name} incompatible or revoked meter epoch")
                epoch = msg.epoch_ns
                ok = (
                    msg.status == 0
                    and not msg.fault_word & 2
                    and not msg.voltage_current_word & 0x80000000
                    and msg.filter_length == 3
                    and 1 <= msg.filter_count <= 3
                    and msg.words_present
                    and msg.filtered
                    and not msg.overcurrent
                    and math.isfinite(msg.current)
                )
                if ok:
                    pair: set[str] = meter.setdefault((stamp, msg.sequence), set())
                    pair.add(name)
                    if len(pair) == 2:
                        last["paired"] = stamp
            elif kind is PeripheralInput:
                if any(b.pressed for b in msg.digital_buttons) or any(
                    abs(b.magnitude) > 0.001 for b in msg.analog_buttons
                ):
                    raise RuntimeError("manual command during maintenance")
                return
            elif kind is FFMPEGPacket:
                ok = bool(len(msg.data))
            if not ok:
                if kind is PowerMeterV3:
                    counts[name] = 0
                    return
                raise RuntimeError(f"unsafe reading on {name}")
            if kind is not FFMPEGPacket and (
                name not in last or stamp - last[name] >= 250_000_000
            ):
                since[name] = stamp
            last[name] = stamp
            counts[name] += 1

        node.create_subscription(
            kind, "/oasis/" + name, receive, qos_profile_sensor_data
        )

    topics: dict[str, type] = {}
    if mode in ("all", "bridge"):
        topics["conductor/analog_readings"] = AnalogReadings
    if mode == "all":
        topics.update(
            {
                "station/conductor_state": ConductorState,
                "station/estop": Bool,
                "station/traction_voltage": Float32,
                "conductor/pwm_write_cmd": PWMWriteCommand,
            }
        )
        watch("megapegasus/input", PeripheralInput)
    if mode in ("all", "camera"):
        topics[camera] = FFMPEGPacket
    if mode in ("all", "telemetry"):
        for n in range(2):
            topics[f"station/power/power_meter_{n}/v3"] = PowerMeterV3
    if not topics:
        raise ValueError(mode)
    for name, kind in topics.items():
        watch(name, kind)
    try:
        until: float = time.monotonic() + 35
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
            now: int = time.time_ns()
            if any(
                counts[k] < 8 or (k != camera and not 0 <= now - last[k] < 250000000)
                for k in topics
            ):
                continue
            if (
                mode in ("all", "telemetry")
                and not 0 <= now - last.get("paired", 0) < 250000000
            ):
                continue
            if (
                mode in ("all", "bridge")
                and now - since["conductor/analog_readings"] < 3_000_000_000
            ):
                continue
            if camera in topics:
                # Require a new exposure after the other checks passed.
                # Old queued images cannot complete the maintenance probe
                checkpoint = checkpoint or now
                if not checkpoint < last[camera] <= now:
                    continue
            if mode in ("all", "bridge"):
                for k in ("pwm", "digital"):
                    path: str = "/oasis/conductor/" + k + "_write_cmd"
                    writers: list[str] = [
                        x.node_name for x in node.get_publishers_info_by_topic(path)
                    ]
                    readers: list[str] = [
                        x.node_name
                        for x in node.get_subscriptions_info_by_topic(path)
                        if x.node_name != node.get_name()
                    ]
                    if writers != (
                        ["conductor_manager_telemetrix_station"]
                        if mode == "all"
                        else []
                    ) or readers != ["conductor_bridge_station"]:
                        break
                else:
                    print("sole endpoints", writers, readers)
                    print("estop", stop)
                    return
                continue
            return
        raise RuntimeError(f"{mode} missing fresh data or ownership")
    finally:
        print(
            "samples",
            dict(counts),
            "age_ms",
            {k: round((time.time_ns() - v) / 1e6, 1) for k, v in last.items()},
        )
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    check(sys.argv[1])
