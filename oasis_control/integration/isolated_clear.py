################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise both participants, the conductor endpoint and recording on private DDS."""

from __future__ import annotations

import json
import os
import time
import uuid
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any
from typing import cast

import rclpy
from isolated_traction import SimulatedMotor
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.subscription import MessageInfo
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool

from oasis_control.input.park_mode import TrainParkMode
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.nodes.clear_experiment import Participant
from oasis_control.nodes.clear_recording import POST_NS
from oasis_control.nodes.clear_recording import ClearRecording
from oasis_control.nodes.traction_endpoint import TractionEndpoint
from oasis_control.nodes.traction_endpoint import load_limits
from oasis_control.ros.park_mode_parameters import load_park_mode_parameters
from oasis_control.ros.train_bag import read_bag
from oasis_control.traction.control import Operation
from oasis_control.train import session
from oasis_control.train import topics
from oasis_control.train.clear import COMMAND
from oasis_control.train.clear import REQUIRED
from oasis_control.train.clear import TARGET
from oasis_msgs.msg import AnalogButton
from oasis_msgs.msg import AnalogReading
from oasis_msgs.msg import AnalogStick
from oasis_msgs.msg import DigitalButton
from oasis_msgs.msg import PeripheralInput


def trial(path: Path, fail: bool) -> None:
    prefix: str = "/clear_sim_" + uuid.uuid4().hex
    driver_node: Node = Node("clear_driver", namespace=prefix)
    supervisor_node: Node = Node("clear_supervisor", namespace=prefix)
    approval: Path = path / "approval"
    recording: ClearRecording = ClearRecording(path, {"purpose": "simulation"})
    driver: Participant = Participant(
        driver_node, False, "disconnected", approval, recording, prefix
    )
    supervisor: Participant = Participant(
        supervisor_node, True, "disconnected", approval, prefix=prefix
    )
    executor: SingleThreadedExecutor = SingleThreadedExecutor()
    executor.add_node(driver_node)
    executor.add_node(supervisor_node)
    deadline: float = time.monotonic() + 25
    while not (driver.identity and supervisor.identity):
        executor.spin_once(timeout_sec=0.005)
        driver.step()
        supervisor.step()
        assert time.monotonic() < deadline
    node: Node = Node(
        "station",
        namespace=prefix + "/oasis/station",
        parameter_overrides=[
            Parameter("autonomy.enabled", value=True),
            Parameter("autonomy.max_voltage", value=TARGET),
            Parameter("autonomy.driver_gid", value=driver.identity),
            Parameter("autonomy.supervisor_gid", value=supervisor.identity),
        ],
    )
    executor.add_node(node)
    motor: SimulatedMotor = SimulatedMotor()
    station: StationInput = StationInput(
        node,
        cast(StationManager, motor),
        TrainParkMode(*load_park_mode_parameters(node)),
        limits=load_limits(node),
    )
    endpoint: TractionEndpoint = TractionEndpoint(
        node, station, cast(StationManager, motor)
    )
    assert station.initialize()
    station._joysticks["pad"] = "game.controller.default"
    node.create_timer(0.05, endpoint.tick)
    sources: dict[str, Any] = {
        key: node.create_publisher(get_message(topics.TOPICS[key]), prefix + key, 10)
        for key in REQUIRED
        if key != topics.STATUS
    }
    ready: float = 0
    moving: float = 0
    peak: float = 0

    def sensors() -> None:
        nonlocal ready, moving, peak
        now: float = time.monotonic()
        if endpoint.initialization.phase == "ready" and not ready:
            ready = now
        if motor.motor_duty_cycle:
            assert ready and now - ready > 0.25
            moving = moving or now
            peak = max(peak, motor.motor_duty_cycle)
        visible: bool = bool(moving and not fail and now - moving > 1.0)
        msg: PeripheralInput = PeripheralInput()
        msg.address = "pad"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.digital_buttons = [
            DigitalButton(name=k, pressed=int(k == "a" and 0.2 < now - ready < 0.4))
            for k in ("a", "b", "x", "y", "start", "back")
        ]
        msg.analog_buttons = [
            AnalogButton(name=k, magnitude=0.0) for k in ("righttrigger", "lefttrigger")
        ]
        msg.analog_sticks = [AnalogStick(name=k) for k in ("leftstick", "rightstick")]
        sources[topics.INPUT].publish(msg)
        station._on_peripheral_input(msg)
        sources[topics.CHECKERBOARD].publish(Bool(data=visible))
        endpoint.visibility(
            visible,
            cast(
                MessageInfo,
                {"publisher_gid": {"data": b"sim"}, "source_timestamp": time.time_ns()},
            ),
        )
        for key in (topics.ADC, topics.CONDUCTOR, *topics.METERS):
            if fail and moving and key == topics.METERS[1]:
                continue
            sample: Any = get_message(topics.TOPICS[key])()
            sample.header.stamp = node.get_clock().now().to_msg()
            if key == topics.ADC:
                sample.readings = [
                    AnalogReading(analog_pin=i, reference_voltage=5.0, analog_value=0.0)
                    for i in (3, 4)
                ]
            sources[key].publish(sample)

    node.create_timer(0.04, sensors)
    approval.write_text(f"clear disconnected {driver.identity} {supervisor.identity}")
    try:
        while not (
            driver.stopped
            and supervisor.stopped
            and time.monotonic_ns() - max(driver.stopped, supervisor.stopped) >= POST_NS
        ):
            executor.spin_once(timeout_sec=0.005)
            driver.step()
            supervisor.step()
            assert time.monotonic() < deadline, (
                driver.reason,
                supervisor.reason,
                endpoint.snapshot(),
            )
    finally:
        for role in (driver, supervisor):
            role.stop("simulation_timeout")
            role.finish()
        executor.shutdown()
        for participant in (node, driver_node, supervisor_node):
            participant.destroy_node()
    assert 0 < peak <= 0.046 and motor.motor_duty_cycle == 0
    assert (
        driver.zero_requested and driver.zero_measured and not station.control.permitted
    )
    assert not station.control.session
    if fail:
        assert (
            "stale" in driver.reason + supervisor.reason
            or "unpaired" in driver.reason + supervisor.reason
        )
    else:
        assert "checkerboard_clear" in (driver.reason, supervisor.reason)
        assert driver.visible
    rows: list[Any] = list(read_bag(path / "telemetry"))
    assert {COMMAND, *REQUIRED} <= {row.topic for row in rows}
    assert {
        row.message["voltage"]
        for row in rows
        if row.topic == COMMAND and row.message["operation"] == Operation.SET_VOLTAGE
    } == {TARGET}
    settings: dict[str, Any] = json.loads((path / session.MANIFEST).read_text())
    assert 4.7e9 < settings["trigger_ns"] - rows[0].received_ns < 5.2e9
    assert rows[-1].received_ns - rows[0].received_ns > 9e9
    assert (path / "shadow" / "incidents.jsonl").exists()
    print(
        f"PASS {len(rows)} native samples, peak duty {peak:.4f}, {driver.reason} / {supervisor.reason}"
    )


if __name__ == "__main__":
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["ROS_STATIC_PEERS"] = ""
    with rclpy.init(args=[], domain_id=187):
        for stale in (False, True):
            with TemporaryDirectory() as root:
                trial(Path(root), stale)
