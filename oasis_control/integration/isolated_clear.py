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
import multiprocessing as mp
import os
import time
import uuid
from argparse import Namespace
from contextlib import redirect_stdout
from multiprocessing.context import SpawnProcess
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
from oasis_control.nodes.clear_experiment import run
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


def client(path: Path, role: str, prefix: str) -> None:
    """Give each role its own interpreter and executor, as on Station."""
    if not prefix.startswith("/clear_sim_") or os.environ["ROS_DOMAIN_ID"] != "187":
        raise RuntimeError("Expected isolated ROS graph")
    args: Namespace = Namespace(
        action=role,
        mode="disconnected",
        approval=path / "approval",
        data_dir=path,
        motor="simulated",
        wagon="fixture",
    )
    with (path / role).open("w", buffering=1) as log, redirect_stdout(log):
        try:
            run(args, prefix=prefix)
        except RuntimeError as exc:
            # The missing-meter case must exit with an unverified result
            if not str(exc).startswith("Clearance unverified"):
                raise


def event(path: Path, role: str, kind: str) -> dict[str, Any]:
    file: Path = path / role
    if file.exists():
        for line in file.read_text().splitlines(keepends=True):
            if line.endswith("\n") and line.startswith("{"):
                data: dict[str, Any] = json.loads(line)
                if data["event"] == kind:
                    return data
    return {}


def trial(path: Path, fail: bool) -> None:
    prefix: str = "/clear_sim_" + uuid.uuid4().hex
    roles: tuple[str, str] = ("test", "supervise")
    processes: list[SpawnProcess] = [
        mp.get_context("spawn").Process(target=client, args=(path, role, prefix))
        for role in roles
    ]
    for process in processes:
        process.start()
    try:
        simulate(path, fail, prefix, processes, roles)
    finally:
        for process in processes:
            if process.is_alive():
                process.terminate()
            process.join(timeout=5)
            if process.is_alive():
                process.kill()
                process.join()


def simulate(
    path: Path,
    fail: bool,
    prefix: str,
    processes: list[SpawnProcess],
    roles: tuple[str, str],
) -> None:
    executor: SingleThreadedExecutor = SingleThreadedExecutor()
    # Includes interpreter startup, discovery and post-run derivation
    deadline: float = time.monotonic() + 90
    while not all(event(path, r, "standby") for r in roles):
        assert all(p.is_alive() for p in processes) and time.monotonic() < deadline
        time.sleep(0.05)
    driver, supervisor = (event(path, r, "standby")["gid"] for r in roles)
    approval: Path = path / "approval"
    node: Node = Node(
        "station",
        namespace=prefix + "/oasis/station",
        parameter_overrides=[
            Parameter("autonomy.enabled", value=True),
            Parameter("autonomy.max_voltage", value=TARGET),
            Parameter("autonomy.driver_gid", value=driver),
            Parameter("autonomy.supervisor_gid", value=supervisor),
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
        motor.scan_ns = time.time_ns()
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
    try:
        discover: float = time.monotonic() + 2
        while time.monotonic() < discover:
            executor.spin_once(timeout_sec=0.005)
        approval.write_text(f"clear disconnected {driver} {supervisor}")
        while any(p.is_alive() for p in processes):
            executor.spin_once(timeout_sec=0.005)
            assert time.monotonic() < deadline, endpoint.snapshot()
        assert all(p.exitcode == 0 for p in processes)
    finally:
        executor.shutdown()
        node.destroy_node()
    assert 0 < peak <= 0.046 and motor.motor_duty_cycle == 0
    assert not station.control.permitted and not station.control.session
    outcomes: list[dict[str, Any]] = [event(path, r, "finished") for r in roles]
    assert all(
        o["zero_requested"] and o["measured_near_zero"] for o in outcomes
    ), outcomes
    reasons: list[str] = [o["reason"] for o in outcomes]
    if fail:
        assert any("stale" in r or "unpaired" in r for r in reasons), reasons
    else:
        assert "checkerboard_clear" in reasons and all(
            o["board_visible"] for o in outcomes
        ), reasons
    (path,) = list((path / "sessions").iterdir())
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
    print(f"PASS {len(rows)} native samples, peak duty {peak:.4f}, {reasons}")


if __name__ == "__main__":
    os.environ["ROS_DOMAIN_ID"] = "187"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["ROS_STATIC_PEERS"] = ""
    with rclpy.init(args=[], domain_id=187):
        for stale in (False, True):
            with TemporaryDirectory() as root:
                trial(Path(root), stale)
