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
from std_msgs.msg import String

from oasis_control.input.park_mode import TrainParkMode
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.nodes.clear_experiment import run
from oasis_control.nodes.traction_endpoint import TractionEndpoint
from oasis_control.nodes.traction_endpoint import load_limits
from oasis_control.ros.park_mode_parameters import load_park_mode_parameters
from oasis_control.ros.train_bag import read_bag
from oasis_control.traction.control import Operation
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.train import session
from oasis_control.train import topics
from oasis_control.train.campaign import CRUISE
from oasis_control.train.clear import COMMAND
from oasis_control.train.clear import REQUIRED
from oasis_control.train.clear import TARGET
from oasis_control.train.grant import ADMISSION_NS
from oasis_control.train.grant import Grant
from oasis_control.train.grant import issue
from oasis_control.train.reposition import FORWARD
from oasis_control.train.reposition import MOTION
from oasis_control.train.reposition import REVERSE
from oasis_msgs.msg import AnalogButton
from oasis_msgs.msg import AnalogReading
from oasis_msgs.msg import AnalogStick
from oasis_msgs.msg import DigitalButton
from oasis_msgs.msg import PeripheralInput


def client(path: Path, role: str, prefix: str, batch: int | None) -> None:
    """Give each role its own interpreter and executor, as on Station."""
    if not prefix.startswith("/clear_sim_") or os.environ["ROS_DOMAIN_ID"] != "187":
        raise RuntimeError("Expected isolated ROS graph")
    approval: Path = path / "approval"
    if batch == 5 and os.environ.get("OASIS_SIM_LOCAL"):
        deadline: float = time.monotonic() + 30
        while not (path / "epoch").exists():
            assert time.monotonic() < deadline
            time.sleep(0.02)
        approval = path / ((path / "epoch").read_text() + ".active")
    args: Namespace = Namespace(
        action=role,
        experiment="clear" if batch is None else "reposition",
        auto_trials=batch,
        campaign_start="clear" if batch == 5 else "",
        mode="disconnected",
        approval=approval,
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


def trial(path: Path, fail: bool, batch: int | None = None) -> None:
    prefix: str = "/clear_sim_" + uuid.uuid4().hex
    roles: tuple[str, str] = ("test", "supervise")
    processes: list[SpawnProcess] = [
        mp.get_context("spawn").Process(target=client, args=(path, role, prefix, batch))
        for role in roles
    ]
    for process in processes:
        process.start()
    try:
        simulate(path, fail, prefix, processes, roles, batch)
    except Exception:
        for role in roles:
            if (path / role).exists():
                print((path / role).read_text()[-1200:])
        raise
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
    batch: int | None,
) -> None:
    executor: SingleThreadedExecutor = SingleThreadedExecutor()
    # Includes interpreter startup, discovery and post-run derivation
    campaign: bool = batch == 5
    deadline: float = time.monotonic() + (175 if campaign else 90)
    local: bool = campaign and bool(os.environ.get("OASIS_SIM_LOCAL"))
    while not local and not all(event(path, r, "standby") for r in roles):
        assert all(p.is_alive() for p in processes) and time.monotonic() < deadline
        time.sleep(0.05)
    driver, supervisor = (event(path, r, "standby").get("gid", "") for r in roles)
    approval: Path = path / "approval"
    node: Node = Node(
        "station",
        namespace=prefix + "/oasis/station",
        parameter_overrides=(
            [Parameter("autonomy.grant_directory", value=str(path))]
            if local
            else [
                Parameter("autonomy.enabled", value=True),
                Parameter(
                    "autonomy.max_voltage",
                    value=(
                        3.0 if campaign else TARGET if batch is None else abs(REVERSE)
                    ),
                ),
                Parameter("autonomy.immediate_zero", value=batch is not None),
                Parameter("autonomy.batch_limit", value=batch or 0),
                Parameter("autonomy.campaign_start", value="clear" if campaign else ""),
                Parameter("autonomy.driver_gid", value=driver),
                Parameter("autonomy.supervisor_gid", value=supervisor),
            ]
        ),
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
    if local:
        assert not endpoint.control.limits.enabled
        (path / "tmp-epoch").write_text(endpoint.control.epoch)
        (path / "tmp-epoch").rename(path / "epoch")
        while not all(event(path, r, "standby") for r in roles):
            assert time.monotonic() < deadline
            time.sleep(0.05)
        driver, supervisor = (event(path, r, "standby")["gid"] for r in roles)
    assert station.initialize()
    station._joysticks["pad"] = "game.controller.default"
    node.create_timer(0.05, endpoint.tick)
    # Match passive publication after the one-shot campaign is retired
    node.create_timer(
        0.10, lambda: None if station.control.limits.enabled else endpoint.publish()
    )
    sources: dict[str, Any] = {
        key: node.create_publisher(get_message(topics.TOPICS[key]), prefix + key, 10)
        for key in REQUIRED
        if key != topics.STATUS
    }
    if batch is not None:
        sources[MOTION] = node.create_publisher(String, prefix + MOTION, 10)
    x: int = 135 if campaign else 400
    blocked: bool = campaign
    board_clear: bool = campaign
    turns: int = 0
    ready: float = 0
    moving: float = 0
    peak: float = 0

    def sensors() -> None:
        nonlocal ready, moving, peak, x, turns, blocked, board_clear
        motor.scan_ns = time.time_ns()
        now: float = time.monotonic()
        if endpoint.initialization.phase == "ready" and not ready:
            ready = now
        if motor.motor_duty_cycle:
            assert ready and now - ready > 0.25
            moving = moving or now
            peak = max(peak, abs(motor.motor_duty_cycle))
        visible: bool = bool(moving and not fail and now - moving > 1.0)
        if batch is not None:
            # Translate a synthetic side edge 5 px per 40 ms while powered
            if motor.motor_duty_cycle > 0:
                x -= 5
            if motor.motor_duty_cycle < 0:
                x += 5
                if x == 400:
                    turns += 1
            visible = x <= 250 or (
                x < 400 and (motor.reverse or motor.motor_duty_cycle == 0)
            )
            if campaign:
                # One moderate-load missed start at a known clear pose.
                # Release only after zero, then permit synthetic progress.
                motor.motor_voltage = motor.motor_duty_cycle / MOTOR_DUTY_CYCLE_PER_VOLT
                if moving and not motor.motor_duty_cycle:
                    blocked = False
                if blocked:
                    x = 135
                if x <= 135:
                    board_clear = True
                if x >= 300 and board_clear:
                    board_clear = False
                    turns += 1
                visible = board_clear
            sample_ns: int = time.time_ns()
            sources[MOTION].publish(
                String(
                    data=json.dumps(
                        {
                            "stamp_ns": sample_ns,
                            "x": x,
                            "mm": x * 0.4 - 120,
                            "recording": True,
                            "fingerprint": sample_ns,
                        }
                    )
                )
            )
        msg: PeripheralInput = PeripheralInput()
        msg.address = "pad"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.digital_buttons = [
            DigitalButton(
                name=k, pressed=int(not batch and k == "a" and 0.2 < now - ready < 0.4)
            )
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
            if campaign and key in topics.METERS:
                sample.current = 0.28 if key == topics.METERS[0] else 0.11
                sample.header.stamp.sec, sample.header.stamp.nanosec = divmod(
                    motor.scan_ns, 10**9
                )
            if key == topics.ADC:
                sample.readings = [
                    AnalogReading(analog_pin=i, reference_voltage=5.0, analog_value=0.0)
                    for i in (3, 4)
                ]
            sources[key].publish(sample)

    node.create_timer(0.04, sensors)
    try:
        # Discovery alone does not fill five seconds of camera/telemetry
        # prehistory when parameter discovery is quick
        discover: float = time.monotonic() + 7
        while time.monotonic() < discover:
            executor.spin_once(timeout_sec=0.005)
        if local:
            (camera,) = node.get_publishers_info_by_topic(prefix + MOTION)
            now_ns: int = time.monotonic_ns()
            grant: Grant = Grant(
                station.control.epoch,
                now_ns + ADMISSION_NS,
                "disconnected",
                driver,
                supervisor,
                bytes(camera.endpoint_gid).hex(),
                "clear",
            )
            issue(path, grant, now_ns)
        elif batch is None:
            approval.write_text(f"clear disconnected {driver} {supervisor}")
        else:
            (camera,) = node.get_publishers_info_by_topic(prefix + MOTION)
            suffix: str = " clear" if campaign else ""
            approval.write_text(
                f"reposition disconnected {driver} {supervisor} {batch} {bytes(camera.endpoint_gid).hex()}{suffix}"
            )
        while any(p.is_alive() for p in processes):
            executor.spin_once(timeout_sec=0.005)
            assert time.monotonic() < deadline, endpoint.snapshot()
        assert all(p.exitcode == 0 for p in processes)
        if local:
            assert not station.control.limits.enabled and not station.control.permitted
            assert endpoint.initialization.consumed
            assert station.control.epoch != grant.epoch
            # A separate, unclaimed grant on the same endpoint must retire
            # without motion or any change to the first session's recording
            now_ns = time.monotonic_ns()
            second: Grant = Grant(
                station.control.epoch,
                now_ns + 500_000_000,
                "disconnected",
                "a" * 32,
                "b" * 32,
                "c" * 32,
                "covered",
            )
            issue(path, second, now_ns)
            endpoint.tick()
            assert station.control.limits == second.limits
            assert not endpoint.initialization.consumed
            while time.monotonic_ns() <= second.expires:
                executor.spin_once(timeout_sec=0.005)
                assert not motor.motor_duty_cycle
            endpoint.tick()
            assert not station.control.limits.enabled
            assert station.control.epoch != second.epoch
    finally:
        executor.shutdown()
        node.destroy_node()
    assert motor.motor_duty_cycle == 0
    print("Outcome", batch, peak, [event(path, r, "stop") for r in roles], flush=True)
    # Compare hardware duty fraction to the larger signed profile magnitude
    cap: float = (
        3.0 if campaign else TARGET if batch is None else max(FORWARD, abs(REVERSE))
    )
    assert 0 < peak <= cap * MOTOR_DUTY_CYCLE_PER_VOLT
    assert not station.control.permitted and not station.control.session
    outcomes: list[dict[str, Any]] = [event(path, r, "finished") for r in roles]
    assert all(
        o["zero_requested"] and o["measured_near_zero"] for o in outcomes
    ), outcomes
    reasons: list[str] = [o["reason"] for o in outcomes]
    if fail:
        assert any("stale" in r or "unpaired" in r for r in reasons), reasons
    elif campaign:
        assert reasons == ["repositioned"] * 2 and turns == 6, reasons
        assert not station.control.limits.enabled and (
            local or endpoint.initialization.consumed
        )
        for role in roles:
            phases: list[str] = [
                json.loads(line)["phase"]
                for line in (path / role).read_text().splitlines()
                if line.startswith("{") and json.loads(line).get("event") == "sequence"
            ]
            assert (
                phases.count("start_failed") == phases.count("retry_rest_verified") == 1
            )
            assert phases.count("recovered") == 1
            assert phases.count("trial_complete") == (5 if role == "test" else 4)
    elif batch is not None:
        assert reasons == ["repositioned"] * 2 and turns == max(1, batch), reasons
        assert not any(o["board_visible"] for o in outcomes)
    else:
        assert "checkerboard_clear" in reasons and all(
            o["board_visible"] for o in outcomes
        ), reasons
    (path,) = list((path / "sessions").iterdir())
    rows: list[Any] = list(read_bag(path / "telemetry"))
    assert {COMMAND, *REQUIRED} <= {row.topic for row in rows}
    voltages: set[float] = {
        row.message["voltage"]
        for row in rows
        if row.topic == COMMAND and row.message["operation"] == Operation.SET_VOLTAGE
    }
    if campaign:
        assert voltages == {FORWARD, 0.0, REVERSE, -3.0, -CRUISE}, voltages
    else:
        assert voltages == ({TARGET} if batch is None else {FORWARD, 0.0, REVERSE})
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
        if os.environ.get("OASIS_SIM_CAMPAIGN") == "1":
            with TemporaryDirectory() as root:
                trial(Path(root), False, 5)
            raise SystemExit(0)
        for stale in (False, True):
            with TemporaryDirectory() as root:
                trial(Path(root), stale)
        for count in (0, 2):
            with TemporaryDirectory() as root:
                trial(Path(root), False, count)
