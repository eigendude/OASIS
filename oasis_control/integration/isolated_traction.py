################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Run directly with generated messages. No StationManager or pin publishers."""

from __future__ import annotations

import os
import time
import uuid
from collections.abc import Callable
from typing import cast

import rclpy
from rclpy.client import Client
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.subscription import MessageInfo
from rclpy.task import Future
from std_srvs.srv import Trigger

from oasis_control.input.park_mode import TrainParkMode
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.nodes.traction_endpoint import TractionEndpoint
from oasis_control.nodes.traction_endpoint import load_limits
from oasis_control.ros.park_mode_parameters import load_park_mode_parameters
from oasis_control.ros.traction_client import TractionClient
from oasis_control.traction.control import Operation as Op
from oasis_msgs.msg import AnalogButton
from oasis_msgs.msg import AnalogStick
from oasis_msgs.msg import DigitalButton
from oasis_msgs.msg import PeripheralInput
from oasis_msgs.msg import TractionStatus


class SimulatedMotor:
    """Disconnected writer with independently injectable supervision faults."""

    def __init__(self) -> None:
        self.motor_duty_cycle: float = 0.0
        self.motor_voltage: float = 0.0
        self.motor_fault: bool = False
        self.motor_fault_count: int = 0
        self.scan_ns: int = time.time_ns()
        self.offset_ns: int = 0
        self.reverse: bool = False

    @property
    def motor_feedback_ns(self) -> int:
        return self.scan_ns + self.offset_ns

    def set_motor_direction(self, reverse: bool) -> None:
        assert self.motor_duty_cycle == 0
        self.reverse = reverse

    def set_motor_pwm(self, target_magnitude: float, reverse: bool) -> None:
        assert self.reverse == reverse
        self.motor_duty_cycle = -target_magnitude if reverse else target_magnitude


def run() -> None:
    namespace: str = "/sim_" + uuid.uuid4().hex
    executor: SingleThreadedExecutor = SingleThreadedExecutor()
    statuses: list[TractionStatus] = []
    driver_node: Node = Node("driver", namespace=namespace)
    supervisor_node: Node = Node("supervisor", namespace=namespace)
    driver: TractionClient = TractionClient(
        driver_node, lambda s: statuses.append(s), namespace
    )
    supervisor: TractionClient = TractionClient(
        supervisor_node, lambda s: None, namespace
    )
    executor.add_node(driver_node)
    executor.add_node(supervisor_node)

    def wait(predicate: Callable[[], bool]) -> None:
        deadline: float = time.monotonic() + 3.0
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"Expected simulated Station response, last status {statuses[-1:]}"
                )
            executor.spin_once(timeout_sec=0.01)

    def writers() -> dict[str, str]:
        return {
            p.node_name: bytes(p.endpoint_gid).hex()
            for p in driver_node.get_publishers_info_by_topic(
                namespace + "/traction_command"
            )
        }

    wait(lambda: len(writers()) == 2)
    ids: dict[str, str] = writers()
    node: Node = Node(
        "station",
        namespace=namespace,
        parameter_overrides=[
            Parameter("autonomy.enabled", value=True),
            Parameter("autonomy.driver_gid", value=ids["driver"]),
            Parameter("autonomy.supervisor_gid", value=ids["supervisor"]),
            Parameter("autonomy.acceleration", value=10.0),
        ],
    )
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
    executor.add_node(node)
    node.create_timer(
        0.05, endpoint.tick, clock=Clock(clock_type=ClockType.STEADY_TIME)
    )
    wait(
        lambda: driver.publisher.get_subscription_count() == 1
        and supervisor.publisher.get_subscription_count() == 1
        and bool(statuses)
    )

    def send(
        client: TractionClient, op: Op, token: str, voltage: float = 0.0
    ) -> TractionStatus:
        gid: str = ids["driver" if client is driver else "supervisor"]
        seq: int = client.send(op, token, voltage)
        wait(lambda: statuses[-1].writer_gid == gid and statuses[-1].sequence == seq)
        return statuses[-1]

    assert send(supervisor, Op.PERMIT, statuses[-1].epoch).reason == "not_ready"
    assert station.initialize()

    station._joysticks["pad"] = "game.controller.default"

    def pad(pressed: bool = False, throttle: float = 0.0) -> None:
        report: PeripheralInput = PeripheralInput()
        report.header.stamp = node.get_clock().now().to_msg()
        report.address = "pad"
        report.digital_buttons = [
            DigitalButton(name=name, pressed=int(name == "a" and pressed))
            for name in ("a", "b", "x", "y", "start", "back")
        ]
        report.analog_buttons = [
            AnalogButton(name="righttrigger", magnitude=throttle),
            AnalogButton(name="lefttrigger", magnitude=0.0),
        ]
        report.analog_sticks = [
            AnalogStick(name=name) for name in ("leftstick", "rightstick")
        ]
        station._on_peripheral_input(report)

    def sensors() -> None:
        motor.scan_ns = time.time_ns()
        pad()
        endpoint.visibility(
            False,
            cast(
                MessageInfo,
                {"publisher_gid": {"data": b"sim"}, "source_timestamp": time.time_ns()},
            ),
        )

    node.create_timer(0.035, sensors, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def drive() -> str:
        sensors()
        wait(lambda: not station.awaiting_neutral)
        epoch: str = station.control.epoch
        permit: TractionStatus = send(supervisor, Op.PERMIT, epoch)
        assert permit.permitted, permit.reason
        pending: TractionStatus = send(driver, Op.ACQUIRE, epoch)
        session: str = pending.session
        assert session and pending.phase == "positioning" and pending.owner == "none"
        pad()
        pad(True, 0.25)
        assert motor.motor_duty_cycle > 0 and station.control.owner == "manual"
        pad()
        assert motor.motor_duty_cycle == 0
        until: float = time.monotonic() + 5.0
        while statuses[-1].phase != "ready":
            assert time.monotonic() < until, statuses[-1]
            assert send(supervisor, Op.PERMIT, epoch).accepted
            assert send(driver, Op.HEARTBEAT, session).accepted
            end: float = time.monotonic() + 0.06
            wait(lambda: time.monotonic() >= end)
        assert statuses[-1].owner == "reserved"
        pad(True)
        assert endpoint.initialization.phase == "pressed"
        pad()
        assert endpoint.initialization.phase == "confirmed"
        assert motor.motor_duty_cycle == 0
        assert send(supervisor, Op.PERMIT, epoch).accepted
        assert send(driver, Op.HEARTBEAT, session).accepted
        assert send(driver, Op.SET_VOLTAGE, session, 5.0).limited_voltage == 3.0
        wait(lambda: statuses[-1].duty_cycle > 0)
        assert statuses[-1].phase == "running"
        assert statuses[-1].measured_voltage == 0 and statuses[-1].feedback_fresh
        return session

    session: str = drive()
    assert send(driver, Op.CANCEL, session).stop_reason == "cancel"
    assert motor.motor_duty_cycle == 0
    assert not send(driver, Op.SET_VOLTAGE, session, 1.0).accepted
    drive()
    motor.motor_fault = True
    wait(lambda: statuses[-1].stop_reason == "driver_fault")
    motor.motor_fault = False
    drive()
    motor.offset_ns = -300_000_000
    wait(lambda: statuses[-1].stop_reason == "feedback_stale")
    motor.scan_ns = time.time_ns()
    motor.offset_ns = 100_000_000
    assert not endpoint.snapshot().feedback_fresh
    motor.offset_ns = 0
    drive()
    wait(lambda: statuses[-1].stop_reason == "supervision_timeout")
    assert motor.motor_duty_cycle == 0
    drive()
    client: Client[Trigger.Request, Trigger.Response] = driver_node.create_client(
        Trigger, namespace + "/engage_estop"
    )
    assert client.wait_for_service(timeout_sec=1.0)
    for _ in range(2):
        future: Future[Trigger.Response] = client.call_async(Trigger.Request())
        wait(future.done)
        assert future.result().success and station.estop
        assert not station.control.session and motor.motor_duty_cycle == 0
    assert send(supervisor, Op.PERMIT, station.control.epoch).reason == "estop"
    executor.shutdown()
    for participant in (driver_node, supervisor_node, node):
        participant.destroy_node()
    print(
        "PASS isolated DDS, manual positioning, A confirmation, ramps, cancel, replay, fault, stale feedback, expiry and latched E-stop"
    )


if __name__ == "__main__":
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["ROS_STATIC_PEERS"] = ""
    with rclpy.init(args=[], domain_id=187):
        run()
