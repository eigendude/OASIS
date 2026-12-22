################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Run the deployed conductor mapping with stub ROS publishers only."""

from __future__ import annotations

import time
from pathlib import Path
from test.test_kid_mode import JOYSTICK_ADDRESS
from test.test_kid_mode import MOTOR_DUTY_CYCLE_PER_VOLT
from test.test_kid_mode import NORMAL_DUTY
from test.test_kid_mode import _button
from test.test_kid_mode import _input_message
from test.test_kid_mode import _stick
from test.test_kid_mode import _trigger

import pytest
from std_msgs.msg import Bool

from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_msgs.msg import PeripheralInfo
from oasis_msgs.msg import PeripheralScan


@pytest.mark.parametrize("env", ["OASIS_MOTOR01_DIR", "OASIS_STATION_DIR"])
@pytest.mark.parametrize(
    "cancel", ["y", "back", "start", "b", "disconnect", "writer", "timeout", "release"]
)
def test_deployed_modes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, env: str, cancel: str
) -> None:
    for key in ("OASIS_STATION_DIR", "OASIS_MOTOR01_DIR"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv(env, str(tmp_path))
    now: int = 100_000_000_000
    monkeypatch.setattr(time, "time_ns", lambda: now)
    monkeypatch.setattr(time, "monotonic", lambda: now / 1e9)
    sole: bool = True
    monkeypatch.setattr(StationManager, "single_writer", property(lambda self: sole))
    node: ConductorManagerNode = ConductorManagerNode()
    station: StationInput = node._station_input
    motor: StationManager = node._station_manager
    assert station.initialize()
    source: PeripheralInfo = PeripheralInfo()
    source.address = JOYSTICK_ADDRESS
    source.name = "DualSense Wireless Controller"
    source.type = 1

    def scan(present: bool = True) -> None:
        msg: PeripheralScan = PeripheralScan()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.peripherals = [source] if present else []
        station._on_peripheral_scan(msg)

    def pad(
        key: str = "", trigger: float = 0, left: float = 0, right: float = 0
    ) -> None:
        nonlocal now
        now += 50_000_000
        msg = _input_message(
            [_button("b", key == "b")] + ([_button(key)] if key and key != "b" else []),
            [_trigger("lefttrigger", 0), _trigger("righttrigger", trigger)],
            [_stick("leftstick", left), _stick("rightstick", right)],
        )
        msg.name = source.name
        msg.controller_profile = "game.controller.default"
        station._on_peripheral_input(msg)

    scan()
    pad()
    pad("y")
    assert station.hold_speed and motor.motor_duty_cycle == pytest.approx(NORMAL_DUTY)
    pad("y")
    assert station.hold_speed
    pad()
    pad("y")
    assert not station.hold_speed and not motor.motor_duty_cycle
    pad("back")
    node._publish_state()
    assert node._kid_mode_pub.messages[-1].data and station.kid_mode
    pad(left=1, right=-0.5)
    assert motor.motor_duty_cycle == pytest.approx(0.5 * NORMAL_DUTY)
    pad(right=-1)
    assert motor.motor_duty_cycle == pytest.approx(-NORMAL_DUTY)
    pad("back")
    assert not station.kid_mode and not motor.motor_duty_cycle
    pad()
    pad("start")
    assert node._park_mode.active and station.reverse
    board: Bool = Bool()
    node._on_checkerboard_status(board)
    for _ in range(4):
        pad()
    assert motor.motor_duty_cycle == pytest.approx(-3.905 * MOTOR_DUTY_CYCLE_PER_VOLT)
    for _ in range(58):
        pad()
    assert motor.motor_duty_cycle == pytest.approx(-6.59 * MOTOR_DUTY_CYCLE_PER_VOLT)
    board.data = True
    node._on_checkerboard_status(board)
    assert node._park_mode.active
    board.data = False
    node._on_checkerboard_status(board)
    assert not node._park_mode.active and not motor.motor_duty_cycle
    pad("a", 1)
    assert motor.motor_duty_cycle == pytest.approx(NORMAL_DUTY)
    pad("x", 1)
    assert motor.motor_duty_cycle == pytest.approx(
        MAX_MOTOR_VOLTAGE * MOTOR_DUTY_CYCLE_PER_VOLT
    )
    now += 300_000_000
    station.check_command_timeout()
    assert not motor.motor_duty_cycle and not station.manual_owner
    scan()
    for _ in range(8):
        pad()
    station.acquire()
    station.dispatch(0.04, now / 1e9 + 0.1)
    if cancel == "disconnect":
        scan(False)
        now += 1
        scan()
    elif cancel in ("writer", "timeout"):
        if cancel == "writer":
            sole = False
        else:
            now += 300_000_000
        with pytest.raises(RuntimeError):
            station.dispatch(0.04, now / 1e9 + 0.1)
        sole = True
    elif cancel == "release":
        station.release()
    else:
        pad(cancel)
        pad(cancel)
    assert not station.leased and not motor.motor_duty_cycle
    assert (
        not station.hold_speed and not station.kid_mode and not node._park_mode.active
    )
    if cancel == "b":
        assert station.estop and (tmp_path / "estop").exists()
        assert ConductorManagerNode()._station_input.estop
        pad()
        pad("b")
    pad("start")
    assert not node._park_mode.active
    pad()
    pad("start")
    assert node._park_mode.active
