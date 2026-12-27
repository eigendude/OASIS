################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Tests for kid-mode train control."""

from __future__ import annotations

import time
from pathlib import Path
from typing import cast

import pytest
import rclpy.node

from oasis_control.input.park_mode import ParkModeLaunchProfile
from oasis_control.input.park_mode import TrainParkMode
from oasis_control.input.station_input import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.input.station_input import NOMINAL_MOTOR_VOLTAGE
from oasis_control.input.station_input import StationInput
from oasis_control.lego_models.station_manager import StationManager
from oasis_msgs.msg import AnalogButton as AnalogButtonMsg
from oasis_msgs.msg import AnalogStick as AnalogStickMsg
from oasis_msgs.msg import BoundingBox as BoundingBoxMsg
from oasis_msgs.msg import CameraScene as CameraSceneMsg
from oasis_msgs.msg import DigitalButton as DigitalButtonMsg
from oasis_msgs.msg import PeripheralInput as PeripheralInputMsg


JOYSTICK_ADDRESS: str = "controller"
NORMAL_DUTY: float = NOMINAL_MOTOR_VOLTAGE * MOTOR_DUTY_CYCLE_PER_VOLT


class _StationManager:
    def __init__(self) -> None:
        self.direction: bool = False
        self.pwm: float = 0.0
        self.events: list[tuple[str, float | bool]] = []

    def set_motor_direction(self, reverse: bool) -> None:
        self.direction = reverse
        self.events.append(("direction", reverse))

    def set_motor_pwm(self, pwm: float, reverse: bool, *, renew: bool = False) -> None:
        self.pwm = pwm
        self.events.append(("pwm", pwm))


def _make_station_input(
    *, initialize: bool = True, stop: Path | None = None
) -> tuple[StationInput, TrainParkMode, _StationManager]:
    node: rclpy.node.Node = rclpy.node.Node("kid_mode_test")
    park_mode: TrainParkMode = TrainParkMode(
        True,
        ParkModeLaunchProfile(0.55, 0.2, 0.56, 0.2, 0.2, 0.9, 2.5),
    )
    station_manager: _StationManager = _StationManager()
    station_input: StationInput = StationInput(
        node,
        cast(StationManager, station_manager),
        park_mode,
        stop_file=stop,
    )
    station_input._joysticks[JOYSTICK_ADDRESS] = "game.controller.default"
    if initialize:
        assert station_input.initialize()
    station_input._on_peripheral_input(_input_message())
    return station_input, park_mode, station_manager


def _button(name: str, pressed: bool = True) -> DigitalButtonMsg:
    button: DigitalButtonMsg = DigitalButtonMsg()
    button.name = name
    button.pressed = pressed
    return button


def _trigger(name: str, magnitude: float) -> AnalogButtonMsg:
    trigger: AnalogButtonMsg = AnalogButtonMsg()
    trigger.name = name
    trigger.magnitude = magnitude
    return trigger


def _stick(name: str, y: float) -> AnalogStickMsg:
    stick: AnalogStickMsg = AnalogStickMsg()
    stick.name = name
    stick.y = y
    return stick


def _input_message(
    buttons: list[DigitalButtonMsg] | None = None,
    triggers: list[AnalogButtonMsg] | None = None,
    sticks: list[AnalogStickMsg] | None = None,
) -> PeripheralInputMsg:
    message: PeripheralInputMsg = PeripheralInputMsg()
    message.address = JOYSTICK_ADDRESS
    message.digital_buttons = buttons if buttons is not None else []
    message.analog_buttons = triggers if triggers is not None else []
    message.analog_sticks = sticks if sticks is not None else []
    return message


def _toggle_kid_mode(station_input: StationInput) -> None:
    station_input._on_peripheral_input(_input_message([_button("back")]))


def test_select_toggles_only_on_rising_edges_and_stops() -> None:
    station_input, _, station_manager = _make_station_input()
    station_input._apply_train_command(1.0, boost_enabled=False)

    _toggle_kid_mode(station_input)
    assert station_input.kid_mode
    assert station_manager.pwm == 0.0

    _toggle_kid_mode(station_input)
    assert station_input.kid_mode

    station_input._on_peripheral_input(_input_message([_button("back", False)]))
    station_input._on_peripheral_input(
        _input_message(
            [_button("back")],
            sticks=[_stick("leftstick", -1.0)],
        )
    )
    assert not station_input.kid_mode
    assert station_manager.pwm == 0.0


@pytest.mark.parametrize(
    ("stick_name", "stick_y", "expected_command"),
    [
        ("leftstick", -1.0, -1.0),
        ("rightstick", -1.0, -1.0),
        ("leftstick", 1.0, 1.0),
        ("rightstick", 1.0, 1.0),
        ("leftstick", -0.37, -0.37),
        ("rightstick", 0.42, 0.42),
        ("leftstick", -2.0, -1.0),
        ("rightstick", 2.0, 1.0),
    ],
)
def test_each_stick_controls_clamped_normal_range(
    stick_name: str,
    stick_y: float,
    expected_command: float,
) -> None:
    station_input, _, station_manager = _make_station_input()
    _toggle_kid_mode(station_input)
    station_input._on_peripheral_input(
        _input_message(sticks=[_stick(stick_name, stick_y)])
    )

    assert station_manager.pwm == pytest.approx(abs(expected_command) * NORMAL_DUTY)
    assert station_manager.direction == (expected_command < 0.0)


@pytest.mark.parametrize(
    ("left_y", "right_y", "expected_command"),
    [
        (-0.6, 0.6, 0.0),
        (-0.9, 0.4, -0.5),
        (-0.2, 0.8, 0.6),
    ],
)
def test_stick_intents_cancel_by_their_difference(
    left_y: float,
    right_y: float,
    expected_command: float,
) -> None:
    station_input, _, station_manager = _make_station_input()
    _toggle_kid_mode(station_input)
    station_input._on_peripheral_input(
        _input_message(
            sticks=[
                _stick("leftstick", left_y),
                _stick("rightstick", right_y),
            ]
        )
    )

    assert station_manager.pwm == pytest.approx(abs(expected_command) * NORMAL_DUTY)
    assert station_manager.direction == (expected_command < 0.0)


def test_drive_buttons_and_triggers_have_no_effect_in_kid_mode() -> None:
    station_input, park_mode, station_manager = _make_station_input()
    _toggle_kid_mode(station_input)

    station_input._on_peripheral_input(
        _input_message(
            [
                _button("a"),
                _button("x"),
                _button("y"),
                _button("start"),
            ],
            [
                _trigger("lefttrigger", 1.0),
                _trigger("righttrigger", 1.0),
            ],
        )
    )

    assert station_manager.pwm == 0.0
    assert not station_input.hold_speed
    assert not park_mode.active
    assert station_input._last_x_button is False


def test_entering_kid_mode_cancels_park_and_cruise() -> None:
    station_input, park_mode, station_manager = _make_station_input()
    assert park_mode.activate(0.0)
    station_input._hold_speed = True

    _toggle_kid_mode(station_input)

    assert not park_mode.active
    assert not station_input.hold_speed
    assert station_manager.pwm == 0.0


def test_camera_scene_cannot_enable_person_cruise() -> None:
    station_input, _, station_manager = _make_station_input()
    _toggle_kid_mode(station_input)
    camera_scene: CameraSceneMsg = CameraSceneMsg()
    bounding_box: BoundingBoxMsg = BoundingBoxMsg()
    bounding_box.x_center = 0.9
    camera_scene.bounding_boxes = [bounding_box]

    station_input.update_camera_scene(camera_scene, 1.0, time.time_ns())
    station_input.update_autonomous_train_control()

    assert not station_input.hold_speed
    assert not station_input._person_cruise.active
    assert station_manager.pwm == 0.0


def test_timeout_stops_motor_and_requires_neutral(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(
        "oasis_control.input.station_input.time.monotonic", lambda: now[0]
    )
    station, _, motor = _make_station_input()
    drive = _input_message([_button("a")], [_trigger("righttrigger", 1.0)])
    station._on_peripheral_input(drive)
    assert motor.pwm > 0
    now[0] += 0.3
    station.update_autonomous_train_control()
    assert motor.pwm == 0
    station._on_peripheral_input(drive)
    assert motor.pwm == 0
    station._on_peripheral_input(_input_message())
    station._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 1.0)])
    )
    assert motor.pwm > 0


def test_old_drive_frame_cannot_start_motor():
    station, _, motor = _make_station_input()
    drive = _input_message([_button("a")], [_trigger("righttrigger", 1.0)])
    drive.header.stamp.sec -= 2
    station._on_peripheral_input(drive)
    assert motor.pwm == 0


def test_camera_timeout_requires_clear_scene(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(
        "oasis_control.input.station_input.time.monotonic", lambda: now[0]
    )
    station, _, motor = _make_station_input()
    clear = CameraSceneMsg()
    clear.header.stamp.sec = 1
    occupied = CameraSceneMsg()
    occupied.header.stamp.sec = 2
    box = BoundingBoxMsg()
    box.x_center = 0.9
    occupied.bounding_boxes = [box]
    station.update_camera_scene(clear, now[0], time.time_ns())
    station.update_camera_scene(occupied, now[0], time.time_ns())
    assert motor.pwm > 0
    now[0] += 0.3
    station.update_autonomous_train_control()
    assert motor.pwm == 0
    occupied.header.stamp.sec = 3
    station.update_camera_scene(occupied, now[0], time.time_ns())
    assert motor.pwm == 0


def test_initialization_keeps_controller_and_camera_traction_disarmed() -> None:
    station, _, motor = _make_station_input(initialize=False)
    drive: PeripheralInputMsg = _input_message(
        [_button("a")], [_trigger("righttrigger", 1.0)]
    )
    clear: CameraSceneMsg = CameraSceneMsg()
    occupied: CameraSceneMsg = CameraSceneMsg()
    box: BoundingBoxMsg = BoundingBoxMsg()
    box.x_center = 0.9
    occupied.bounding_boxes = [box]

    station._on_peripheral_input(drive)
    station.update_camera_scene(clear, 1.0, time.time_ns())
    station.update_camera_scene(occupied, 1.1, time.time_ns())
    station.update_autonomous_train_control()
    assert motor.events == []

    assert station.initialize()
    assert motor.events == [("pwm", 0.0), ("direction", False)]
    station._on_peripheral_input(drive)
    station.update_camera_scene(occupied, 1.2, time.time_ns())
    assert motor.pwm == 0.0
    station._on_peripheral_input(_input_message())
    station._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 1.0)])
    )
    assert motor.pwm > 0.0


def test_watchdog_never_renews_manual_cruise_from_cached_input(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    now: list[float] = [100.0]
    monkeypatch.setattr(
        "oasis_control.input.station_input.time.monotonic", lambda: now[0]
    )
    station, _, motor = _make_station_input()
    station._on_peripheral_input(_input_message([_button("y")]))
    assert motor.pwm > 0.0
    motor.events.clear()
    now[0] += 0.1
    station.check_command_timeout()
    assert motor.events == []
    station._on_peripheral_input(_input_message())
    assert motor.events == [("pwm", motor.pwm)]
    motor.events.clear()
    now[0] += 0.3
    station.check_command_timeout()
    assert motor.pwm == 0.0


def test_camera_cruise_renews_only_from_new_scenes() -> None:
    station, _, motor = _make_station_input()
    clear: CameraSceneMsg = CameraSceneMsg()
    clear.header.stamp.sec = 1
    occupied: CameraSceneMsg = CameraSceneMsg()
    occupied.header.stamp.sec = 2
    box: BoundingBoxMsg = BoundingBoxMsg()
    box.x_center = 0.9
    occupied.bounding_boxes = [box]
    station.update_camera_scene(clear, 1.0, time.time_ns())
    station.update_camera_scene(occupied, 1.1, time.time_ns())
    assert motor.pwm > 0.0
    motor.events.clear()
    station._on_peripheral_input(_input_message())
    assert motor.events == []
    station.update_camera_scene(occupied, 1.2, time.time_ns())
    assert motor.events == []
    next_frame: CameraSceneMsg = CameraSceneMsg()
    next_frame.header.stamp.sec = 3
    next_frame.bounding_boxes = [box]
    station.update_camera_scene(next_frame, 1.3, time.time_ns() - 500_000_000)
    assert motor.events == []
    station.update_camera_scene(next_frame, 1.4, time.time_ns())
    assert motor.events == [("pwm", motor.pwm)]


def test_supervisor_can_stop_kid_driver_and_driver_must_neutralize() -> None:
    station, _, motor = _make_station_input()
    station._joysticks["supervisor"] = "game.controller.default"

    def supervisor(down: bool) -> PeripheralInputMsg:
        report: PeripheralInputMsg = _input_message([_button("b", down)])
        report.address = "supervisor"
        return report

    station._on_peripheral_input(supervisor(False))
    _toggle_kid_mode(station)
    station._on_peripheral_input(_input_message(sticks=[_stick("leftstick", 1.0)]))
    assert motor.pwm > 0.0
    stop: PeripheralInputMsg = supervisor(True)
    station._on_peripheral_input(stop)
    assert station.estop and station.kid_mode and motor.pwm == 0.0
    station._on_peripheral_input(_input_message(sticks=[_stick("leftstick", 1.0)]))
    station._on_peripheral_input(supervisor(True))
    assert station.estop and motor.pwm == 0.0
    station._on_peripheral_input(supervisor(False))
    station._on_peripheral_input(stop)
    assert station.estop
    station._on_peripheral_input(_input_message([_button("b")]))
    station._on_peripheral_input(supervisor(False))
    # The driver had a deflected stick after the trip. Neither that
    # report nor a neutral from another pad can authorize a clear.
    assert station.estop
    station._on_peripheral_input(_input_message([_button("b", False)]))
    station._on_peripheral_input(_input_message([_button("b")]))
    assert not station.estop
    station._on_peripheral_input(supervisor(False))
    station._on_peripheral_input(_input_message(sticks=[_stick("leftstick", 1.0)]))
    assert motor.pwm == 0.0
    station._on_peripheral_input(_input_message())
    station._on_peripheral_input(_input_message(sticks=[_stick("leftstick", 1.0)]))
    assert station.kid_mode and motor.pwm > 0.0


def test_overlapping_stops_preserve_latch_and_hold_speed() -> None:
    station, _, motor = _make_station_input()
    station._on_peripheral_input(_input_message([_button("y")]))
    station._on_peripheral_input(_input_message([_button("b")]))
    station._joysticks["other"] = "game.controller.default"
    other: PeripheralInputMsg = _input_message([_button("b")])
    other.address = "other"
    station._on_peripheral_input(other)
    station._on_peripheral_input(_input_message())
    station.update_autonomous_train_control()
    assert station.estop and station.hold_speed and motor.pwm == 0.0
    station._on_peripheral_input(_input_message([_button("b")]))
    assert station.estop


def test_replacement_preserves_stop_through_replacement(tmp_path: Path) -> None:
    marker: Path = tmp_path / "estop"
    first, _, _ = _make_station_input(stop=marker)
    first._on_peripheral_input(_input_message([_button("b")]))
    assert marker.exists()
    replacement, _, writer = _make_station_input(stop=marker)
    replacement._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 0.1)])
    )
    assert replacement.estop and writer.pwm == 0
    with pytest.raises(RuntimeError, match="Station E-stop latched"):
        replacement.stop_path(0)
    assert marker.exists() and replacement.estop and not replacement.leased
    replacement._on_peripheral_input(_input_message())
    replacement._on_peripheral_input(_input_message([_button("b")]))
    assert not marker.exists() and not replacement.estop and writer.pwm == 0


@pytest.mark.parametrize("warm", [False, True])
def test_manual_neutral_handoff(
    monkeypatch: pytest.MonkeyPatch, warm: bool, tmp_path: Path
) -> None:
    now: float = 10
    monkeypatch.setattr(time, "monotonic", lambda: now)
    monkeypatch.setattr(time, "time_ns", lambda: round(now * 1e9))
    marker: Path = tmp_path / "estop"
    station, _, driver = _make_station_input(stop=marker)
    if warm:
        station, _, driver = _make_station_input(stop=marker)
    station.require_neutral()
    for _ in range(3):
        now += 0.02
        station._on_peripheral_input(_input_message())
        now += 0.02
        station._on_peripheral_input(
            _input_message([_button("a")], [_trigger("righttrigger", 0.45)])
        )
        assert driver.pwm > 0
        now += 0.02
        station._on_peripheral_input(_input_message())
        assert not driver.pwm
        with pytest.raises(RuntimeError):
            station.require_neutral()
        for _ in range(320):
            now += 0.016
            station._on_peripheral_input(_input_message())
        station.require_neutral()


def test_ownerless_stop_rearm(tmp_path: Path) -> None:
    station, _, driver = _make_station_input(stop=tmp_path / "estop")
    for down in (True, False, True):
        station._on_peripheral_input(_input_message([_button("b", down)]))
        with pytest.raises(RuntimeError):
            station.require_neutral()
    station._on_peripheral_input(_input_message([_button("b", False)]))
    station.require_neutral()
    assert not driver.pwm


def test_fresh_stop_source(monkeypatch: pytest.MonkeyPatch) -> None:
    from oasis_msgs.msg import PeripheralInfo
    from oasis_msgs.msg import PeripheralScan

    now: float = 20
    monkeypatch.setattr(time, "monotonic", lambda: now)
    monkeypatch.setattr(time, "time_ns", lambda: round(now * 1e9))
    station, _, motor = _make_station_input()
    source: PeripheralInfo = PeripheralInfo()
    source.address = JOYSTICK_ADDRESS
    source.type = 1
    source.name = "pad"

    def discover(attached: bool) -> None:
        msg: PeripheralScan = PeripheralScan()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        msg.peripherals = [source] if attached else []
        station._on_peripheral_scan(msg)

    def report() -> PeripheralInputMsg:
        msg: PeripheralInputMsg = _input_message(
            [_button("b", False)],
            [_trigger("lefttrigger", 0), _trigger("righttrigger", 0)],
        )
        msg.name = source.name
        msg.controller_profile = "game.controller.default"
        return msg

    discover(True)
    for _ in range(7):
        now += 0.05
        station._on_peripheral_input(report())
    assert station.supervisor == source.address
    monkeypatch.setattr(motor, "single_writer", True, raising=False)
    station.acquire()
    station.dispatch(0.04, now + 0.05)
    assert motor.pwm == 0.04
    with pytest.raises(RuntimeError):
        station.dispatch(0.04, now)
    assert not motor.pwm and not station.leased
    for _ in range(8):
        now += 0.05
        station._on_peripheral_input(report())
    station.acquire()
    station.dispatch(0.04, now + 0.05)
    now += 0.01
    stop: PeripheralInputMsg = report()
    stop.digital_buttons = [_button("b", True)]
    station._on_peripheral_input(stop)
    assert station.estop and not station.leased and not motor.pwm
    for down in (False, True, False):
        now += 0.01
        msg: PeripheralInputMsg = report()
        msg.digital_buttons = [_button("b", down)]
        station._on_peripheral_input(msg)
    discover(True)
    for _ in range(8):
        now += 0.05
        station._on_peripheral_input(report())
    assert station.supervisor == source.address
    monkeypatch.setattr(station._peripheral_input_sub, "get_publisher_count", lambda: 2)
    assert not station.supervisor
    monkeypatch.setattr(station._peripheral_input_sub, "get_publisher_count", lambda: 1)
    stale: PeripheralInputMsg = report()
    now += 0.3
    station._on_peripheral_input(stale)
    assert not station.supervisor
    for _ in range(7):
        now += 0.05
        station._on_peripheral_input(report())
    assert station.supervisor
    source.name = "replacement"
    discover(True)
    assert not station.supervisor
    now += 0.01
    station._on_peripheral_input(
        _input_message([_button("a")], [_trigger("righttrigger", 1.0)])
    )
    assert not motor.pwm
    for _ in range(7):
        now += 0.05
        station._on_peripheral_input(report())
    assert station.supervisor
    discover(False)
    assert not station.supervisor
    now += 0.1
    discover(True)
    assert not station.supervisor
