# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""The deployed input path with ROS test stubs, a clock and an inert motor."""

from __future__ import annotations

import socket
import time
from pathlib import Path
from test.test_kid_mode import JOYSTICK_ADDRESS
from test.test_kid_mode import _button
from test.test_kid_mode import _input_message
from test.test_kid_mode import _make_station_input
from test.test_kid_mode import _stick
from test.test_kid_mode import _trigger
from typing import Any

import pytest

from oasis_control.input.station_input import StationInput
from oasis_control.nodes.station_service import StationService
from oasis_msgs.msg import PeripheralInfo
from oasis_msgs.msg import PeripheralScan


@pytest.mark.parametrize(
    "fault",
    [
        "duplicate",
        "old",
        "delayed",
        "future",
        "gap",
        "publisher",
        "unplug",
        "replace",
        "ambiguous",
        "B",
        "stale_B",
        "takeover",
        "r2",
        "stick",
        "button",
        "mixed_B",
        "stalled_camera_B",
        "wall_back",
        "ordinary_handoff",
        "successive_leases",
        "foreground",
        "boost_takeover",
        "simultaneous",
        "scan_gap",
        "mapping",
        "lost",
        "inactive",
        "handoff",
        "new_gid",
        "new_connection",
        "no_B",
        "clock",
        "silent",
    ],
)
def test_resident_supervision(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, fault: str
) -> None:
    clock: int = 100_000_000_000
    monkeypatch.setattr(time, "monotonic", lambda: clock / 1e9)
    monkeypatch.setattr(time, "time_ns", lambda: clock)
    path: Path = tmp_path / "estop"
    pad, _, motor = _make_station_input(stop=path)
    monkeypatch.setattr(motor, "single_writer", True, raising=False)
    device: Any = PeripheralInfo()
    device.name = "DualSense Wireless Controller"
    device.type = 1
    device.address = JOYSTICK_ADDRESS
    device.capturing_input = 1
    device.vendor_id, device.product_id = 1356, 3302
    device.controller_profile = "game.controller.ps4.dualshock4"
    endpoint: bytes = b"x" * 12
    connections: tuple[str, ...] = ("pad", "receiver")
    monkeypatch.setattr(StationInput, "_connections", lambda self: connections)

    def info(channel: int) -> Any:
        return {
            "publisher_gid": {
                "implementation_identifier": "rmw_fastrtps_cpp",
                "data": endpoint + channel.to_bytes(4, "big"),
            }
        }

    def scan(count: int = 1) -> None:
        msg: PeripheralScan = PeripheralScan()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(clock, 10**9)
        msg.header.frame_id = "megapegasus"
        msg.peripherals = [device] * count
        pad._read_scan(msg, info(1))

    def report(key: str = "", age: int = 0, delta: int = 40) -> None:
        nonlocal clock
        clock += delta * 10**6
        msg = _input_message(
            [
                _button(
                    b,
                    b == key
                    or (key == "mixed_B" and b in ("b", "a"))
                    or (key == "button" and b == "start"),
                )
                for b in ("a", "b", "start", "back", "x", "y")
                if key != "no_B" or b != "b"
            ],
            [
                _trigger("lefttrigger", 0),
                _trigger("righttrigger", float(key in ("a", "x", "r2", "mixed_B"))),
            ],
            [
                _stick("leftstick", 0.0011 if key == "stick" else 0),
                _stick("rightstick", 0),
            ],
        )
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
            clock - age * 10**6, 10**9
        )
        msg.header.frame_id = "megapegasus"
        msg.name = device.name
        msg.controller_profile = (
            "bad" if key == "mapping" else "game.controller.default"
        )
        pad._read_input(msg, info(2))

    scan()
    for _ in range(9):
        report()
    assert pad.supervisor == device.address
    if fault != "foreground":
        pad.bind_stop(17)
        assert pad.channel and pad.channel.session == 17
    pad.acquire()
    pad.dispatch(0.1, time.monotonic() + 0.08)
    assert pad.leased and motor.pwm
    if fault == "successive_leases":
        # Only the input layer is under test. The campaign independently
        # checks authority, verified zero, rest and evidence closure.
        generation: int = pad.interlock_generation
        pad.release()
        assert pad.interlock_generation == generation + 1
        assert not pad.leased and not pad.channel and not motor.pwm
        assert not path.exists() and not pad.estop and not pad.supervisor
        with pytest.raises(RuntimeError):
            pad.bind_stop(18)
        scan()
        report()
        assert not pad.supervisor
        for _ in range(8):
            report()
        assert pad.supervisor == device.address
        assert not pad.leased and not pad.estop and not path.exists()
        pad.bind_stop(18)
        pad.acquire()
        pad.dispatch(0.1, time.monotonic() + 0.08)
        assert pad.leased and motor.pwm
        report("b")
        for _ in range(9):
            report()
        assert pad.estop and path.exists() and not pad.leased and not motor.pwm
        with pytest.raises(RuntimeError):
            pad.bind_stop(19)
        return
    if fault == "inactive":
        for i in range(420):
            if i % 20 == 0:
                scan()
            report()
            pad.check_command_timeout()
            pad.check_lease(time.monotonic() + 0.08)
        pad.release()
        assert not pad.channel and not pad.estop
        return
    if fault == "handoff":
        pad.hold_for_zero()
        pad.release()
        report()
        pad.check_handoff()
        pad.finish_handoff()
        assert not pad.channel and not pad.estop
        report("a")
        assert not motor.pwm
        return
    if fault == "wall_back":
        pad._last_input_ns = clock + 41_000_000
        report()
        assert pad.estop and not pad.leased and not motor.pwm
        assert pad.input_events[-1]["cause"] == "wall_regression"
        return
    if fault == "stalled_camera_B":
        # A live observer with no datagrams cannot block the input executor
        service: StationService = object.__new__(StationService)
        rx, tx = socket.socketpair(type=socket.SOCK_DGRAM)
        with rx, tx:
            service.camera = rx
            rx.setblocking(False)
            assert service.views() == []
            report("mixed_B")
            assert pad.estop and not pad.leased and not motor.pwm
            assert pad.input_events[-1]["cause"] == "emergency_stop"
            assert path.exists() and service.views(late=True) == []
        return
    if fault == "mixed_B":
        report("mixed_B")
        assert pad.estop and not pad.leased and not motor.pwm
        assert pad.input_events[-1]["cause"] == "emergency_stop"
        return
    if fault in ("r2", "button", "stick", "ordinary_handoff"):
        key: str = "r2" if fault == "ordinary_handoff" else fault
        report(key)
        assert pad.leased and motor.pwm and not pad.manual_owner
        pad.check_lease(time.monotonic() + 0.08)
        assert not pad.supervisor
        if fault == "ordinary_handoff":
            pad.hold_for_zero()
            pad.release()
            report("r2")
            pad.check_handoff()
            pad.finish_handoff()
        else:
            # Replay the recorded 95 ms right-trigger pulse and its release
            report(delta=95)
            pad.check_lease(time.monotonic() + 0.08)
            assert pad.leased and motor.pwm
            event = pad.input_events[0]
            assert event["cause"] == "resident_non_neutral"
            assert event["session"] == 17
            if fault == "r2":
                assert event["triggers"]["righttrigger"] == 1
            elif fault == "stick":
                assert event["sticks"]["leftstick"][1] > 0.001
            else:
                assert event["buttons"] == ["start"]
            pad.release()
        report("r2")
        assert not pad.manual_owner and not motor.pwm
        report()
        report("a")
        assert pad.manual_owner and motor.pwm
        return
    if fault == "simultaneous":
        report("r2")
        report("mixed_B")
        assert pad.estop and not pad.leased and not motor.pwm
        assert [v["cause"] for v in pad.input_events] == [
            "resident_non_neutral",
            "emergency_stop",
        ]
        return
    if fault in ("takeover", "foreground", "boost_takeover"):
        if fault == "boost_takeover":
            report("r2")
            report("x")
        else:
            report("a")
        assert not pad.leased and not motor.pwm and not pad.estop
        if fault == "takeover":
            assert pad.input_events[-1]["cause"] == "manual_takeover"
        report("a")
        assert not motor.pwm
        report()
        report("a")
        assert motor.pwm
        return
    if fault in ("unplug", "replace", "ambiguous", "new_connection"):
        if fault == "replace":
            device.product_id = 1
        if fault == "new_connection":
            connections = ("other", "receiver")
        scan({"unplug": 0, "ambiguous": 2}.get(fault, 1))
    elif fault in ("publisher", "lost"):
        sub: Any = pad._peripheral_input_sub
        monkeypatch.setattr(
            sub, "get_publisher_count", lambda: 0 if fault == "lost" else 2
        )
    elif fault == "silent":
        clock += 200_000_000
    elif fault == "scan_gap":
        for _ in range(52):
            report()
    elif fault == "clock":
        clock -= 100_000_000
    else:
        if fault == "new_gid":
            endpoint = b"z" * 12
        report(
            {
                "B": "b",
                "stale_B": "b",
                "no_B": "no_B",
                "mapping": "mapping",
            }.get(fault, ""),
            {
                "stale_B": 400,
                "old": 41,
                "duplicate": 40,
                "delayed": 201,
                "future": -1,
            }.get(fault, 0),
            201 if fault == "gap" else 40,
        )
    pad.check_command_timeout()
    if fault not in ("B", "stale_B"):
        assert pad.channel_fault
    else:
        assert not pad.channel_fault
    assert pad.estop and path.exists() and not motor.pwm and not pad.leased
    assert _make_station_input(stop=path)[0].estop


def test_owner_uses_only_controller_clock() -> None:
    from unittest.mock import Mock

    from oasis_control.nodes.station_experiment import Experiment
    from oasis_control.train.supervision import Channel

    owner: Experiment = object.__new__(Experiment)
    owner.station = Mock()
    owner.resident = True
    owner.session = 17
    g: Channel = Channel(17, "pad", b"1", b"2", ("a",), 10, 5.11, 5.25)
    owner.station.channel = g
    state: dict[str, object] = {"electrical_ready": True, "sources_ready": True}
    owner.supervision({"sent": 5.12}, state, 5.15)
    assert owner.attendance == g.receipt
    for msg, now in [({"sent": 5.23, "attendance": 5.23}, 5.24), ({}, 5.25)]:
        with pytest.raises(ValueError):
            owner.supervision(msg, state, now)
    owner.station.channel = None
    with pytest.raises(ValueError):
        owner.supervision({}, state, 5.2)
