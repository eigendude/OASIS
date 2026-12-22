################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise the serialized Station callbacks with independent source times."""

import time
from collections.abc import Callable
from pathlib import Path
from test.test_kid_mode import JOYSTICK_ADDRESS
from test.test_kid_mode import _button
from test.test_kid_mode import _input_message
from test.test_kid_mode import _make_station_input
from test.test_kid_mode import _trigger

import pytest

from oasis_control.input.station_input import StationInput
from oasis_msgs.msg import PeripheralInfo
from oasis_msgs.msg import PeripheralInput
from oasis_msgs.msg import PeripheralScan


TRIP: int = 21_000_000_000


def setup_pad(
    monkeypatch: pytest.MonkeyPatch, marker: Path
) -> tuple[StationInput, Callable[[int, int, bool], None]]:
    now: int = TRIP - 500_000_000
    monkeypatch.setattr(time, "monotonic", lambda: now / 1e9)
    monkeypatch.setattr(time, "time_ns", lambda: now)
    station, _, motor = _make_station_input(stop=marker)
    monkeypatch.setattr(motor, "single_writer", True, raising=False)
    pad: PeripheralInfo = PeripheralInfo()
    pad.address = JOYSTICK_ADDRESS
    pad.type = 1
    pad.name = "pad"
    scan: PeripheralScan = PeripheralScan()
    scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(now, 10**9)
    scan.peripherals = [pad]
    station._on_peripheral_scan(scan)

    def report(sent_ms: int, delivered_ms: int, down: bool) -> None:
        nonlocal now
        now = TRIP + delivered_ms * 10**6
        msg: PeripheralInput = _input_message(
            [_button("b", down)],
            [_trigger("lefttrigger", 0), _trigger("righttrigger", 0)],
        )
        msg.name = pad.name
        msg.controller_profile = "game.controller.default"
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
            TRIP + sent_ms * 10**6, 10**9
        )
        station._on_peripheral_input(msg)
        if station.estop:
            assert marker.exists() and not station.leased and not motor.pwm

    for at in range(-450, -40, 50):
        report(at, at, False)
    now = TRIP
    station.acquire()
    return station, report


@pytest.mark.parametrize("sent,received", [(-20, 30), (0, 30), (1, 300)])
def test_queued_stop(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, sent: int, received: int
) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    report(sent, received, True)
    assert station.estop and (tmp_path / "stop").exists()


def test_neutral_alone(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    for at in range(10, 300, 20):
        report(at, at, False)
    assert station.estop


def test_deliberate_clear(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    report(10, 11, False)
    report(20, 24, True)
    assert not station.estop and not (tmp_path / "stop").exists()
    with pytest.raises(RuntimeError):
        station.acquire()


def test_delayed_engage(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    report(-20, 30, True)
    assert station.estop and not station.leased


@pytest.mark.parametrize(
    "queued",
    [
        [(10, 11, True), (30, 31, True)],
        [(10, 11, False), (10, 12, True), (20, 21, True)],
        [(10, 11, False), (12, 13, False), (8, 14, True)],
        [(10, 11, False), (20, 9, True)],
        [(-10, 10, False), (20, 25, True)],
        [(10, 11, False), (310, 311, True)],
        [(10, 11, False), (60, 20, True)],
    ],
)
def test_ambiguous_edges(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, queued: list[tuple[int, int, bool]]
) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    for item in queued:
        report(*item)
        assert station.estop


def test_release_failure(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")

    def fail(*args: object, **kwargs: object) -> None:
        raise OSError("interrupted")

    with monkeypatch.context() as errors:
        errors.setattr(station._station_manager, "set_motor_pwm", fail)
        with pytest.raises(OSError):
            station.protect()
    assert station.estop and not station.leased and (tmp_path / "stop").exists()
    report(10, 11, False)
    with monkeypatch.context() as errors:
        errors.setattr("os.fsync", fail)
        with pytest.raises(OSError):
            report(20, 21, True)
    assert station.estop and (tmp_path / "stop").exists()


def test_replacement_and_hold(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    report(10, 11, False)
    pad: PeripheralInfo = PeripheralInfo()
    pad.address = JOYSTICK_ADDRESS
    pad.name = "pad"
    pad.type = 1
    pad.product_id = 9
    scan: PeripheralScan = PeripheralScan()
    scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
    scan.peripherals = [pad]
    station._on_peripheral_scan(scan)
    report(20, 21, True)
    assert station.estop
    report(30, 31, False)
    report(40, 41, True)
    report(45, 46, True)
    assert not station.estop and not station.leased


def test_protect_twice(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    report(10, 11, False)
    station.protect()
    report(12, 13, True)
    assert station.estop


def test_mixed_takeover_never_clears(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    station, report = setup_pad(monkeypatch, tmp_path / "stop")
    station.protect()
    report(10, 11, False)
    monkeypatch.setattr(time, "time_ns", lambda: TRIP + 30_000_000)
    msg: PeripheralInput = _input_message(
        [_button("b"), _button("a")],
        [_trigger("lefttrigger", 0), _trigger("righttrigger", 1)],
    )
    msg.name = "pad"
    msg.controller_profile = "game.controller.default"
    station._on_peripheral_input(msg)
    assert station.estop and not station.manual_owner and (tmp_path / "stop").exists()
