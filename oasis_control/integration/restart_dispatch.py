################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Real input routing with a fake writer. No ROS graph or serial port."""

import time
from unittest.mock import Mock
from unittest.mock import call

import pytest

from oasis_control.input.station_input import StationInput


def report(stamp: int, key: str = "") -> Mock:
    msg: Mock = Mock(address="pad", analog_sticks=[], analog_buttons=[])
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    button: Mock = Mock(pressed=True)
    button.name = key
    msg.digital_buttons = [button] if key else []
    return msg


def test_restart_latch_and_old_reports() -> None:
    station: StationInput = StationInput(Mock(), Mock(), Mock(active=False))
    station.engage_estop("restart")
    station._accept_driver_report(report(time.time_ns()))
    station._accept_driver_report(report(time.time_ns(), "b"))
    assert station.estop
    station.initialize()
    start: int = station._started_ns
    for stamp, key in [(start - 1, ""), (start, "b"), (start + 1, "b")]:
        assert not station._accept_driver_report(report(stamp, key))
        assert station.estop
    assert not station._accept_driver_report(report(start + 2))
    assert not station._accept_driver_report(report(start + 3, "b"))
    assert not station.estop and station.awaiting_neutral
    assert not station._accept_driver_report(report(start + 4, "a"))
    assert station.inhibit == "neutral_required"
    assert not station._accept_driver_report(report(start + 3))
    assert station.awaiting_neutral
    assert not station._accept_driver_report(report(start + 5))
    # Passive Station must be eligible for a fresh grant without first
    # acquiring a manual owner or interpreting any motion-producing input.
    assert station.inhibit == ""
    assert not station.manual.owner and not station.control.limits.enabled
    assert station.magnitude == 0
    assert station._accept_driver_report(report(start + 6, "a"))
    station.engage_estop("service")
    assert not station.shutdown()


@pytest.mark.parametrize("voltage", [0.0, 2.0, -2.0])
def test_manual_shutdown(voltage: float) -> None:
    motor: Mock = Mock()
    station: StationInput = StationInput(Mock(), motor, Mock(active=False))
    station.initialize()
    assert motor.mock_calls == [
        call.set_motor_pwm(0.0, False),
        call.set_motor_direction(False),
    ]
    station.output.apply(voltage)
    assert station.shutdown() == (voltage == 0.0)
    motor.set_motor_pwm.assert_called_with(0.0, voltage < 0)
    assert station.inhibit == "not_ready"
