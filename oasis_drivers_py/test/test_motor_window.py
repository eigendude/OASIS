################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import math
from typing import Any
from unittest.mock import Mock
from unittest.mock import patch

import pytest

from oasis_drivers.telemetrix.motor_window import MAX_AGE_NS
from oasis_drivers.telemetrix.motor_window import MAX_GAP_NS
from oasis_drivers.telemetrix.motor_window import MotorWindow
from oasis_drivers.telemetrix.motor_window import writer_id


WRITER: bytes = b"a" * 16


def test_bridge_reconnection_does_not_resume_active_duty() -> None:
    window: MotorWindow = MotorWindow()
    for start in (1, 1000):
        window.restored(start)
        for duty in (0.0, 0.2):
            assert window.admit(duty, WRITER, start, start + 1, start) is None
        assert window.admit(0.2, WRITER, start + 2, start + 3, start + 3) is None
        window.admit(0, WRITER, start + 3, start + 4, start + 4)
        assert window.admit(0.2, WRITER, start + 4, start + 5, start + 5) == (
            start + 4 + MAX_AGE_NS
        )


@pytest.mark.parametrize(
    "duty,writer,stamp,wall,now",
    [
        (math.nan, WRITER, 4, 4, 4),
        (math.inf, WRITER, 4, 4, 4),
        (-0.1, WRITER, 4, 4, 4),
        (1.01, WRITER, 4, 4, 4),
        (0.1, WRITER, 3, 4, 4),
        (0.1, WRITER, 5, 4, 4),
        (0.1, WRITER, 4, 4 + MAX_AGE_NS, 4),
        (0.1, WRITER, 4, 4, 3 + MAX_GAP_NS),
        (0.1, WRITER, 3 + MAX_GAP_NS, 3 + MAX_GAP_NS, 4),
        (0.1, b"b" * 16, 4, 4, 4),
        (0.1, bytes(16), 4, 4, 4),
        (0.0, WRITER, 1, 4, 4),
    ],
)
def test_invalid_stream_requires_fresh_zero(
    duty: float, writer: bytes, stamp: int, wall: int, now: int
) -> None:
    window: MotorWindow = MotorWindow()
    window.restored(1)
    window.admit(0, WRITER, 2, 2, 2)
    assert window.admit(0.1, WRITER, 3, 3, 3)
    assert window.admit(duty, writer, stamp, wall, now) is None
    assert window.admit(0.2, WRITER, 6, 6, 6) is None
    window.admit(0, WRITER, 7, 7, 7)
    assert window.admit(0.2, WRITER, 8, 8, 8)


def test_transport_identity() -> None:
    gid: dict[str, object] = {
        "implementation_identifier": "rmw_fastrtps_cpp",
        "data": WRITER,
    }
    assert writer_id(gid) == WRITER
    assert writer_id(None) == writer_id(WRITER) == b""
    for bad in [None, bytes(16), "abcd", [999] * 16, WRITER + b"x"]:
        assert writer_id(dict(gid, data=bad)) == b""
    assert not writer_id(dict(gid, implementation_identifier="other"))


def test_bridge_motor_command_and_shutdown() -> None:
    from oasis_drivers.nodes.telemetrix_bridge_node import TelemetrixBridgeNode
    from oasis_drivers.telemetrix.command_gate import TelemetrixCommandGate

    node: Any = Mock()
    node._reset_pwm_pin = 5
    node._command_gate = TelemetrixCommandGate()
    node._initialized = True
    node._reconnect_thread = None
    node._motor_window = MotorWindow()
    node._execute_pwm_write_cmd = (
        lambda msg, info: TelemetrixBridgeNode._execute_pwm_write_cmd(node, msg, info)
    )
    writes: Mock = node._bridge.pwm_write_async

    def send(stamp: int, duty: float) -> None:
        info: Any = {
            "publisher_gid": {
                "implementation_identifier": "rmw_fastrtps_cpp",
                "data": WRITER,
            },
            "source_timestamp": stamp,
        }
        with patch("time.time_ns", return_value=stamp + 1):
            TelemetrixBridgeNode._on_pwm_write_cmd(
                node, Mock(digital_pin=5, duty_cycle=duty), info
            )

    send(10, 0.0)
    send(11, 0.1)
    TelemetrixBridgeNode._execute_digital_write_cmd(
        node, Mock(digital_pin=5, digital_value=True)
    )
    TelemetrixBridgeNode._execute_servo_write_cmd(node, Mock(digital_pin=5))
    TelemetrixBridgeNode._execute_cpu_fan_write_cmd(node, Mock(digital_pin=5))
    assert not node._bridge.mock_calls
    node._command_gate.restore_complete()
    node._motor_window.restored(12)
    send(13, 0.1)
    writes.assert_not_called()
    send(14, 0.0)
    send(15, 0.1)
    assert writes.call_args.args == (5, 0.1)
    assert writes.call_args.kwargs["deadline_ns"] > 0
    send(16, 256 / 1023)
    writes.assert_called_with(5, 0.0, deadline_ns=None)
    send(18, 0.2)
    assert writes.call_count == 3
    TelemetrixBridgeNode.stop(node)
    writes.assert_called_with(5, 0.0)
    writes.return_value.result.assert_called_once_with(timeout=0.1)
    node._bridge.deinitialize.assert_called_once()


def test_direction_barrier() -> None:
    window: MotorWindow = MotorWindow()
    window.restored(100)
    window.admit(0, WRITER, 101, 102, 1)
    assert window.select(104, 110)
    # Neither a queued positive nor a newer one may use the earlier zero
    for stamp in (103, 109, 112):
        assert window.admit(0.1, WRITER, stamp, 113, 2) is None
    window.admit(0, WRITER, 114, 115, 3)
    assert window.admit(0.1, WRITER, 116, 117, 4)
    assert not window.select(115, 118)
    assert window.admit(0.1, WRITER, 119, 120, 5) is None
    window.restored(200)
    assert not window.select(199, 201)
    assert not window.select(203, 100000203)
    assert not window.select(200000000, 100000204)


def test_d4_zero_and_rearm() -> None:
    from oasis_drivers.nodes.telemetrix_bridge_node import TelemetrixBridgeNode

    node: Any = Mock()
    node._initialized = True
    node._reset_pwm_pin = 5
    node._motor_window = MotorWindow()
    node._motor_window.restored(10)
    info: Any = {
        "publisher_gid": {
            "implementation_identifier": "rmw_fastrtps_cpp",
            "data": WRITER,
        },
        "source_timestamp": 12,
    }
    with patch("time.time_ns", return_value=14):
        for reverse in (True, False):
            TelemetrixBridgeNode._execute_digital_write_cmd(
                node, Mock(digital_pin=4, digital_value=reverse), info
            )
    assert [v[0] for v in node._bridge.mock_calls] == [
        "revoke_motor",
        "pwm_write",
        "digital_write",
        "revoke_motor",
        "pwm_write",
    ]
    node._bridge.pwm_write.assert_called_with(5, 0.0)
    node._bridge.digital_write.assert_called_once_with(4, True)
