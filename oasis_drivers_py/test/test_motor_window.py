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
