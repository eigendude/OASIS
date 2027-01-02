# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Faults remain visible when decoding recorded Station electrical messages."""

import struct

import pytest

from oasis_control.measurement.station_wire import analog_view
from oasis_control.measurement.station_wire import meter_view
from oasis_control.measurement.station_wire import timer_view


def packet() -> bytes:
    return (
        b"\0\1\0\0"
        + struct.pack("<iII", 21, 33, 14)
        + b"power_meter_1\0\0\0"
        + struct.pack("<I6d", 3, 1.5, 2.0, 3.0, 4.0, -0.125, 6.0)
        + bytes([1, 3, 1, 30, 3, 3, 1, 1])
        + struct.pack("<3Q8I", 7, 9, 8, 0x80000000, 0xFFFFFFFF, 2, 1, 2, 3, 4, 5)
    )


def test_alarm_words_and_signed_power_survive() -> None:
    m = meter_view(packet())
    assert m and m.header.stamp == (21, 33)
    assert m.header.frame_id == "power_meter_1"
    assert m.power == -0.125 and m.overcurrent and m.status == 3
    assert (m.epoch_ns, m.sequence, m.verified_scan) == (7, 9, 8)
    assert m.voltage_current_word == 0x80000000 and m.fault_word == 2
    assert m.active_power_word == 0xFFFFFFFF and m.bank == (1, 2, 3, 4, 5)


@pytest.mark.parametrize("offset", [0, 1, 2, 12, 16, 28, 29, 32, 84, 90, 91])
def test_incompatible_or_incomplete(offset: int) -> None:
    raw = bytearray(packet())
    assert meter_view(bytes(raw[:-1])) is None
    assert meter_view(bytes(raw) + b"x") is None
    raw[offset] = 255
    assert meter_view(bytes(raw)) is None


def test_analog_and_timer_keep_every_sample() -> None:
    stamp = struct.pack("<iII4x", 7, 10, 1)
    wire = b"\0\1\0\0" + stamp + struct.pack("<I", 5)
    for i in range(5):
        wire += stamp + struct.pack("<I", i)
        wire += bytes((4 - len(wire)) % 8) + struct.pack("<dd", 5, i / 10)
    a = analog_view(wire)
    assert a and a.header.stamp == (7, 10)
    assert [(v.analog_pin, v.analog_value) for v in a.readings] == [
        (i, i / 10) for i in range(5)
    ]
    assert analog_view(wire[:24] + b"X" + wire[25:]) is None
    assert analog_view(wire[:-1]) is None
    words = tuple(range(22))
    raw = b"\0\1\0\0" + struct.pack("<25I", 0, 0, 22, *words)
    timer = timer_view(raw)
    assert timer and timer.data == words
    assert timer_view(raw[:-1]) is None
    assert timer_view(raw[:8] + b"X" + raw[9:]) is None
