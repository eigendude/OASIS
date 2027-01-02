# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
"""Read the Station PowerMeterV3 representation for disconnected replay.

This is a layout check, never a validity decision. The existing meter
consumer still checks the epoch, ordering, Q16, bank and electrical limits.
Do not use this view to authorize a writer.
"""

import struct
from typing import NamedTuple


class Stamp(NamedTuple):
    sec: int
    nanosec: int


class Header(NamedTuple):
    stamp: Stamp
    frame_id: str


class MeterView(NamedTuple):
    header: Header
    contract: int
    voltage: float
    voltage_variance: float
    current: float
    current_variance: float
    power: float
    power_variance: float
    overcurrent: bool
    status: int
    mux_channel: int
    range_amperes: int
    filter_length: int
    filter_count: int
    filtered: bool
    words_present: bool
    epoch_ns: int
    sequence: int
    verified_scan: int
    voltage_current_word: int
    active_power_word: int
    fault_word: int
    bank: tuple[int, ...]


# XCDR1 aligns relative to the four-byte encapsulation. Both installed frame
# IDs occupy 14 bytes including NUL. Two padding bytes precede the contract.
_METER = struct.Struct("<4siII14s2xI6d?5B??3Q3I5I")
_FRAMES = {b"power_meter_0\0": "power_meter_0", b"power_meter_1\0": "power_meter_1"}


def meter_view(payload: bytes) -> MeterView | None:
    """Return None for unsupported encodings. Never fill in a missing field."""
    if len(payload) != _METER.size:
        return None
    values = _METER.unpack(payload)
    frame: str | None = _FRAMES.get(values[4])
    if (
        values[0] != b"\0\1\0\0"
        or values[2] >= 1_000_000_000
        or values[3] != 14
        or frame is None
        or values[5] != 3
        or payload[84] > 1
        or payload[90] > 1
        or payload[91] > 1
    ):
        return None
    return MeterView._make(
        (Header(Stamp(values[1], values[2]), frame), *values[5:-5], values[-5:])
    )


class ReadingView(NamedTuple):
    header: Header
    analog_pin: int
    reference_voltage: float
    analog_value: float


class AnalogView(NamedTuple):
    header: Header
    readings: tuple[ReadingView, ...]


class TimerView(NamedTuple):
    data: tuple[int, ...]


# Installed ADC reports contain five pins with empty frame IDs. Alignment
# differs for the first reading. Each sample has its own stamped header.
_ANALOG = struct.Struct("<4siIIc3xI" + "iIIc3xIdd" + "iIIc3xI4xdd" * 4)
_TIMER = struct.Struct("<4sIII22I")


def analog_view(payload: bytes) -> AnalogView | None:
    if len(payload) != _ANALOG.size:
        return None
    x = _ANALOG.unpack(payload)
    if x[0] != b"\0\1\0\0" or x[2] >= 1_000_000_000 or x[3:6] != (1, b"\0", 5):
        return None
    header = Header(Stamp(x[1], x[2]), "")
    readings: list[ReadingView] = []
    for i in range(6, len(x), 7):
        if x[i : i + 4] != x[1:5]:
            return None
        readings.append(ReadingView(header, x[i + 4], x[i + 5], x[i + 6]))
    return AnalogView(header, tuple(readings))


def timer_view(payload: bytes) -> TimerView | None:
    if len(payload) != _TIMER.size:
        return None
    x = _TIMER.unpack(payload)
    # Empty layout, zero offset and all original 22 words including watchdog.
    if x[:4] != (b"\0\1\0\0", 0, 0, 22):
        return None
    return TimerView(x[4:])
