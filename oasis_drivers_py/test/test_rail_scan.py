################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import struct

from oasis_drivers.mcu.rail_scan import RailScan
from oasis_drivers.mcu.rail_scan import ScanClock


def packet() -> list[int]:
    return list(
        struct.pack(
            ">BBI13H",
            161,
            10,
            4294967000,
            1300,
            2900,
            225,
            0,
            0,
            0,
            0,
            1152,
            1893,
            177,
            203,
            1152,
            3,
        )
    )


def test_station_aggregate() -> None:
    scan = RailScan.decode(packet())
    assert scan is not None
    assert scan.value(3, 0) == 0.0
    assert scan.value(4, 189) == 189.3
    assert scan.value(4, 190) is None
    assert 5900 < scan.midpoint_age(50) < 6100
    assert RailScan.decode(packet()[:-1]) is None
    for pos in (0, 1, 6, 8, 10, 14, 16, 18, 20, 22, 24, 26, 28):
        invalid = packet()
        invalid[pos] = 255
        assert RailScan.decode(invalid) is None


def test_station_adc_clipping_and_rollover() -> None:
    data = packet()
    data[22:28] = struct.pack(">HHH", 9000, 800, 1023)
    scan = RailScan.decode(data)
    assert scan is not None and scan.value(4, 1023) == 1023
    clock = ScanClock()
    t = clock.estimate(scan, 10_000_000, 50)
    data[2:6] = struct.pack(">I", 39704)
    after = RailScan.decode(data)
    assert after is not None
    assert clock.estimate(after, 10_135_000, 50) == t + 40_000


def test_batch_accepts_legacy_and_verifies_extension() -> None:
    import asyncio
    from typing import Any
    from unittest.mock import Mock

    from oasis_drivers.telemetrix.telemetrix_bridge import TelemetrixBridge

    bridge: Any = TelemetrixBridge.__new__(TelemetrixBridge)
    bridge._scan_clock = ScanClock()
    sink: Mock = Mock()
    bridge._callback = sink
    raw: list[int] = [3, 0, 2, 168, 3, 0, 0, 4, 0, 189]
    asyncio.run(bridge._on_analog_readings(raw))
    sink.on_rail_scan.assert_not_called()
    assert (
        round(sink.on_analog_readings.call_args.args[1][-1].analog_value * 1023, 1)
        == 189
    )
    asyncio.run(bridge._on_analog_readings([26, *raw, *packet()]))
    stamp, readings = sink.on_analog_readings.call_args.args
    assert round(readings[-1].analog_value * 1023, 1) == 189.3
    assert sink.on_rail_scan.call_args.args[0] == stamp
    assert sink.on_rail_scan.call_args.args[1] - stamp.timestamp() * 1e6 >= 5000
    for data in [
        raw + packet()[:-1],
        raw[:-1] + [197] + packet(),
        [2, 3, 0, 0, 3, 0, 0] + packet(),
    ]:
        asyncio.run(bridge._on_analog_readings(data))
    assert sink.on_analog_readings.call_count == 2
    assert sink.on_rail_scan.call_count == 1


def test_reported_moments() -> None:
    from statistics import pstdev

    import pytest

    codes: list[int] = [177, 203, 190, *([189] * 7)]
    squares: int = sum(x * x for x in codes)
    data: list[int] = [0xA2, *packet()[1:], 2, 0, 0, 0, *squares.to_bytes(3, "big")]
    scan: RailScan | None = RailScan.decode(data)
    assert (
        scan and scan.spread(0) == 0 and scan.spread(1) == pytest.approx(pstdev(codes))
    )
    assert scan.midpoint_age(57) - scan.midpoint_age(50) == 608
    raw: tuple[int, ...] = tuple(scan.snapshot(1_230_000, 1_240_000))
    assert raw[19:] == (2, 0, squares)
    assert RailScan.from_snapshot(raw) == scan
    legacy: RailScan | None = RailScan.from_snapshot(raw[:19])
    assert legacy and legacy.spread(1) is None
    for bad in [data[:32], data[:-1], [0xA1, *data[1:]], data + [0]]:
        assert RailScan.decode(bad) is None
    for index, value in [
        (19, 0),
        (19, 3),
        (20, 1),
        (21, 0),
        (21, squares + 1),
        (21, 0xFFFFFF),
        (21, 1 << 24),
    ]:
        assert RailScan.from_snapshot((*raw[:index], value, *raw[index + 1 :])) is None


def test_full_scale_moment() -> None:
    data: list[int] = packet()
    data[0] = 0xA2
    data[22:28] = struct.pack(">HHH", 10230, 1023, 1023)
    data.extend([2, 0, 0, 0, *(10 * 1023**2).to_bytes(3, "big")])
    scan: RailScan | None = RailScan.decode(data)
    assert scan and scan.value(4, 1023) == 1023 and scan.spread(1) == 0
