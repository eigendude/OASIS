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
