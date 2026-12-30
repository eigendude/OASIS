################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exercise the ordinary input timer against recorded Uno measurements."""

from __future__ import annotations

import json
from typing import Any
from unittest.mock import MagicMock

import pytest
from std_msgs.msg import UInt32MultiArray

from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.nodes.station_service import StationService
from oasis_msgs.msg import AnalogReading as AnalogReadingMsg
from oasis_msgs.msg import AnalogReadings as AnalogReadingsMsg

from .test_programmed import RAW
from .test_station_manager import _make_initialized_station_manager
from .test_station_manager import _publisher


def test_passive_conductor(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("OASIS_MOTOR01_DIR", raising=False)
    manager, node = _make_initialized_station_manager()
    conductor: Any = MagicMock()
    conductor._station_manager = manager
    conductor._station_root = None
    conductor._service = None
    conductor._wol_manager_input = conductor._wol_manager_vision = None
    conductor._run = None
    conductor._station_input.magnitude = 0
    conductor._station_input.reverse = False
    monkeypatch.setattr(manager, "initialize", lambda: True)
    assert ConductorManagerNode.initialize(conductor)
    assert manager.join is not None
    manager.enable_snapshots()
    assert sum(s.topic == "rail_scan" for s in node.subscriptions) == 1

    adc: AnalogReadingsMsg = AnalogReadingsMsg()
    adc.header.stamp.sec = RAW[0]
    adc.header.stamp.nanosec = RAW[1] * 1000
    for pin, code in ((0, 700.0), (3, RAW[11] / 10), (4, RAW[15] / 10)):
        reading: AnalogReadingMsg = AnalogReadingMsg()
        reading.analog_pin = pin
        reading.reference_voltage = 5.0
        reading.analog_value = code / 1023
        adc.readings.append(reading)
    info: dict[str, int] = {"source_timestamp": RAW[0] * 10**9 + RAW[1] * 1000}
    readers: Any = node.subscriptions
    for sub in readers:
        sub.handle = MagicMock()
        sub.handle.take_message.return_value = None
    adc_reader: Any = manager._analog_readings_sub
    adc_reader.handle.take_message.side_effect = [(adc, info), None, None]
    timer: UInt32MultiArray = UInt32MultiArray(data=list(RAW))
    timer_reader: Any = manager._snapshot_sub
    timer_reader.handle.take_message.side_effect = [(timer, info), None, None]
    ConductorManagerNode._update_input_state(conductor)
    assert manager.join.latest is not None
    assert manager.join.latest.programmed == 46
    assert len(_publisher(node, "traction_sigma").messages) == 1
    assert len(_publisher(node, "rail_uncertainty").messages) == 1
    batches: list[Any] = _publisher(node, "train_measurements/v3").messages
    row: dict[str, Any] = json.loads(batches[0].data)["rows"][0]
    assert row["ns"] == info["source_timestamp"]
    assert row["v"] > 0 and row["sag_v"] is row["residual_v"] is None
    ConductorManagerNode._update_input_state(conductor)
    assert len(batches) == 1
    assert manager.motor_duty_cycle == 0


def test_electrical_source_evidence(monkeypatch: pytest.MonkeyPatch) -> None:
    """Report the first failed source without reading its graph count twice."""
    manager, _ = _make_initialized_station_manager()
    manager.enable_snapshots()
    service: StationService = StationService.__new__(StationService)
    service.manager = manager
    subs: list[Any] = [MagicMock() for _ in range(6)]
    (
        manager._analog_readings_sub,
        manager._snapshot_sub,
        manager._power_meter_0_sub,
        manager._power_meter_1_sub,
    ) = subs[:4]
    manager._raw_subs = tuple(subs[4:])
    for i, sub in enumerate(subs):
        sub.topic_name = f"/test/{i}"
        sub.get_publisher_count.return_value = 1
    clock: MagicMock = MagicMock()
    monkeypatch.setattr("oasis_control.nodes.station_service.time", clock)
    service.state_time = 0.0
    clock.monotonic.return_value = 12.0
    assert service.electrical_issue() == "No qualified conductor state publication"
    service.state_time = 1.0
    for now in [0.999, 1.215001]:
        clock.monotonic.return_value = now
        assert not service.electrical_ready()
        assert "conductor state age" in str(service.electrical_issue())
    assert all(not sub.get_publisher_count.called for sub in subs)
    clock.monotonic.return_value = 1.214999
    assert service.electrical_ready()
    for i, sub in enumerate(subs):
        for count in [0, 2]:
            sub.get_publisher_count.reset_mock()
            sub.get_publisher_count.side_effect = [count, 1]
            assert service.electrical_issue() == (
                f"/test/{i} has {count} publishers, need exactly one"
            )
            sub.get_publisher_count.assert_called_once_with()
            sub.get_publisher_count.side_effect = None
    assert service.electrical_ready()
