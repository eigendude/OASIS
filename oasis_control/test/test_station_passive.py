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
    service.state_time_ns = 0
    clock.monotonic_ns.return_value = 12_000_000_000
    assert service.electrical_issue() == "No qualified conductor state publication"
    service.state_time_ns = 1_000_000_000
    for now in [999_000_000, 1_215_000_000, 1_215_001_000]:
        clock.monotonic_ns.return_value = now
        assert not service.electrical_ready()
        assert "conductor state age" in str(service.electrical_issue())
    assert all(not sub.get_publisher_count.called for sub in subs)
    clock.monotonic_ns.return_value = 1_214_999_000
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


def test_publication_deadline(monkeypatch: pytest.MonkeyPatch) -> None:
    """Discovery consumes freshness. No publication or a second owner cannot renew it."""
    clock = MagicMock()
    monkeypatch.setattr("oasis_control.nodes.station_service.time", clock)
    service = StationService.__new__(StationService)
    service.manager = MagicMock()
    service.manager.direct_issue.return_value = None
    service.state_gid = "test"
    service.state_time_ns = 0
    clock.monotonic_ns.return_value = 12
    assert not service.electrical_ready()
    for start in (94_642_000_000_000, 2_592_000_345_678_901, 2**54 + 3):
        clock.monotonic_ns.return_value = start

        def discover(topic: str) -> int:
            clock.monotonic_ns.return_value = start + 215_000_000
            return 1

        service.manager._node.count_publishers.side_effect = discover
        service.published("/test", 1)
        audit: dict[str, Any] = {}
        assert service.electrical_issue(audit) is not None
        assert audit["age_s"] == audit["limit_s"] == 0.215
        assert audit["qualified_mono"] == service.publication["returned_mono"]
        for delta in (-1, 0, 214_999_999, 215_000_000, 215_000_001):
            clock.monotonic_ns.return_value = start + delta
            assert service.electrical_ready() == (0 <= delta < 215_000_000)
        for count in (0, 2):
            service.manager._node.count_publishers.side_effect = None
            service.manager._node.count_publishers.return_value = count
            service.published("/test", 2)
            assert service.state_time_ns == start
            assert not service.electrical_ready()


def test_conductor_shares_one_adc_reader(monkeypatch: pytest.MonkeyPatch) -> None:
    from oasis_control.lego_models.helipad_manager import HelipadMode
    from oasis_control.lego_models.station_manager import SCAN_DEPTH

    node: Any = ConductorManagerNode()
    topics = [sub.topic for sub in node.subscriptions]
    assert topics.count("analog_readings") == 1
    assert topics.count("checkerboard_status") == 1
    assert "camera_scene" not in topics
    station = node._station_manager
    reader = station._analog_readings_sub
    assert reader.qos_profile.depth == SCAN_DEPTH
    pad = node._helipad_manager
    modes: list[HelipadMode] = []
    monkeypatch.setattr(pad, "_set_mode_async", modes.append)
    received: list[AnalogReadingsMsg] = []

    def observe(msg: AnalogReadingsMsg) -> None:
        received.append(msg)
        pad.observe(msg)

    station.analog_observer = observe

    def sample(i: int) -> tuple[AnalogReadingsMsg, dict[str, int]]:
        msg = AnalogReadingsMsg()
        msg.header.stamp.sec = i
        pin = AnalogReadingMsg()
        pin.analog_pin = 2
        pin.reference_voltage = 5.0
        pin.analog_value = 0.0 if i <= 2 else 1.0
        msg.readings.append(pin)
        return msg, {"source_timestamp": i * 10**9}

    first = sample(1)
    reader.callback(*first)
    assert received == [first[0]]
    assert modes == [HelipadMode.GUIDANCE]
    queued = [sample(i + 2) for i in range(2 * SCAN_DEPTH)]
    reader.handle = MagicMock()
    reader.handle.take_message.side_effect = queued
    station.poll_rail()
    station.poll_rail()
    assert len(received) == 1
    assert station.received[2][0] == queued[-1][1]["source_timestamp"]
    station.forward_scans()
    station.forward_scans()
    assert received == [first[0], *(msg for msg, _ in queued)]
    assert modes[1:4] == [HelipadMode.LANDED, HelipadMode.LANDED, HelipadMode.GUIDANCE]
    assert pad._sensor_voltage == 5.0
    assert not station.join and not station.traction_alarm


@pytest.mark.parametrize("delayed", ["direct", "endpoint", "recording", "observer"])
@pytest.mark.parametrize("elapsed", [214_999_999, 215_000_000, 215_000_001])
def test_status_after_discovery(
    monkeypatch: pytest.MonkeyPatch, delayed: str, elapsed: int
) -> None:
    """A status snapshot must include the time spent checking graph ownership."""
    from unittest.mock import PropertyMock

    clock: MagicMock = MagicMock()
    monkeypatch.setattr("oasis_control.nodes.station_service.time", clock)
    start: int = 94_642_000_000_000
    wall: int = 100_000_000_000

    def advance(ns: int) -> None:
        clock.monotonic_ns.return_value = start + ns
        clock.monotonic.return_value = (start + ns) / 1e9
        clock.time_ns.return_value = wall + ns
        clock.time.return_value = (wall + ns) / 1e9

    def direct() -> None:
        if delayed == "direct":
            advance(elapsed)

    def endpoint() -> bool:
        if delayed == "endpoint":
            advance(elapsed)
        return True

    def recording(now: float) -> bool:
        if delayed == "recording":
            advance(elapsed)
        return True

    advance(0)
    service: Any = StationService.__new__(StationService)
    manager: MagicMock = MagicMock()
    service.manager = manager
    manager.feeder_sample = None
    manager.traction_sample = (wall / 1e9, 0.0)
    manager.join = None
    manager.direct_issue.side_effect = direct
    manager.sources_ready.side_effect = recording
    sole: PropertyMock = PropertyMock(side_effect=endpoint)
    type(manager).single_writer = sole
    service.state_time_ns = start
    service.station = MagicMock()
    service.experiment = MagicMock(trace=True, ordinary=False)
    service.info = MagicMock(caught_up=wall)
    service.stream = MagicMock(caught_up=0)
    service.diagnostics = MagicMock()
    service.observer = MagicMock()
    if delayed == "observer":
        service.observer.is_alive.side_effect = lambda: advance(elapsed)
    service.fusion = MagicMock()
    service.camera_timing = {}
    service.view = {"ns": wall}
    service.worker = None
    result: dict[str, Any] = service.status()
    expected: bool = elapsed < 215_000_000
    for key in ("electrical_ready", "recording_ready", "sources_ready"):
        assert result[key] is expected
    assert (result["electrical_issue"] is None) == expected
    assert result["adc_age"] == pytest.approx(elapsed / 1e9)
    assert result["camera_age"] == elapsed / 1e9
    manager.direct_issue.assert_called_once_with()
    sole.assert_called_once_with()
    assert manager.sources_ready.call_count == int(delayed != "direct" or expected)
