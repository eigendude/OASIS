################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Tests for LEGO station telemetry state handling."""

from __future__ import annotations

import math
import time
from types import SimpleNamespace
from typing import Any

import pytest
import rclpy.node
from std_msgs.msg import Float32 as Float32Msg
from std_msgs.msg import UInt32MultiArray

from oasis_control.lego_models.station_manager import MAX_MOTOR_VOLTAGE_SKEW_SECS
from oasis_control.lego_models.station_manager import MOTOR_VOLTAGE_GAIN
from oasis_control.lego_models.station_manager import MOTOR_VOLTAGE_ZERO_EPSILON
from oasis_control.lego_models.station_manager import PUBLISH_SUPPLY_VOLTAGE
from oasis_control.lego_models.station_manager import PUBLISH_TRACTION_POWER
from oasis_control.lego_models.station_manager import PUBLISH_TRACTION_VOLTAGE
from oasis_control.lego_models.station_manager import STDDEV_BETA
from oasis_control.lego_models.station_manager import SUBSCRIBE_POWER_METER_0
from oasis_control.lego_models.station_manager import SUBSCRIBE_POWER_METER_1
from oasis_control.lego_models.station_manager import VIN_GAIN
from oasis_control.lego_models.station_manager import VSS_R1
from oasis_control.lego_models.station_manager import VSS_R2
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_drivers.hardware.station_meter import BANKS
from oasis_msgs.msg import AnalogReading as AnalogReadingMsg
from oasis_msgs.msg import AnalogReadings as AnalogReadingsMsg
from oasis_msgs.msg import PowerMeterV3 as PowerMeterMsg


class _Publisher:
    def __init__(self) -> None:
        self.messages: list[Any] = []

    def publish(self, message: Any) -> None:
        self.messages.append(message)


def _make_station_manager(motor_voltage_reversed: bool = False) -> StationManager:
    manager: StationManager = StationManager.__new__(StationManager)

    manager._motor_voltage_a = 0.0
    manager._motor_voltage_a_initialized = True
    manager._motor_voltage_a_timestamp_sec = 1.0
    manager._motor_voltage_b = 0.0
    manager._motor_voltage_b_initialized = True
    manager._motor_voltage_b_timestamp_sec = 1.0
    manager._motor_voltage = 0.0
    manager._motor_voltage_mu = 0.0
    manager._motor_voltage_base_var = 0.0
    manager._motor_voltage_initialized = False
    manager._motor_voltage_stddev = 0.0
    manager._motor_voltage_reversed = motor_voltage_reversed
    manager._last_motor_pwm_cmd = None
    manager._last_motor_pwm_time = 0.0
    from collections import deque

    manager.pairs = deque(maxlen=16)
    manager.scans = deque(maxlen=16)
    from oasis_control.train.raw_power import RawPower

    manager.raw_power = RawPower()
    manager._unpaired = {}
    manager._alarm = False
    manager._paired_feed = None
    manager._power_meter_0_current = None
    manager._power_meter_1_current = None
    manager_any: Any = manager
    manager_any._traction_voltage_pub = _Publisher()
    manager_any._traction_power_pub = _Publisher()

    return manager


def _make_initialized_station_manager() -> tuple[StationManager, rclpy.node.Node]:
    node: rclpy.node.Node = rclpy.node.Node("station_manager_test")
    manager: StationManager = StationManager(node, 0, 5, 4, 8, 7, 1, 3, 4)
    return manager, node


def _publisher(node: rclpy.node.Node, topic: str) -> Any:
    return next(publisher for publisher in node.publishers if publisher.topic == topic)


def _power_meter(
    current: float, status: int = PowerMeterMsg.STATUS_OK
) -> PowerMeterMsg:
    message: PowerMeterMsg = PowerMeterMsg()
    message.current = current
    message.status = status
    return message


def _make_pwm_station_manager() -> tuple[StationManager, _Publisher, _Publisher]:
    manager: StationManager = StationManager.__new__(StationManager)
    pwm_publisher: _Publisher = _Publisher()
    direction_publisher: _Publisher = _Publisher()

    manager._motor_pwm_pin = 5
    manager._motor_dir_pin = 6
    manager._motor_duty_cycle = 0.0
    manager._last_motor_pwm_cmd = None
    manager._last_motor_pwm_time = 0.0
    manager_any: Any = manager
    manager_any._motor_pwm_cmd_pub = pwm_publisher
    manager_any._motor_dir_cmd_pub = direction_publisher

    return manager, pwm_publisher, direction_publisher


def _update_motor_voltage(
    manager: StationManager,
    measured_motor_voltage: float,
    timestamp_sec: float = 1.0,
) -> float:
    manager._motor_voltage_a = measured_motor_voltage
    manager._motor_voltage_a_timestamp_sec = timestamp_sec
    manager._motor_voltage_b = 0.0
    manager._motor_voltage_b_timestamp_sec = timestamp_sec

    manager._update_motor_voltage()

    return manager.motor_voltage


@pytest.mark.parametrize(
    ("measured_motor_voltage", "expected_motor_voltage"),
    [
        (0.001, 0.0),
        (-0.001, 0.0),
        (0.10, 0.10 * MOTOR_VOLTAGE_GAIN),
        (-0.10, -0.10 * MOTOR_VOLTAGE_GAIN),
    ],
)
def test_motor_voltage_canonicalizes_telemetry_zero(
    measured_motor_voltage: float,
    expected_motor_voltage: float,
) -> None:
    manager: StationManager = _make_station_manager()

    motor_voltage: float = _update_motor_voltage(manager, measured_motor_voltage)

    assert motor_voltage == pytest.approx(expected_motor_voltage)
    if expected_motor_voltage == 0.0:
        assert math.copysign(1.0, motor_voltage) == 1.0

    traction_publisher: Any = manager._traction_voltage_pub
    assert len(traction_publisher.messages) == 1
    assert traction_publisher.messages[0].data == pytest.approx(expected_motor_voltage)
    if expected_motor_voltage == 0.0:
        assert math.copysign(1.0, traction_publisher.messages[0].data) == 1.0


def test_reversed_tiny_positive_measured_motor_voltage_reports_positive_zero() -> None:
    manager: StationManager = _make_station_manager(motor_voltage_reversed=True)

    motor_voltage: float = _update_motor_voltage(manager, 0.001)

    assert motor_voltage == 0.0
    assert math.copysign(1.0, motor_voltage) == 1.0


def test_reversed_voltage_sensing_negates_calibrated_differential() -> None:
    manager: StationManager = _make_station_manager(motor_voltage_reversed=True)
    manager._motor_voltage_a = 8.0
    manager._motor_voltage_b = 2.0

    manager._update_motor_voltage()

    assert manager.motor_voltage == pytest.approx(-6.0 * MOTOR_VOLTAGE_GAIN)


def test_motor_voltage_zero_epsilon_is_applied_after_calibration() -> None:
    manager: StationManager = _make_station_manager()
    raw_voltage: float = MOTOR_VOLTAGE_ZERO_EPSILON / MOTOR_VOLTAGE_GAIN - 0.0001

    assert raw_voltage > MOTOR_VOLTAGE_ZERO_EPSILON
    assert _update_motor_voltage(manager, raw_voltage) == 0.0


def test_calibrated_motor_voltage_updates_state_publication_and_statistics() -> None:
    manager: StationManager = _make_station_manager()
    first_raw_voltage: float = 4.0
    second_raw_voltage: float = 6.0
    first_calibrated_voltage: float = first_raw_voltage * MOTOR_VOLTAGE_GAIN
    second_calibrated_voltage: float = second_raw_voltage * MOTOR_VOLTAGE_GAIN

    _update_motor_voltage(manager, first_raw_voltage, timestamp_sec=1.0)
    _update_motor_voltage(manager, second_raw_voltage, timestamp_sec=2.0)

    expected_error: float = second_calibrated_voltage - first_calibrated_voltage
    expected_mean: float = first_calibrated_voltage + STDDEV_BETA * expected_error
    expected_variance: float = (
        (1.0 - STDDEV_BETA) * STDDEV_BETA * expected_error * expected_error
    )

    assert manager.motor_voltage == pytest.approx(second_calibrated_voltage)
    assert manager._motor_voltage_mu == pytest.approx(expected_mean)
    assert manager.motor_voltage_stddev == pytest.approx(math.sqrt(expected_variance))
    traction_publisher: Any = manager._traction_voltage_pub
    assert traction_publisher.messages[-1].data == pytest.approx(
        second_calibrated_voltage
    )


def test_motor_voltage_stddev_uses_canonical_zero() -> None:
    manager: StationManager = _make_station_manager()

    _update_motor_voltage(manager, 0.001, timestamp_sec=1.0)
    _update_motor_voltage(manager, -0.001, timestamp_sec=2.0)

    assert manager.motor_voltage_stddev == 0.0


def test_back_to_back_duplicate_motor_pwm_publishes_once() -> None:
    manager, pwm_publisher, _ = _make_pwm_station_manager()

    manager.set_motor_pwm(0.5, False)
    manager.set_motor_pwm(0.5, False)

    assert len(pwm_publisher.messages) == 1
    assert pwm_publisher.messages[0].digital_pin == 5
    assert pwm_publisher.messages[0].duty_cycle == pytest.approx(0.5)
    assert manager.motor_duty_cycle == pytest.approx(0.5)


def test_live_constant_motor_duty_refreshes_and_zero_is_immediate(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    now: list[float] = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    manager, pwm_publisher, _ = _make_pwm_station_manager()
    sent: list[float] = []
    for frame in range(188):
        now[0] = 100.0 + frame * 0.016
        count: int = len(pwm_publisher.messages)
        manager.set_motor_pwm(0.5, False)
        if len(pwm_publisher.messages) > count:
            sent.append(now[0])
    assert len(sent) > 1
    assert max(b - a for a, b in zip(sent, sent[1:])) <= 0.1
    assert all(msg.duty_cycle == 0.5 for msg in pwm_publisher.messages)
    manager.set_motor_pwm(0.0, False)
    now[0] += 1.0
    manager.set_motor_pwm(0.0, False)
    assert len(pwm_publisher.messages) == len(sent) + 1
    assert pwm_publisher.messages[-1].duty_cycle == 0.0
    manager.refresh_idle(False)
    manager.refresh_idle(False)
    assert len(pwm_publisher.messages) == len(sent) + 2
    assert pwm_publisher.messages[-1].duty_cycle == 0.0
    manager.set_motor_pwm(0.1, True)
    now[0] += 1.0
    manager.refresh_idle(True)
    assert len(pwm_publisher.messages) == len(sent) + 3
    assert pwm_publisher.messages[-1].duty_cycle == 0.1


def test_motor_direction_side_effect_resets_duplicate_pwm_cache() -> None:
    manager, pwm_publisher, direction_publisher = _make_pwm_station_manager()

    manager.set_motor_pwm(0.5, False)
    manager.set_motor_direction(True)
    manager.set_motor_pwm(0.5, True)

    assert [m.duty_cycle for m in pwm_publisher.messages] == [0.5, 0.0, 0.5]
    assert len(direction_publisher.messages) == 1
    assert manager.motor_duty_cycle == pytest.approx(-0.5)


def test_opposite_reverse_motor_pwm_republishes_same_magnitude() -> None:
    manager, pwm_publisher, _ = _make_pwm_station_manager()

    manager.set_motor_pwm(0.5, False)
    manager.set_motor_pwm(0.5, True)

    assert len(pwm_publisher.messages) == 2
    assert pwm_publisher.messages[0].duty_cycle == pytest.approx(0.5)
    assert pwm_publisher.messages[1].duty_cycle == pytest.approx(0.5)
    assert manager.motor_duty_cycle == pytest.approx(-0.5)


def test_measurement_publishers_use_float32_and_sensor_data_qos() -> None:
    _, node = _make_initialized_station_manager()

    supply_publisher: Any = _publisher(node, PUBLISH_SUPPLY_VOLTAGE)
    traction_publisher: Any = _publisher(node, PUBLISH_TRACTION_VOLTAGE)
    power_publisher: Any = _publisher(node, PUBLISH_TRACTION_POWER)

    assert supply_publisher.msg_type is Float32Msg
    assert traction_publisher.msg_type is Float32Msg
    assert power_publisher.msg_type is Float32Msg
    assert supply_publisher.qos_profile is rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value
    assert (
        traction_publisher.qos_profile is rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value
    )
    assert power_publisher.qos_profile is rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value


def test_power_meter_subscribers_use_sensor_data_qos() -> None:
    _, node = _make_initialized_station_manager()
    subscriptions: dict[str, Any] = {
        subscription.topic: subscription for subscription in node.subscriptions
    }

    for topic in (SUBSCRIBE_POWER_METER_0, SUBSCRIBE_POWER_METER_1):
        assert (
            subscriptions[topic].qos_profile
            is rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value
        )


def test_traction_power_waits_for_both_currents_and_uses_measured_voltage() -> None:
    manager: StationManager = _make_station_manager()
    power_publisher: Any = manager._traction_power_pub

    manager._on_power_meter_0(_power_meter(1.25))
    _update_motor_voltage(manager, 7.0)
    assert power_publisher.messages == []

    manager._on_power_meter_1(_power_meter(0.75, PowerMeterMsg.STATUS_STALE))
    _update_motor_voltage(manager, 7.0)

    expected_voltage: float = 7.0 * MOTOR_VOLTAGE_GAIN
    assert len(power_publisher.messages) == 1
    assert power_publisher.messages[0].data == pytest.approx(
        expected_voltage * (1.25 + 0.75)
    )


def test_reverse_traction_voltage_produces_positive_power() -> None:
    manager: StationManager = _make_station_manager()
    manager._on_power_meter_0(_power_meter(1.5))
    manager._on_power_meter_1(_power_meter(0.5))

    _update_motor_voltage(manager, -4.0)

    power_publisher: Any = manager._traction_power_pub
    assert power_publisher.messages[0].data == pytest.approx(
        abs(-4.0 * MOTOR_VOLTAGE_GAIN) * (1.5 + 0.5)
    )


def test_zero_traction_power_is_positive_zero() -> None:
    manager: StationManager = _make_station_manager()
    manager._on_power_meter_0(_power_meter(1.0))
    manager._on_power_meter_1(_power_meter(2.0))

    _update_motor_voltage(manager, 0.0)

    power_publisher: Any = manager._traction_power_pub
    power: float = power_publisher.messages[0].data
    assert power == 0.0
    assert math.copysign(1.0, power) == 1.0


@pytest.mark.parametrize(
    ("status", "current"),
    [
        (PowerMeterMsg.STATUS_ERROR, 1.0),
        (PowerMeterMsg.STATUS_DISCONNECTED, 1.0),
        (PowerMeterMsg.STATUS_OK, math.nan),
        (PowerMeterMsg.STATUS_STALE, math.inf),
        (PowerMeterMsg.STATUS_OK, -1.0),
    ],
)
def test_invalid_current_suppresses_power_until_valid_sample(
    status: int, current: float
) -> None:
    manager: StationManager = _make_station_manager()
    manager._on_power_meter_0(_power_meter(1.0))
    manager._on_power_meter_1(_power_meter(2.0))
    _update_motor_voltage(manager, 3.0)
    power_publisher: Any = manager._traction_power_pub
    assert len(power_publisher.messages) == 1
    power_publisher.messages.clear()

    manager._on_power_meter_1(_power_meter(current, status))

    _update_motor_voltage(manager, 3.0)
    assert power_publisher.messages == []

    manager._on_power_meter_1(_power_meter(2.0))
    _update_motor_voltage(manager, 3.0)
    assert len(power_publisher.messages) == 1


def test_supply_adc_update_publishes_only_converted_supply_voltage() -> None:
    manager, node = _make_initialized_station_manager()
    supply_publisher: Any = _publisher(node, PUBLISH_SUPPLY_VOLTAGE)
    reading: AnalogReadingMsg = AnalogReadingMsg()
    reading.analog_pin = 0
    reading.analog_value = 0.5
    reading.reference_voltage = 5.0

    manager._handle_analog_reading(reading, 1.0)

    expected_voltage: float = (
        reading.analog_value * reading.reference_voltage * (VSS_R1 + VSS_R2) / VSS_R2
    )
    expected_voltage *= VIN_GAIN
    assert len(supply_publisher.messages) == 1
    assert supply_publisher.messages[0].data == pytest.approx(expected_voltage)

    reading.analog_pin = 1
    manager._handle_analog_reading(reading, 1.1)
    assert len(supply_publisher.messages) == 1


@pytest.mark.parametrize("pins", [(3, 4), (4, 3)])
def test_one_traction_update_per_scan(pins: tuple[int, int]) -> None:
    manager, node = _make_initialized_station_manager()
    manager._on_power_meter_0(_power_meter(0.1))
    manager._on_power_meter_1(_power_meter(0.2))
    voltage: Any = _publisher(node, PUBLISH_TRACTION_VOLTAGE)
    power: Any = _publisher(node, PUBLISH_TRACTION_POWER)

    # Shift both taps together. Mixing consecutive scans creates a false pulse
    for index, value in enumerate((0.0, 0.25)):
        batch: AnalogReadingsMsg = AnalogReadingsMsg()
        batch.header.stamp.sec = 1
        batch.header.stamp.nanosec = index * 40_000_000
        for pin in pins:
            reading: AnalogReadingMsg = AnalogReadingMsg()
            reading.analog_pin = pin
            reading.reference_voltage = 5.0
            reading.analog_value = value
            batch.readings.append(reading)
        manager._on_analog_readings(batch)

    assert len(voltage.messages) == len(power.messages) == len(manager.scans) == 2
    assert max(abs(msg.data) for msg in voltage.messages) < 0.05
    assert manager.motor_voltage_stddev < 0.05


def test_incomplete_and_stale_motor_voltage_pairs_do_not_publish() -> None:
    manager, node = _make_initialized_station_manager()
    traction_publisher: Any = _publisher(node, PUBLISH_TRACTION_VOLTAGE)

    manager._update_motor_voltage_channel_a(8.0, 1.0)
    manager._update_motor_voltage()
    assert traction_publisher.messages == []

    manager._update_motor_voltage_channel_b(
        2.0,
        1.0 + MAX_MOTOR_VOLTAGE_SKEW_SECS + 0.01,
    )
    manager._update_motor_voltage()
    assert traction_publisher.messages == []


@pytest.mark.parametrize(
    ("motor_voltage_reversed", "expected_voltage"),
    [
        (False, 6.0 * MOTOR_VOLTAGE_GAIN),
        (True, -6.0 * MOTOR_VOLTAGE_GAIN),
    ],
)
def test_completed_motor_voltage_pair_publishes_signed_value(
    motor_voltage_reversed: bool,
    expected_voltage: float,
) -> None:
    manager, node = _make_initialized_station_manager()
    manager._motor_voltage_reversed = motor_voltage_reversed
    traction_publisher: Any = _publisher(node, PUBLISH_TRACTION_VOLTAGE)

    manager._update_motor_voltage_channel_a(8.0, 1.0)
    manager._update_motor_voltage()
    manager._update_motor_voltage_channel_b(2.0, 1.0)
    manager._update_motor_voltage()

    assert len(traction_publisher.messages) == 1
    assert traction_publisher.messages[0].data == pytest.approx(expected_voltage)


@pytest.mark.parametrize("kid_mode", [False, True])
def test_periodic_state_preserves_fields_without_republishing_scalar_topics(
    kid_mode: bool,
) -> None:
    node: ConductorManagerNode = ConductorManagerNode.__new__(ConductorManagerNode)
    conductor_publisher: _Publisher = _Publisher()
    supply_publisher: _Publisher = _Publisher()
    traction_publisher: _Publisher = _Publisher()
    power_publisher: _Publisher = _Publisher()
    node_any: Any = node
    kid_mode_publisher: _Publisher = _Publisher()
    node_any._kid_mode_pub = kid_mode_publisher
    estop_publisher: _Publisher = _Publisher()
    node_any._estop_pub = estop_publisher
    node_any._station_input = SimpleNamespace(kid_mode=kid_mode, estop=not kid_mode)
    node_any._service = None
    node_any._conductor_state_pub = conductor_publisher
    node_any._station_manager = SimpleNamespace(
        supply_voltage=12.3,
        supply_voltage_stddev=0.2,
        motor_voltage=-4.5,
        motor_voltage_stddev=0.3,
        motor_duty_cycle=-0.4,
        motor_current=1.2,
        motor_ff1_count=7,
        motor_ff2_count=8,
        _supply_voltage_pub=supply_publisher,
        _traction_voltage_pub=traction_publisher,
        _traction_power_pub=power_publisher,
    )
    node_any._mcu_memory_manager = SimpleNamespace(
        total_ram=4096,
        ram_utilization=0.25,
    )

    node._publish_state()

    assert [msg.data for msg in estop_publisher.messages] == [not kid_mode]
    assert [msg.data for msg in kid_mode_publisher.messages] == [kid_mode]
    assert len(conductor_publisher.messages) == 1
    state: Any = conductor_publisher.messages[0]
    assert state.supply_voltage == pytest.approx(12.3)
    assert state.supply_voltage_stddev == pytest.approx(0.2)
    assert state.motor_voltage == pytest.approx(-4.5)
    assert state.motor_voltage_stddev == pytest.approx(0.3)
    assert state.duty_cycle == pytest.approx(-0.4)
    assert state.motor_current == pytest.approx(1.2)
    assert state.motor_ff1_count == 7
    assert state.motor_ff2_count == 8
    assert supply_publisher.messages == []
    assert traction_publisher.messages == []
    assert power_publisher.messages == []


def test_accepts_only_paired_fresh_meter_reports() -> None:
    manager: StationManager = _make_station_manager()
    a: PowerMeterMsg = _power_meter(0.1)
    b: PowerMeterMsg = _power_meter(0.2)
    a.header.frame_id = "power_meter_0"
    b.header.frame_id = "power_meter_1"
    a.header.stamp.sec = 1
    b.header.stamp.sec = 2
    manager._on_power_meter_0(a)
    manager._on_power_meter_1(b)
    assert manager.feeder_sample is None
    a.header.stamp.sec = 2
    manager._on_power_meter_0(a)
    assert manager.feeder_sample and manager.feeder_sample[0] == 2
    assert manager.feeder_sample[1].far == 0.2
    a.header.stamp.sec = b.header.stamp.sec = 3
    b.status = PowerMeterMsg.STATUS_STALE
    b.overcurrent = True
    manager._on_power_meter_0(a)
    manager._on_power_meter_1(b)
    assert manager.feeder_sample[0] == 2 and manager.traction_alarm


def test_skewed_meter_queues_do_not_hide_a_fresh_pair() -> None:
    manager: StationManager = _make_station_manager()
    for number, tick in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 1)]:
        msg: PowerMeterMsg = _power_meter(0.1 * tick)
        msg.header.frame_id = f"power_meter_{number}"
        msg.header.stamp.sec = 1
        msg.header.stamp.nanosec = 100_000_000 * tick
        if number:
            manager._on_power_meter_1(msg)
        else:
            manager._on_power_meter_0(msg)
    assert manager.feeder_sample is not None
    assert manager.feeder_sample[0] == 1.2
    assert manager.feeder_sample[1].station == 0.2


def test_full_scale_supply_is_unknown_and_recovers() -> None:
    manager, node = _make_initialized_station_manager()
    published: Any = _publisher(node, PUBLISH_SUPPLY_VOLTAGE)
    reading = AnalogReadingMsg()
    reading.analog_pin = 0
    reading.reference_voltage = 5.0
    for k, value in enumerate((0.65, 1.0, 0.66)):
        reading.analog_value = value
        manager._handle_analog_reading(reading, float(k))
        if k == 1:
            assert math.isnan(manager.supply_voltage)
            assert math.isnan(manager.supply_voltage_stddev)
            assert math.isnan(published.messages[-1].data)
    assert manager.supply_voltage == pytest.approx(11.97, abs=0.02)
    assert manager.supply_voltage_stddev == 0
    assert not manager.traction_alarm


def test_preserve_signed_power_and_meter_voltage_in_stamp_order() -> None:
    manager: StationManager = _make_station_manager()
    for n in (1, 0):
        msg = _power_meter(0.12 if not n else 0.06)
        msg.header.frame_id = f"power_meter_{n}"
        msg.header.stamp.sec = 2
        msg.power = -0.037 if n else 0.056
        msg.voltage = 3.05 if n else 3.01
        manager._pair_meters(n, msg)
    assert manager.feeder_sample
    pair = manager.feeder_sample[1]
    assert (pair.station_w, pair.far_w) == (0.056, -0.037)
    assert (pair.station_v, pair.far_v) == (3.01, 3.05)
    assert (pair.station, pair.far) == (0.12, 0.06)
    msg.header.stamp.sec = 3
    msg.power = math.nan
    manager._pair_meters(0, msg)
    msg.header.frame_id = "power_meter_1"
    manager._pair_meters(1, msg)
    assert manager.pairs[-1][2].station_w is None


@pytest.mark.parametrize("legacy", [False, True])
@pytest.mark.parametrize("snapshot_first", [False, True])
def test_uncertainty_follows_acquisition(legacy: bool, snapshot_first: bool) -> None:
    manager, node = _make_initialized_station_manager()
    manager.enable_snapshots()
    publisher: Any = _publisher(node, "rail_uncertainty")
    batch: AnalogReadingsMsg = AnalogReadingsMsg()
    batch.header.stamp.sec = 1
    batch.header.stamp.nanosec = 123000
    for pin, code in [(0, 700), (4, 100), (3, 0)]:
        reading: AnalogReadingMsg = AnalogReadingMsg()
        reading.analog_pin = pin
        reading.reference_voltage = 5.0
        reading.analog_value = code / 1023
        batch.readings.append(reading)
    # Five each of 98 and 102 on green, constant zero on blue
    raw: list[int] = [
        1,
        123,
        1,
        8123,
        10000,
        1260,
        2924,
        10,
        240,
        19246,
        9006,
        0,
        0,
        0,
        1160,
        1000,
        98,
        102,
        1156,
    ]
    if not legacy:
        raw.extend([2, 0, 100040])
    msg: Any = SimpleNamespace(data=raw)
    if snapshot_first:
        manager._snapshot(msg)
    assert not publisher.messages
    manager._on_power_meter_0(_power_meter(0.1))
    manager._on_power_meter_1(_power_meter(0.2))
    manager._on_analog_readings(batch)
    manager._on_power_meter_1(_power_meter(0.6))
    manager._snapshot(msg)
    assert len(publisher.messages) == len(manager.scans) == 1
    report: Any = publisher.messages[0]
    assert report.header.stamp.sec == 1 and report.header.stamp.nanosec == 123000
    assert report.firmware_reported == (not legacy)
    assert report.blue_at_zero and not report.green_at_zero
    green: float = 5 / 1023 * (17.78 + 9.89) / 9.89 * MOTOR_VOLTAGE_GAIN
    blue: float = 5 / 1023 * (17.80 + 9.84) / 9.84 * MOTOR_VOLTAGE_GAIN
    assert report.rail_typical_v == pytest.approx(2 * (blue + green))
    assert report.supply_typical_v == pytest.approx(2 * report.supply_v / 700)
    assert report.rail_excursion_v == pytest.approx(2 * green)
    assert report.proxy_typical_w == pytest.approx(0.3 * report.rail_typical_v)
    assert report.proxy_excursion_w == pytest.approx(0.3 * report.rail_excursion_v)
    assert math.isnan(report.rail_stream_sd_v) and math.isnan(report.supply_stream_sd_v)
    assert _publisher(node, "traction_sigma").messages[-1].data == ""
    if legacy:
        assert math.isnan(report.green_sd_v) and math.isnan(report.rail_sd_ceiling_v)
    else:
        assert report.blue_sd_v == 0
        assert report.green_sd_v == report.rail_sd_ceiling_v == pytest.approx(2 * green)


def test_rail_readers_keep_full_poll_history() -> None:
    manager, node = _make_initialized_station_manager()
    manager.enable_snapshots()
    for sub in (manager._analog_readings_sub, manager._snapshot_sub):
        assert sub.qos_profile.depth == 10
        assert sub.qos_profile.reliability == rclpy.qos.QoSReliabilityPolicy.RELIABLE
    manager._timer(
        UInt32MultiArray(data=[1, 2]),
        {
            "source_timestamp": 31,
            "received_timestamp": 37,
            "publication_sequence_number": 1,
            "reception_sequence_number": 1,
            "publisher_gid": None,
        },
    )
    assert manager.traction_alarm
    assert manager.meters[-1][:4] == (3, 1000002000, 31, 37)
    assert not manager.meters[-1][6]


def test_raw_power_pairing() -> None:
    from oasis_control.train.raw_power import RawPower

    raw: RawPower = RawPower()
    for j in range(4):
        stamp: int = 1_000_000_000 + j * 100_000_000
        raw.filtered(stamp)
        raw.add(1, stamp, 0.0)
        if j != 3:
            raw.add(0, stamp, 0.0)
        assert not raw.history(0.0)
    raw.add(0, stamp, 0.07959628221465)
    assert raw.history(0.0)[-1] == (1.3, 0.07959628221465, 0.0)
    # A duplicate, even with a changed value, cannot vote twice
    raw.add(0, stamp, 0.0)
    assert not raw.history(0.0)
    for j in range(5):
        stamp += 100_000_000
        raw.filtered(stamp)
        raw.add(0, stamp + 1, 0.0)
        raw.add(1, stamp, 0.0)
    assert not raw.history(0.0)


@pytest.mark.parametrize("branch", [0, 1])
@pytest.mark.parametrize("order", [(0.4, 0.1), (0.1, 0.4)])
def test_conflicting_filtered_half(branch: int, order: tuple[float, float]) -> None:
    manager, node = _make_initialized_station_manager()
    manager.enable_snapshots()
    for amps in order:
        msg = _power_meter(amps)
        msg.mux_channel, msg.range_amperes, *msg.bank = BANKS[branch]
        msg.header.frame_id = f"power_meter_{branch}"
        msg.header.stamp.sec = 3
        msg.voltage = 1.0
        msg.power = 0.0
        manager._meter(
            branch,
            msg,
            {
                "source_timestamp": 31,
                "received_timestamp": 37,
                "publication_sequence_number": 1,
                "reception_sequence_number": 1,
                "publisher_gid": None,
            },
            False,
        )
    assert manager.traction_alarm
    evidence: dict[str, Any] = manager.measurements([])
    assert evidence["rows"][-1]["quality"] == "conflict"
    assert _publisher(node, "train_measurements/v3").messages


@pytest.mark.parametrize("branch", [0, 1])
@pytest.mark.parametrize(
    "fault", ["contract", "epoch", "restart", "bank", "access", "sequence"]
)
def test_meter_fault_revokes_evidence(branch: int, fault: str) -> None:
    """A delayed report cannot reinstate an invalidated feeder."""
    manager, _ = _make_initialized_station_manager()
    manager.enable_snapshots()
    for seq in (1, 2, 3):
        msg: PowerMeterMsg = _power_meter(0.1)
        msg.mux_channel, msg.range_amperes, *msg.bank = BANKS[branch]
        msg.header.frame_id = f"power_meter_{branch}"
        msg.header.stamp.sec = seq
        msg.sequence = seq
        msg.voltage = 1.0
        if seq == 2:
            if fault == "contract":
                msg.contract = 0
            elif fault == "epoch":
                msg.epoch_ns = 0
            elif fault == "restart":
                msg.epoch_ns += 1
            elif fault == "bank":
                msg.bank[0] += 1
            elif fault == "sequence":
                msg.sequence = 1
            else:
                msg.verified_scan = 2
        manager._meter(
            branch,
            msg,
            {
                "source_timestamp": 31,
                "received_timestamp": 37,
                "publication_sequence_number": seq,
                "reception_sequence_number": seq,
                "publisher_gid": None,
            },
            False,
        )
        assert manager.traction_alarm == (seq != 1)
        assert manager.branch_checks[-1][1][-1] == (seq == 1)


@pytest.mark.parametrize("second", [1, 4, 5])
@pytest.mark.parametrize("fault", ["none", "stamp", "scan"])
def test_scan_identity_across_streams(second: int, fault: str) -> None:
    manager, _ = _make_initialized_station_manager()
    manager.enable_snapshots()
    # A later filtered reading can arrive ahead of an earlier raw one.
    for channel, scan in ((0, 1), (0, 2), (second, 1)):
        msg: PowerMeterMsg = _power_meter(0.1)
        branch: int = channel % 4
        msg.mux_channel, msg.range_amperes, *msg.bank = BANKS[branch]
        msg.header.frame_id = f"power_meter_{branch}"
        msg.header.stamp.sec = scan
        msg.sequence = scan
        msg.filtered = channel < 4
        msg.filter_count = 1
        msg.voltage = 1.0
        if channel and fault == "scan":
            msg.sequence = 3
        if channel and fault == "stamp":
            msg.header.stamp.nanosec = 1
        manager._meter(
            channel,
            msg,
            {
                "source_timestamp": 31,
                "received_timestamp": 37,
                "publication_sequence_number": scan,
                "reception_sequence_number": scan,
                "publisher_gid": None,
            },
            False,
        )
    assert manager.traction_alarm == (fault != "none")
    if second == 1 and fault == "none":
        row: dict[str, Any] = manager.measurements([])["rows"][-1]
        assert row["sequence"] == 1
        assert row["epoch_ns"] == msg.epoch_ns
        assert row["verified_scan"] == 0


def test_resolved_publisher_count_is_live() -> None:
    """Count the remapped endpoint anew even within one decision."""
    from unittest.mock import MagicMock

    topic: str = "/test/remapped"
    counts: dict[str, int] = {topic: 1}
    manager: StationManager = _make_station_manager()
    graph: MagicMock = MagicMock()
    graph.get_count_publishers.side_effect = counts.__getitem__
    node: Any = SimpleNamespace(handle=graph)
    manager._node = node
    assert manager._sole_publisher(topic)
    counts[topic] = 2
    assert not manager._sole_publisher(topic)
    counts[topic] = 0
    assert not manager._sole_publisher(topic)
    counts[topic] = 1
    assert manager._sole_publisher(topic)
    assert not manager._sole_publisher("relative")
