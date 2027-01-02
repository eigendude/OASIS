################################################################################
#
#  Copyright (C) 2022-2027 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

#
# Manager for a LEGO train station's microcontroller
#

import json
import math
import time
from collections import deque
from collections.abc import Callable
from dataclasses import fields
from typing import Optional

import rclpy.client
import rclpy.node
import rclpy.publisher
import rclpy.qos
import rclpy.subscription
from builtin_interfaces.msg import Time as TimeMsg
from std_msgs.msg import Float32 as Float32Msg
from std_msgs.msg import String
from std_msgs.msg import UInt32MultiArray

from oasis_control.measurement.electrical import MOTOR_VOLTAGE_A_R1
from oasis_control.measurement.electrical import MOTOR_VOLTAGE_A_R2
from oasis_control.measurement.electrical import MOTOR_VOLTAGE_B_R1
from oasis_control.measurement.electrical import MOTOR_VOLTAGE_B_R2
from oasis_control.measurement.electrical import MOTOR_VOLTAGE_ZERO_EPSILON
from oasis_control.measurement.feeder import IRMS
from oasis_control.measurement.scatter import MotorDisplay
from oasis_control.measurement.scatter import Scatter
from oasis_control.measurement.support import Branches
from oasis_control.measurement.support import Reading
from oasis_control.measurement.support import Row
from oasis_control.measurement.uno import Conversion
from oasis_control.measurement.uno import RailUncertainty
from oasis_control.ros.configuration import apply_setting
from oasis_control.train.diagnostics import Diagnostics
from oasis_control.train.observations import Feed
from oasis_control.train.observations import Rail
from oasis_control.train.programmed import Batch
from oasis_control.train.programmed import RailJoin
from oasis_control.train.raw_power import RawPower
from oasis_drivers.hardware.station_meter import BANKS
from oasis_drivers.hardware.station_meter import verified_scan
from oasis_drivers.ros.event_callbacks import publisher_event_callbacks
from oasis_drivers.ros.event_callbacks import subscription_event_callbacks
from oasis_drivers.ros.ros_translator import RosTranslator
from oasis_drivers.telemetrix.telemetrix_types import AnalogMode
from oasis_drivers.telemetrix.telemetrix_types import DigitalMode
from oasis_msgs.msg import AnalogReading as AnalogReadingMsg
from oasis_msgs.msg import AnalogReadings as AnalogReadingsMsg
from oasis_msgs.msg import AVRConstants as AVRConstantsMsg
from oasis_msgs.msg import DigitalReading as DigitalReadingMsg
from oasis_msgs.msg import DigitalWriteCommand as DigitalWriteCommandMsg
from oasis_msgs.msg import PowerMeterV3 as PowerMeterMsg
from oasis_msgs.msg import PWMWriteCommand as PWMWriteCommandMsg
from oasis_msgs.msg import RailUncertainty as RailUncertaintyMsg
from oasis_msgs.srv import SetAnalogMode as SetAnalogModeSvc
from oasis_msgs.srv import SetDigitalMode as SetDigitalModeSvc


################################################################################
# Hardware configuration
################################################################################

#
# Telemetrix reports a nominal 5 V reference, not a measured Vcc.
#
# VIN_GAIN applies an empirical correction for the combined ADC reference,
# resistor-divider, and component-tolerance error measured against a DMM.
#
# Calibrated at a measured supply voltage of 12.18 V.
#
VIN_GAIN: float = 0.9781  # Correction of -2.19%

#
# MOTOR_VOLTAGE_GAIN applies an empirical correction for the combined ADC,
# voltage-divider, and component-tolerance error in the differential motor
# voltage measurement.
#
# Calibrated against DMM measurements with and without the train connected.
#
MOTOR_VOLTAGE_GAIN: float = 0.9825  # Correction of -1.75%

# A3 blue and A4 green each have 1 kΩ feeding 1 µF in parallel with 10 nF.
# The original 10 µF parts were replaced on 18 December 2026. See
# measurement.electrical for the driven RC model. Batch stamps are host
# report times and cannot establish the PWM phase at either conversion.

# A0 supply divider (independent of the two output filters)
# R1 is the input-side resistor, R2 is the ground-side resistor
VSS_R1: float = 26.62  # KΩ
VSS_R2: float = 9.83  # KΩ

################################################################################
# Filtering parameters
################################################################################


# Higher beta adapts faster to changing noise when motors toggle
STDDEV_BETA: float = 0.2

# Reject motor voltage updates when the A/B sample pair is too stale to
# represent the same H-bridge state
MAX_MOTOR_VOLTAGE_SKEW_SECS: float = 0.15


################################################################################
# ROS parameters
################################################################################


# Subscribers
SUBSCRIBE_ANALOG_READINGS = "analog_readings"

SUBSCRIBE_DIGITAL_READING = "digital_reading"
SUBSCRIBE_POWER_METER_0 = "power_meter_0/v3"
SUBSCRIBE_POWER_METER_1 = "power_meter_1/v3"

# Service clients
CLIENT_SET_ANALOG_MODE = "set_analog_mode"
CLIENT_SET_DIGITAL_MODE = "set_digital_mode"

# Repeat live motor duty well inside the firmware's 250 ms timeout.
MOTOR_PWM_REFRESH_SECS: float = 0.05

# Command publishers
PUBLISH_MOTOR_DIR_CMD = "digital_write_cmd"
PUBLISH_MOTOR_PWM_CMD = "pwm_write_cmd"

# Measurement publishers
PUBLISH_SUPPLY_VOLTAGE = "supply_voltage"
PUBLISH_TRACTION_VOLTAGE = "traction_voltage"
PUBLISH_TRACTION_POWER = "traction_power/v3"


################################################################################
# Manager
################################################################################


# At 25 Hz the previous poll budget covers a full 250 ms feedback lease
# plus three scans. Station's middleware default retains only one scan.
SCAN_DEPTH: int = 10

# Only scalar values cross the ROS boundary. Keep the field list in sync
# with the dataclass without deep-copying a dictionary on every scan.
_UNCERTAINTY_FIELDS = tuple(f.name for f in fields(RailUncertainty))


def _scan_qos() -> rclpy.qos.QoSProfile:
    return rclpy.qos.QoSProfile(
        depth=SCAN_DEPTH,
        reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
        history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
    )


class StationManager:
    """
    A ROS node that manages a LEGO train power conductor's conductor.

    Motor voltage is measured as the signed H-bridge differential output,
    computed from the reconstructed wire-A and wire-B voltages. The reported
    conductor reports temporal dispersion. Acquisition skew is a timing
    envelope, with no assumed probability distribution.
    """

    def __init__(
        self,
        node: rclpy.node.Node,
        vss_pin: int,
        motor_pwm_pin: int,
        motor_dir_pin: int,
        motor_ff1_pin: int,
        motor_ff2_pin: int,
        motor_current_pin: int,
        motor_voltage_a_pin: int,
        motor_voltage_b_pin: int,
        motor_voltage_reversed: bool = False,
    ) -> None:
        """
        Initialize resources.
        """
        # Construction parameters
        self._node = node
        self.analog_observer: Callable[[AnalogReadingsMsg], None] | None = None
        # A periodic turn and one opportunistic turn can each drain a
        # history. Keep references only, with no second DDS reader.
        self._pending_scans: deque[AnalogReadingsMsg] = deque(maxlen=2 * SCAN_DEPTH)
        self.support: deque[Row] = deque(maxlen=128)
        self._branches: tuple[Branches, Branches] = (Branches(False), Branches(True))
        self._vss_pin: int = vss_pin
        self._motor_pwm_pin: int = motor_pwm_pin
        self._motor_dir_pin: int = motor_dir_pin
        self._motor_ff1_pin: int = motor_ff1_pin
        self._motor_ff2_pin: int = motor_ff2_pin
        self._motor_current_pin: int = motor_current_pin
        self._motor_voltage_a_pin: int = motor_voltage_a_pin
        self._motor_voltage_b_pin: int = motor_voltage_b_pin
        self._motor_voltage_reversed: bool = motor_voltage_reversed

        # Initialize hardware state
        self._supply_voltage: float = math.nan
        self._supply_voltage_mu: float = 0.0
        self._supply_voltage_var: float = 0.0
        self._supply_voltage_initialized: bool = False
        self._supply_voltage_stddev: float = math.nan
        self._motor_voltage_a: float = 0.0
        self._motor_voltage_a_initialized: bool = False
        self._motor_voltage_a_timestamp_sec: Optional[float] = None
        self._motor_voltage_b: float = 0.0
        self._motor_voltage_b_initialized: bool = False
        self._motor_voltage_b_timestamp_sec: Optional[float] = None
        self._motor_voltage: float = 0.0
        self._motor_voltage_mu: float = 0.0
        self._motor_voltage_base_var: float = 0.0
        self._motor_voltage_initialized: bool = False
        self._motor_voltage_stddev: float = 0.0
        self._motor_duty_cycle: float = 0.0
        self._motor_current: float = 0.0
        self._motor_ff1_state: bool = False
        self._motor_ff1_count: int = 0
        self._motor_ff2_state: bool = False
        self._motor_ff2_count: int = 0
        self._last_motor_pwm_cmd: Optional[tuple[int, float]] = None
        self._last_motor_pwm_time: float = 0.0
        self._selected_ns: int = 0
        self._manual_rearm: bool = False
        # Bound raw callback telemetry and the evidence between decisions
        # Preserve the last sample per existing reader. No extra subscriptions.
        self.received: dict[int, tuple[int, int, rclpy.subscription.MessageInfo]] = {}
        self.meters: deque[tuple[int, int, int, int, float, float, bool, int]] = deque(
            maxlen=96
        )
        self.pairs: deque[tuple[float, float, Feed]] = deque(maxlen=16)
        self.scans: deque[tuple[float, float, Rail]] = deque(maxlen=16)
        self._unpaired: dict[int, tuple[int, float, float | None, float | None]] = {}
        self._traction_sample: Optional[tuple[float, float]] = None
        self.raw_power: RawPower = RawPower()
        self._paired_feed: Optional[tuple[float, Feed]] = None
        self.branch_checks: deque[tuple[int, tuple[float, float, float, bool]]] = deque(
            maxlen=64
        )
        self._meter_epoch: int | None = None
        self._meter_sequences: dict[int, tuple[int, int]] = {}
        # All four topics share a scan clock. Bind stamps across the same
        # eight-stamp window used to join raw and filtered evidence.
        self._meter_scans: dict[int, int] = {}
        self._meter_revoked: bool = False
        self._alarm: bool = False
        self._power_meter_0_current: Optional[float] = None
        self._power_meter_1_current: Optional[float] = None

        # Reliable listener QOS profile for subscribers
        qos_profile: rclpy.qos.QoSProfile = (
            rclpy.qos.QoSPresetProfiles.SYSTEM_DEFAULT.value
        )

        # Publishers
        cmd_qos = rclpy.qos.QoSProfile(
            depth=10,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
        )
        self._motor_dir_cmd_pub: rclpy.publisher.Publisher[DigitalWriteCommandMsg] = (
            self._node.create_publisher(
                msg_type=DigitalWriteCommandMsg,
                topic=PUBLISH_MOTOR_DIR_CMD,
                qos_profile=cmd_qos,
                event_callbacks=publisher_event_callbacks(),
            )
        )
        self._motor_pwm_cmd_pub: rclpy.publisher.Publisher[PWMWriteCommandMsg] = (
            self._node.create_publisher(
                msg_type=PWMWriteCommandMsg,
                topic=PUBLISH_MOTOR_PWM_CMD,
                qos_profile=cmd_qos,
                event_callbacks=publisher_event_callbacks(),
            )
        )
        self._supply_voltage_pub: rclpy.publisher.Publisher[Float32Msg] = (
            self._node.create_publisher(
                msg_type=Float32Msg,
                topic=PUBLISH_SUPPLY_VOLTAGE,
                qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
                event_callbacks=publisher_event_callbacks(),
            )
        )
        self._traction_voltage_pub: rclpy.publisher.Publisher[Float32Msg] = (
            self._node.create_publisher(
                msg_type=Float32Msg,
                topic=PUBLISH_TRACTION_VOLTAGE,
                qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
                event_callbacks=publisher_event_callbacks(),
            )
        )
        self._traction_power_pub: rclpy.publisher.Publisher[Float32Msg] = (
            self._node.create_publisher(
                msg_type=Float32Msg,
                topic=PUBLISH_TRACTION_POWER,
                qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
                event_callbacks=publisher_event_callbacks(),
            )
        )

        # Subscribers
        self._analog_readings_sub: rclpy.subscription.Subscription[
            AnalogReadingsMsg
        ] = self._node.create_subscription(
            msg_type=AnalogReadingsMsg,
            topic=SUBSCRIBE_ANALOG_READINGS,
            callback=self._adc,
            qos_profile=_scan_qos(),
            event_callbacks=subscription_event_callbacks(),
        )
        self._digital_reading_sub: rclpy.subscription.Subscription[
            DigitalReadingMsg
        ] = self._node.create_subscription(
            msg_type=DigitalReadingMsg,
            topic=SUBSCRIBE_DIGITAL_READING,
            callback=self._on_digital_reading,
            qos_profile=qos_profile,
            event_callbacks=subscription_event_callbacks(),
        )
        self._power_meter_0_sub: rclpy.subscription.Subscription[PowerMeterMsg] = (
            self._node.create_subscription(
                msg_type=PowerMeterMsg,
                topic=SUBSCRIBE_POWER_METER_0,
                callback=self._meter_callback(0),
                qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
                event_callbacks=subscription_event_callbacks(),
            )
        )
        self._power_meter_1_sub: rclpy.subscription.Subscription[PowerMeterMsg] = (
            self._node.create_subscription(
                msg_type=PowerMeterMsg,
                topic=SUBSCRIBE_POWER_METER_1,
                callback=self._meter_callback(1),
                qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
                event_callbacks=subscription_event_callbacks(),
            )
        )

        # Optional unfiltered meter copies. Keep the safety readers intact.
        self._raw_subs: tuple[rclpy.subscription.Subscription[PowerMeterMsg], ...] = (
            tuple(
                self._node.create_subscription(
                    msg_type=PowerMeterMsg,
                    topic=topic + "/unfiltered",
                    callback=self._meter_callback(4 + branch),
                    qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
                    event_callbacks=subscription_event_callbacks(),
                )
                for branch, topic in enumerate(
                    (SUBSCRIBE_POWER_METER_0, SUBSCRIBE_POWER_METER_1)
                )
            )
        )

        # Service clients
        self._set_analog_mode_client: rclpy.client.Client[
            SetAnalogModeSvc.Request, SetAnalogModeSvc.Response
        ] = self._node.create_client(
            srv_type=SetAnalogModeSvc, srv_name=CLIENT_SET_ANALOG_MODE
        )
        self._set_digital_mode_client: rclpy.client.Client[
            SetDigitalModeSvc.Request, SetDigitalModeSvc.Response
        ] = self._node.create_client(
            srv_type=SetDigitalModeSvc, srv_name=CLIENT_SET_DIGITAL_MODE
        )

    @property
    def supply_voltage(self) -> float:
        return self._supply_voltage

    @property
    def supply_voltage_stddev(self) -> float:
        return self._supply_voltage_stddev

    @property
    def motor_voltage(self) -> float:
        return self._motor_voltage

    @property
    def motor_voltage_stddev(self) -> float:
        if self.join:
            latest = self.join.latest
            value: float | None = (
                latest.uncertainty.rail_stream_sd_v
                if latest and latest.uncertainty
                else None
            )
            return value if value is not None else math.nan
        return self._motor_voltage_stddev

    @property
    def motor_duty_cycle(self) -> float:
        return self._motor_duty_cycle

    @property
    def motor_current(self) -> float:
        return self._motor_current

    @property
    def motor_ff1_count(self) -> int:
        return self._motor_ff1_count

    @property
    def motor_ff2_count(self) -> int:
        return self._motor_ff2_count

    def initialize(self) -> bool:
        self._node.get_logger().debug("Starting station configuration")

        # Voltage supply source (VSS)
        self._node.get_logger().debug(f"Enabling VSS on A{self._vss_pin}")
        if not self._set_analog_mode(self._vss_pin, AnalogMode.INPUT):
            return False

        #
        # Pololu md07a motor driver 18v15
        #

        # Motor PWM
        self._node.get_logger().debug(f"Enabling motor PWM on D{self._motor_pwm_pin}")
        if not self._set_digital_mode(self._motor_pwm_pin, DigitalMode.PWM):
            return False

        # Motor DIR
        self._node.get_logger().debug(f"Enabling motor DIR on D{self._motor_dir_pin}")
        if not self._set_digital_mode(self._motor_dir_pin, DigitalMode.OUTPUT):
            return False

        # Motor FF1
        self._node.get_logger().debug(f"Enabling motor FF1 on D{self._motor_ff1_pin}")
        if not self._set_digital_mode(self._motor_ff1_pin, DigitalMode.INPUT):
            return False

        # Motor FF2
        self._node.get_logger().debug(f"Enabling motor FF2 on D{self._motor_ff2_pin}")
        if not self._set_digital_mode(self._motor_ff2_pin, DigitalMode.INPUT):
            return False

        #
        # Sparkfun ACS712 current sensor
        #

        # Output voltage (VO)
        self._node.get_logger().debug(
            f"Enabling current sensor VO on A{self._motor_current_pin}"
        )
        if not self._set_analog_mode(self._motor_current_pin, AnalogMode.INPUT):
            return False

        # H-bridge output A voltage
        self._node.get_logger().debug(
            f"Enabling motor voltage A on A{self._motor_voltage_a_pin}"
        )
        if not self._set_analog_mode(self._motor_voltage_a_pin, AnalogMode.INPUT):
            return False

        # H-bridge output B voltage
        self._node.get_logger().debug(
            f"Enabling motor voltage B on A{self._motor_voltage_b_pin}"
        )
        if not self._set_analog_mode(self._motor_voltage_b_pin, AnalogMode.INPUT):
            return False

        self._node.get_logger().info("Station manager initialized successfully")

        return True

    def set_motor_direction(self, reverse: bool) -> None:
        """Publish command for motor direction"""
        if self._motor_duty_cycle:
            self.set_motor_pwm(0.0, self._motor_duty_cycle < 0)
        dir_cmd = DigitalWriteCommandMsg()
        dir_cmd.digital_pin = self._motor_dir_pin
        dir_cmd.digital_value = reverse

        self._motor_dir_cmd_pub.publish(dir_cmd)
        self._selected_ns = time.time_ns()
        self._manual_rearm = True
        self._last_motor_pwm_cmd = None

    def refresh_idle(self, reverse: bool) -> None:
        """Repeat zero only, so a reconnected bridge can see this writer."""
        if (
            self._motor_duty_cycle == 0.0
            and time.monotonic() - self._last_motor_pwm_time >= MOTOR_PWM_REFRESH_SECS
        ):
            self._last_motor_pwm_cmd = None
            self.set_motor_pwm(0.0, reverse)

    def set_motor_pwm(
        self, target_magnitude: float, reverse: bool, *, renew: bool = False
    ) -> None:
        """Allow explicit renewal even just before the idle interval."""

        if target_magnitude and self.join and not renew:
            # The pad can take over after a reverse lease or process
            # restart. Never infer the physical pin from its cached sign.
            current: Rail | None = self.join.latest
            now_ns: int = time.time_ns()
            if (
                not current
                or not current.snapshot
                or not 0 <= now_ns - self.join.last < 100_000_000
                or self.join.last <= self._selected_ns
                or bool(current.snapshot[9] & 0x1000) != reverse
            ):
                self.set_motor_pwm(0.0, reverse, renew=True)
                if (
                    current
                    and current.snapshot
                    and current.programmed == 0
                    and current.volts == 0
                    and now_ns - self._selected_ns > 250_000_000
                    and 0 <= now_ns - self.join.last < 100_000_000
                    and bool(current.snapshot[9] & 0x1000) != reverse
                ):
                    self.set_motor_direction(reverse)
                return
            if self._manual_rearm:
                self.set_motor_pwm(0.0, reverse, renew=True)
                if current.programmed == 0 and current.volts == 0:
                    self._manual_rearm = False
                return
        motor_duty_cycle: float = -target_magnitude if reverse else target_magnitude
        motor_pwm_cmd: tuple[int, float] = (self._motor_pwm_pin, motor_duty_cycle)
        now: float = time.monotonic()
        # A failed positive publish may already have reached DDS. Force
        # the subsequent stop even if the local cache still contains zero
        refresh: bool = renew or (
            target_magnitude != 0.0
            and now - self._last_motor_pwm_time >= MOTOR_PWM_REFRESH_SECS
        )
        if motor_pwm_cmd != self._last_motor_pwm_cmd or refresh:
            pwm_cmd = PWMWriteCommandMsg()
            pwm_cmd.digital_pin = self._motor_pwm_pin
            pwm_cmd.duty_cycle = target_magnitude

            self._motor_pwm_cmd_pub.publish(pwm_cmd)
            self._last_motor_pwm_cmd = motor_pwm_cmd
            self._last_motor_pwm_time = now

        # Update state
        self._motor_duty_cycle = motor_duty_cycle

    def _decode_divider_voltage(
        self,
        analog_voltage: float,
        r1_kohm: float,
        r2_kohm: float,
    ) -> float:
        # Reconstruct the source-side voltage from the divider tap voltage
        return analog_voltage * (r1_kohm + r2_kohm) / r2_kohm

    @staticmethod
    def _time_msg_to_sec(stamp: TimeMsg) -> float:
        sec: int = int(stamp.sec)
        nanosec: int = int(stamp.nanosec)
        return float(sec) + float(nanosec) * 1.0e-9

    def _update_motor_voltage(self) -> None:
        if (
            not self._motor_voltage_a_initialized
            or not self._motor_voltage_b_initialized
        ):
            return

        timestamp_a_sec: Optional[float] = self._motor_voltage_a_timestamp_sec
        timestamp_b_sec: Optional[float] = self._motor_voltage_b_timestamp_sec
        if timestamp_a_sec is None or timestamp_b_sec is None:
            return

        sample_skew_sec: float = abs(timestamp_a_sec - timestamp_b_sec)
        if sample_skew_sec > MAX_MOTOR_VOLTAGE_SKEW_SECS:
            return

        # The H-bridge drives the motor from the difference between its two
        # output wires.
        measured_motor_voltage: float = (
            self._motor_voltage_a - self._motor_voltage_b
        ) * MOTOR_VOLTAGE_GAIN

        # Report signed voltage in logical train direction by correcting only
        # the voltage sensing polarity
        if self._motor_voltage_reversed:
            motor_voltage: float = -measured_motor_voltage
        else:
            motor_voltage = measured_motor_voltage

        if abs(motor_voltage) < MOTOR_VOLTAGE_ZERO_EPSILON:
            motor_voltage = 0.0

        # The old supply-times-duty estimate was removed because these fields
        # now report the measured H-bridge output from the ADC stream
        self._motor_voltage = motor_voltage

        # Update the base variance from the measured differential voltage
        # stream for installations without a joined timer report
        if not self._motor_voltage_initialized:
            self._motor_voltage_mu = motor_voltage
            self._motor_voltage_base_var = 0.0
            self._motor_voltage_initialized = True
        else:
            err: float = motor_voltage - self._motor_voltage_mu
            self._motor_voltage_mu += STDDEV_BETA * err
            self._motor_voltage_base_var = (1 - STDDEV_BETA) * (
                self._motor_voltage_base_var + STDDEV_BETA * err * err
            )

        self._motor_voltage_base_var = max(self._motor_voltage_base_var, 0.0)

        self._motor_voltage_stddev = math.sqrt(self._motor_voltage_base_var)
        self._display(self._traction_voltage_pub.publish, self._motor_voltage)

        current: float | None = self._proxy_current()
        if current is not None:
            traction_power: float = abs(self._motor_voltage) * current
            if traction_power == 0.0:
                traction_power = 0.0
            self._display(self._traction_power_pub.publish, traction_power)

    def _proxy_current(self) -> float | None:
        if self._power_meter_0_current is None or self._power_meter_1_current is None:
            return None
        return self._power_meter_0_current + self._power_meter_1_current

    @staticmethod
    def _usable_power_meter_current(msg: PowerMeterMsg) -> Optional[float]:
        if msg.status not in (PowerMeterMsg.STATUS_OK, PowerMeterMsg.STATUS_STALE):
            return None
        if not math.isfinite(msg.current) or msg.current < 0.0:
            return None
        return msg.current

    def _sole_publisher(self, topic: str) -> bool:
        """Check a local publisher's fully resolved ROS name on the live graph."""
        # Publisher.topic_name has already been expanded, remapped and validated.
        # Use the same graph query as Node.count_publishers on every check.
        if not topic.startswith("/"):
            return False
        with self._node.handle:
            return self._node.handle.get_count_publishers(topic) == 1

    @property
    def single_writer(self) -> bool:
        """The local D4/D5 publishers must be alone and connected."""
        return all(
            pub.get_subscription_count() == 1 and self._sole_publisher(pub.topic_name)
            for pub in (self._motor_dir_cmd_pub, self._motor_pwm_cmd_pub)
        )

    @property
    def traction_sample(self) -> Optional[tuple[float, float]]:
        """Latest complete A3/A4 acquisition, Unix seconds and signed volts."""
        return self._traction_sample

    @property
    def feeder_sample(self) -> Optional[tuple[float, Feed]]:
        return self._paired_feed

    @property
    def traction_alarm(self) -> bool:
        return self._alarm or bool(self._motor_ff1_count or self._motor_ff2_count)

    def _adc(
        self, msg: AnalogReadingsMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        self._scan(msg, info, False)
        self.forward_scans()

    def forward_scans(self) -> None:
        """Forward complete batches on the owner thread outside electrical intake."""
        while self._pending_scans:
            msg = self._pending_scans.popleft()
            if self.analog_observer is not None:
                self.analog_observer(msg)

    def _scan(
        self, msg: AnalogReadingsMsg, info: rclpy.subscription.MessageInfo, polled: bool
    ) -> None:
        begin: float = time.monotonic()
        receipt: int = time.time_ns()
        self._on_analog_readings(msg)
        stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        self.received[2] = stamp, receipt, info
        self.meters.append(
            (
                2,
                stamp,
                info["source_timestamp"],
                info.get("received_timestamp", 0),
                begin,
                time.monotonic(),
                polled,
                0,
            )
        )
        if self.analog_observer is not None:
            self._pending_scans.append(msg)

    diagnostics: Diagnostics | None = None
    join: RailJoin | None = None

    def enable_snapshots(self) -> None:
        if self.join is not None:
            return
        self.join = RailJoin()
        self._filtered_scatter = Scatter(30)
        self.filtered_sd: tuple[float, ...] | None = None
        self._traction_sample = None
        self.scans.clear()
        self.raw_volts: deque[float] = deque(maxlen=16)
        self._motor_display = MotorDisplay()
        self._sigma_pub = self._node.create_publisher(
            msg_type=String,
            topic="traction_sigma",
            qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
            event_callbacks=publisher_event_callbacks(),
        )
        self.diagnostics = None
        self.last_uncertainty: float = 0
        self.last_joint: float = 0
        self._uncertainty_pub = self._node.create_publisher(
            msg_type=RailUncertaintyMsg,
            topic="rail_uncertainty",
            qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
            event_callbacks=publisher_event_callbacks(),
        )
        self._support_pub = self._node.create_publisher(
            msg_type=String,
            topic="train_measurements/v3",
            qos_profile=rclpy.qos.QoSPresetProfiles.SENSOR_DATA.value,
            event_callbacks=publisher_event_callbacks(),
        )
        self._snapshot_sub = self._node.create_subscription(
            msg_type=UInt32MultiArray,
            topic="rail_scan",
            callback=self._timer,
            qos_profile=_scan_qos(),
            event_callbacks=subscription_event_callbacks(),
        )

    def measurements(self, views: list[Row]) -> Row:
        """One bounded diagnostic batch per decision, same record for ROS and disk."""
        batch: Row = {
            "version": 3,
            "irms": IRMS,
            "model": "station-01-joint-v3",
            "absolute": "unresolved",
            "overflow": len(self.support) == self.support.maxlen,
            "rows": [*self.support, *views],
        }
        self.support.clear()
        if self.join and batch["rows"]:
            # Late intake may extend the decision's row list after handoff
            copy: Row = dict(batch, rows=list(batch["rows"]))
            self._diagnostic(lambda: self._publish_batch(copy))
        return batch

    def _display(self, publish: Callable[[Float32Msg], None], value: float) -> None:
        # Capture the scalar at acquisition. Keep HUD serialization and
        # DDS fan-out off the sole owner, like the joint support records.
        self._diagnostic(lambda: publish(Float32Msg(data=value)))

    def _diagnostic(self, publish: Callable[[], None]) -> None:
        if self.diagnostics is None:
            publish()
        else:
            self.diagnostics.submit(publish)

    def _publish_batch(self, batch: Row) -> None:
        msg: String = String()
        msg.data = json.dumps(batch, allow_nan=False, separators=(",", ":"))
        self._support_pub.publish(msg)
        self.last_joint = time.monotonic()

    def _timer(
        self, msg: UInt32MultiArray, info: rclpy.subscription.MessageInfo
    ) -> None:
        self._timer_receipt(msg, info, False)

    def _timer_receipt(
        self, msg: UInt32MultiArray, info: rclpy.subscription.MessageInfo, polled: bool
    ) -> None:
        begin: float = time.monotonic()
        receipt: int = time.time_ns()
        self._snapshot(msg)
        if len(msg.data) >= 2:
            stamp: int = msg.data[0] * 10**9 + msg.data[1] * 1000
            self.received[3] = stamp, receipt, info
            self.meters.append(
                (
                    3,
                    stamp,
                    info["source_timestamp"],
                    info.get("received_timestamp", 0),
                    begin,
                    time.monotonic(),
                    polled,
                    0,
                )
            )

    def _snapshot(self, msg: UInt32MultiArray) -> None:
        if self.join:
            try:
                self._joined(self.join.snapshot(tuple(msg.data)))
            except ValueError:
                self._alarm = True

    def _joined(self, rail: Rail | None) -> None:
        if rail is not None:
            t: float = rail.snapshot[0] + rail.snapshot[1] / 1e6
            self.scans.append((t, time.monotonic(), rail))
            if self.join and self.join.support is not None:
                self.support.append(self.join.support)
            if self.join and self.join.latest is rail:
                self._traction_sample = t, rail.volts
                sd: float | None = (
                    rail.uncertainty.rail_stream_sd_v if rail.uncertainty else None
                )
                text: str | None = self._motor_display.update(t, sd)
                if text is not None:
                    label: String = String()
                    label.data = text
                    self._diagnostic(lambda: self._sigma_pub.publish(label))
            if rail.uncertainty is not None:
                self._diagnostic(lambda: self._publish_uncertainty(rail))

    def _publish_uncertainty(self, rail: Rail) -> None:
        if rail.uncertainty is not None:
            msg: RailUncertaintyMsg = RailUncertaintyMsg()
            msg.header.stamp.sec = rail.snapshot[0]
            msg.header.stamp.nanosec = rail.snapshot[1] * 1000
            msg.rail_v = rail.volts
            msg.supply_v = math.nan if rail.supply_v is None else rail.supply_v
            for name in _UNCERTAINTY_FIELDS:
                value = getattr(rail.uncertainty, name)
                setattr(msg, name, math.nan if value is None else value)
            self._uncertainty_pub.publish(msg)
            self.last_uncertainty = time.monotonic()

    def direct_ready(self) -> bool:
        """Only the six original electrical subscriptions can grant authority."""
        return self.direct_issue() is None

    def direct_issue(self, counts: Row | None = None) -> str | None:
        """Read every count for diagnostics, fail fast during traction."""
        issue: str | None = None
        for index, sub in zip(
            (2, 3, 0, 1, 4, 5),
            (
                self._analog_readings_sub,
                self._snapshot_sub,
                self._power_meter_0_sub,
                self._power_meter_1_sub,
                *self._raw_subs,
            ),
            strict=True,
        ):
            count: int = sub.get_publisher_count()
            if counts is not None:
                counts[str(index)] = (sub.topic_name, count)
            if count != 1 and issue is None:
                issue = f"{sub.topic_name} has {count} publishers, need exactly one"
                if counts is None:
                    break
        return issue

    def sources_ready(self, now: float) -> bool:
        """Recording also needs both derived publications."""
        return self.direct_ready() and all(
            0 <= now - last < 0.215 and self._sole_publisher(pub.topic_name)
            for pub, last in (
                (self._uncertainty_pub, self.last_uncertainty),
                (self._support_pub, self.last_joint),
            )
        )

    def poll_measurements(self) -> None:
        """Drain each existing reader once within its bounded history."""
        self.poll_rail()
        self.poll_meters()

    def poll_rail(self) -> None:
        # Drain one bounded history per side without refreshing source time
        sub = self._analog_readings_sub
        with sub.handle:
            for _ in range(SCAN_DEPTH):
                item = sub.handle.take_message(AnalogReadingsMsg, False)
                if item is None:
                    break
                self._scan(item[0], item[1], True)

        if self.join:
            handle = self._snapshot_sub.handle
            with handle:
                for _ in range(SCAN_DEPTH):
                    entry = handle.take_message(UInt32MultiArray, False)
                    if entry is None:
                        break
                    self._timer_receipt(entry[0], entry[1], True)

    def _meter_callback(
        self, channel: int
    ) -> Callable[[PowerMeterMsg, rclpy.subscription.MessageInfo], None]:
        def receive(msg: PowerMeterMsg, info: rclpy.subscription.MessageInfo) -> None:
            self._meter(channel, msg, info, False)

        return receive

    def _meter(
        self,
        channel: int,
        msg: PowerMeterMsg,
        info: rclpy.subscription.MessageInfo,
        polled: bool,
    ) -> None:
        begin: float = time.monotonic()
        branch_id: int = channel % 4
        ns: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        previous, stamp = self._meter_sequences.get(channel, (0, 0))
        # Preserve exact duplicates for conflict detection. A changed epoch
        # or inconsistent scan invalidates pending evidence until restart.
        if (
            self._meter_revoked
            or msg.contract != 3
            or msg.epoch_ns <= 0
            or self._meter_epoch not in (None, msg.epoch_ns)
            or msg.header.frame_id != f"power_meter_{branch_id}"
            or (msg.mux_channel, msg.range_amperes, *msg.bank) != BANKS[branch_id]
            or msg.filtered != (channel < 4)
            or msg.filter_length != 3
            or msg.sequence < max(1, previous)
            or ns <= 0
            or ns < stamp
            or (msg.sequence == previous) != (ns == stamp)
            or self._meter_scans.get(ns, msg.sequence) != msg.sequence
            or (
                ns not in self._meter_scans
                and msg.sequence in self._meter_scans.values()
            )
            or msg.verified_scan != verified_scan(msg.sequence)
        ):
            self._meter_revoked = True
        if (
            self._meter_revoked
            or not msg.words_present
            or msg.voltage_current_word & 0x80000000
            or msg.fault_word & 2
            or msg.overcurrent
            or msg.status != PowerMeterMsg.STATUS_OK
            or not 1 <= msg.filter_count <= (3 if msg.filtered else 1)
        ):
            self._alarm = True
            self._power_meter_0_current = self._power_meter_1_current = None
            self._paired_feed = None
            self._unpaired.clear()
            self.pairs.clear()
            self.raw_power = RawPower()
            self.branch_checks.append(
                (channel, (msg.voltage, msg.current, msg.power, False))
            )
            return
        self._meter_epoch = msg.epoch_ns
        self._meter_sequences[channel] = msg.sequence, ns
        self._meter_scans[ns] = msg.sequence
        if len(self._meter_scans) > 8:
            del self._meter_scans[min(self._meter_scans)]
        if self.join:
            self.received[channel] = ns, time.time_ns(), info
            pwm: int | None = self.join.preceding(ns)
            index: int = channel % 4
            reading: Reading = Reading(
                msg.voltage,
                msg.current,
                msg.power,
                info["source_timestamp"],
                msg.header.frame_id == f"power_meter_{index}"
                and msg.status == PowerMeterMsg.STATUS_OK
                and not msg.overcurrent,
            )
            self.branch_checks.append(
                (channel, (reading.volts, reading.amps, reading.watts, reading.valid))
            )
            result: Row | None = self._branches[int(channel >= 4)].add(
                ns, index, reading, pwm
            )
            if result is not None:
                result.update(
                    epoch_ns=msg.epoch_ns,
                    sequence=msg.sequence,
                    verified_scan=msg.verified_scan,
                )
                self.support.append(result)
                filtered, raw = self._branches
                if result["quality"] == "conflict" or filtered.contradicts(raw, ns):
                    self._alarm = True
        if channel >= 4:
            branch: int = channel - 4
            self._alarm |= msg.overcurrent
            valid: bool = (
                msg.header.frame_id == f"power_meter_{branch}"
                and msg.status == PowerMeterMsg.STATUS_OK
                and not msg.overcurrent
                and 0 <= msg.current < math.inf
                and 0 <= msg.voltage < math.inf
            )
            self.raw_power.add(
                branch,
                msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                msg.power if valid else None,
            )
        elif channel:
            self._on_power_meter_1(msg)
        else:
            self._on_power_meter_0(msg)
        self.meters.append(
            (
                channel,
                ns,
                info["source_timestamp"],
                info.get("received_timestamp", 0),
                begin,
                time.monotonic(),
                polled,
                msg.status,
            )
        )

    def poll_meters(self) -> None:
        """The serialized executor can run a ready timer before subscriptions."""
        # Take from the original readers, never spin a nested executor.
        # One sensor QoS depth per side, alternating to preserve pairs
        for _ in range(5):
            taken: bool = False
            for channel, sub in enumerate(
                (self._power_meter_0_sub, self._power_meter_1_sub)
            ):
                with sub.handle:
                    item = sub.handle.take_message(PowerMeterMsg, False)
                if item is not None:
                    self._meter(channel, item[0], item[1], True)
                    taken = True
            if not taken:
                break
        # Never wait for the optional pair. Drain at most one QoS depth.
        for branch, sub in enumerate(self._raw_subs):
            for _ in range(5):
                with sub.handle:
                    item = sub.handle.take_message(PowerMeterMsg, False)
                if item is None:
                    break
                self._meter(4 + branch, item[0], item[1], True)

    def _pair_meters(self, channel: int, msg: PowerMeterMsg) -> None:
        self._alarm |= msg.overcurrent
        if (
            msg.header.frame_id != f"power_meter_{channel}"
            or msg.status != PowerMeterMsg.STATUS_OK
        ):
            return
        if not 0 <= msg.current < math.inf:
            self._alarm = True
            return
        # Callbacks from the two subscriptions can interleave. Keep up to
        # one QoS depth of outstanding stamps. Never move a good pair backward
        stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        reading = (
            channel,
            msg.current,
            msg.power if math.isfinite(msg.power) else None,
            msg.voltage if 0 <= msg.voltage < math.inf else None,
        )
        other = self._unpaired.pop(stamp, None)
        if other is None or other[0] == channel:
            self._unpaired[stamp] = reading
            if len(self._unpaired) > 5:
                del self._unpaired[min(self._unpaired)]
            return
        t: float = self._time_msg_to_sec(msg.header.stamp)
        station, far = (other, reading) if channel else (reading, other)
        pair: Feed = Feed(
            station[1], far[1], self._alarm, station[2], far[2], station[3], far[3]
        )
        self.raw_power.filtered(stamp)
        self.pairs.append((t, time.monotonic(), pair))
        if self._paired_feed is None or t > self._paired_feed[0]:
            self._paired_feed = t, pair
            if self.join:
                scan = self.join.latest
                setting: int | None = None
                if scan and abs(t - scan.snapshot[0] - scan.snapshot[1] / 1e6) < 0.08:
                    setting = scan.programmed
                values = (pair.station_w, pair.far_w, pair.station_v, pair.far_v)
                # Transform paired values before dispersion to retain covariance
                row: tuple[float, ...] = ()
                if all(x is not None for x in values) and not pair.alarm:
                    watts, remote, v1, v2 = (x for x in values if x is not None)
                    row = (
                        pair.station,
                        pair.far,
                        watts,
                        remote,
                        v1,
                        v2,
                        pair.station + pair.far,
                        pair.station - pair.far,
                        watts + remote,
                    )
                self.filtered_sd = self._filtered_scatter.update(t, setting, row)

    def _on_power_meter_0(self, msg: PowerMeterMsg) -> None:
        self._pair_meters(0, msg)
        self._power_meter_0_current = self._usable_power_meter_current(msg)

    def _on_power_meter_1(self, msg: PowerMeterMsg) -> None:
        self._pair_meters(1, msg)
        self._power_meter_1_current = self._usable_power_meter_current(msg)

    def _update_motor_voltage_channel_a(
        self,
        voltage: float,
        timestamp_sec: float,
    ) -> None:
        self._motor_voltage_a = voltage
        self._motor_voltage_a_timestamp_sec = timestamp_sec
        self._motor_voltage_a_initialized = True

    def _update_motor_voltage_channel_b(
        self,
        voltage: float,
        timestamp_sec: float,
    ) -> None:
        self._motor_voltage_b = voltage
        self._motor_voltage_b_timestamp_sec = timestamp_sec
        self._motor_voltage_b_initialized = True

    def _set_analog_mode(self, analog_pin: int, analog_mode: AnalogMode) -> bool:
        # Create message
        vss_analog_svc = SetAnalogModeSvc.Request()
        vss_analog_svc.analog_pin = analog_pin
        vss_analog_svc.analog_mode = RosTranslator.analog_mode_to_ros(analog_mode)

        return apply_setting(self._node, self._set_analog_mode_client, vss_analog_svc)

    def _set_digital_mode(self, digital_pin: int, digital_mode: DigitalMode) -> bool:
        # Create message
        motor_pwm_svc = SetDigitalModeSvc.Request()
        motor_pwm_svc.digital_pin = digital_pin
        motor_pwm_svc.digital_mode = RosTranslator.digital_mode_to_ros(digital_mode)

        return apply_setting(self._node, self._set_digital_mode_client, motor_pwm_svc)

    def _on_analog_readings(self, analog_readings_msg: AnalogReadingsMsg) -> None:
        timestamp_sec: float = self._time_msg_to_sec(analog_readings_msg.header.stamp)

        # The HUD also accepts skewed individual updates. Control may only
        # consume both distinct taps from this one complete ADC report
        taps: set[int] = set()
        for analog_reading_msg in analog_readings_msg.readings:
            pin: int = analog_reading_msg.analog_pin
            if pin in (self._motor_voltage_a_pin, self._motor_voltage_b_pin):
                if (
                    pin in taps
                    or not 0 <= analog_reading_msg.analog_value < 1
                    or not 0 < analog_reading_msg.reference_voltage < math.inf
                ):
                    self._alarm = True
                    return
                taps.add(pin)
            self._handle_analog_reading(analog_reading_msg, timestamp_sec)

        # Update the filter and HUD once, after both channels have advanced.
        # A partial batch still uses the HUD's existing skew limit
        if taps:
            self._update_motor_voltage()
        if len(taps) == 2 and self.join:
            self.raw_volts.append(self._motor_voltage)
            stamp = analog_readings_msg.header.stamp
            readings = analog_readings_msg.readings
            values: dict[int, AnalogReadingMsg] = {x.analog_pin: x for x in readings}
            supply = (
                self._supply_voltage
                if sum(x.analog_pin == self._vss_pin for x in readings) == 1
                and math.isfinite(self._supply_voltage)
                else None
            )
            try:
                self._joined(
                    self.join.analog(
                        stamp.sec * 10**9 + stamp.nanosec,
                        Batch(
                            self._motor_voltage,
                            supply,
                            values[3].analog_value,
                            values[4].analog_value,
                            self._conversion(values, supply),
                        ),
                    )
                )
            except (ValueError, KeyError):
                self._alarm = True
            return
        if len(taps) == 2:
            self.scans.append(
                (timestamp_sec, time.monotonic(), Rail(None, self._motor_voltage))
            )
        if len(taps) == 2 and (
            self._traction_sample is None or timestamp_sec > self._traction_sample[0]
        ):
            self._traction_sample = timestamp_sec, self._motor_voltage

    def _conversion(
        self, readings: dict[int, AnalogReadingMsg], supply: float | None
    ) -> Conversion:
        # Match the bridge's code / 1023 normalization and the gain of
        # each measured path. Capture current and filters before waiting
        # for the other half of this exact acquisition.
        def scale(pin: int, r1: float, r2: float, gain: float) -> float:
            reference: float = readings[pin].reference_voltage
            return self._decode_divider_voltage(reference / 1023, r1, r2) * gain

        return Conversion(
            blue=scale(3, MOTOR_VOLTAGE_A_R1, MOTOR_VOLTAGE_A_R2, MOTOR_VOLTAGE_GAIN),
            green=scale(4, MOTOR_VOLTAGE_B_R1, MOTOR_VOLTAGE_B_R2, MOTOR_VOLTAGE_GAIN),
            supply=(
                scale(self._vss_pin, VSS_R1, VSS_R2, VIN_GAIN)
                if supply is not None
                else None
            ),
            supply_sd=self._supply_voltage_stddev if supply is not None else None,
            rail_sd=self._motor_voltage_stddev,
            current=self._proxy_current(),
        )

    def _handle_analog_reading(
        self, analog_reading_msg: AnalogReadingMsg, timestamp_sec: float
    ) -> None:
        analog_pin: int = analog_reading_msg.analog_pin
        analog_value: float = analog_reading_msg.analog_value
        reference_voltage: float = analog_reading_msg.reference_voltage

        # Translate analog value
        analog_voltage: float = analog_value * reference_voltage

        if analog_pin == self._vss_pin:
            # A clipped divider cannot measure VIN. Invalidate both outputs
            # without discarding the independent A3/A4 scan or raw A0 data.
            if not 0 <= analog_value < 1 or not 0 < reference_voltage < math.inf:
                self._supply_voltage_initialized = False
                self._supply_voltage = self._supply_voltage_stddev = math.nan
                self._display(self._supply_voltage_pub.publish, math.nan)
                return
            # Apply voltage divider formula
            supply_voltage: float = analog_voltage * (VSS_R1 + VSS_R2) / VSS_R2

            # Adjust for empirical gain
            supply_voltage *= VIN_GAIN

            # Record state
            self._supply_voltage = supply_voltage
            self._display(self._supply_voltage_pub.publish, self._supply_voltage)

            # Update EWMA statistics
            if not self._supply_voltage_initialized:
                self._supply_voltage_mu = supply_voltage
                self._supply_voltage_var = 0.0
                self._supply_voltage_initialized = True
            else:
                err: float = supply_voltage - self._supply_voltage_mu
                self._supply_voltage_mu += STDDEV_BETA * err
                self._supply_voltage_var = (1 - STDDEV_BETA) * (
                    self._supply_voltage_var + STDDEV_BETA * err * err
                )

            self._supply_voltage_var = max(self._supply_voltage_var, 0.0)
            self._supply_voltage_stddev = math.sqrt(self._supply_voltage_var)

        elif analog_pin == self._motor_current_pin:
            # TODO: Apply Vref and Gain to get current
            motor_current: float = analog_voltage

            # Record state
            self._motor_current = motor_current
        elif analog_pin == self._motor_voltage_a_pin:
            motor_voltage_a: float = self._decode_divider_voltage(
                analog_voltage,
                MOTOR_VOLTAGE_A_R1,
                MOTOR_VOLTAGE_A_R2,
            )

            self._update_motor_voltage_channel_a(motor_voltage_a, timestamp_sec)
        elif analog_pin == self._motor_voltage_b_pin:
            motor_voltage_b: float = self._decode_divider_voltage(
                analog_voltage,
                MOTOR_VOLTAGE_B_R1,
                MOTOR_VOLTAGE_B_R2,
            )

            self._update_motor_voltage_channel_b(motor_voltage_b, timestamp_sec)

    def _on_digital_reading(self, digital_reading_msg: DigitalReadingMsg) -> None:
        # Translate parameters
        digital_pin: int = digital_reading_msg.digital_pin
        digital_value: bool = digital_reading_msg.digital_value == AVRConstantsMsg.HIGH

        if digital_pin == self._motor_ff1_pin:
            if digital_value != self._motor_ff1_state:
                # Increment count on high edge
                if digital_value:
                    self._motor_ff1_count += 1

                # Record state
                self._motor_ff1_state = digital_value
        elif digital_pin == self._motor_ff2_pin:
            if digital_value != self._motor_ff2_state:
                # Increment count on high edge
                if digital_value:
                    self._motor_ff2_count += 1

                # Record state
                self._motor_ff2_state = digital_value
