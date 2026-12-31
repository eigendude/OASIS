################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import math
import socket
import threading
import time
from collections.abc import Callable
from collections.abc import Sequence
from concurrent.futures import Future
from datetime import datetime
from pathlib import Path
from typing import List
from typing import Optional
from typing import Tuple
from typing import TypeVar
from typing import cast

import rclpy
import rclpy.node
import rclpy.publisher
import rclpy.qos
import rclpy.service
import rclpy.subscription
import rclpy.timer
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Vector3 as Vector3Msg
from sensor_msgs.msg import Imu as ImuMsg
from std_msgs.msg import Header as HeaderMsg
from std_msgs.msg import UInt32MultiArray

from oasis_drivers.mcu.mcu_readings import AnalogReadingSample
from oasis_drivers.mcu.mcu_readings import DigitalReadingSample
from oasis_drivers.mcu.rail_scan import RailScan
from oasis_drivers.ros.event_callbacks import publisher_event_callbacks
from oasis_drivers.ros.event_callbacks import subscription_event_callbacks
from oasis_drivers.ros.mcu_reading_messages import make_analog_reading_msg
from oasis_drivers.ros.mcu_reading_messages import make_analog_readings_msg
from oasis_drivers.ros.mcu_reading_messages import make_digital_reading_msg
from oasis_drivers.ros.ros_translator import RosTranslator
from oasis_drivers.serial.serial_owner import claim_serial_port
from oasis_drivers.telemetrix.command_gate import TelemetrixCommandGate
from oasis_drivers.telemetrix.motor_window import MotorWindow
from oasis_drivers.telemetrix.motor_window import writer_id
from oasis_drivers.telemetrix.telemetrix_bridge import TelemetrixBridge
from oasis_drivers.telemetrix.telemetrix_callback import TelemetrixCallback
from oasis_drivers.telemetrix.telemetrix_config_cache import TelemetrixConfigCache
from oasis_drivers.telemetrix.telemetrix_config_store import TelemetrixConfigStore
from oasis_drivers.telemetrix.telemetrix_types import AnalogMode
from oasis_drivers.telemetrix.telemetrix_types import DigitalMode
from oasis_drivers.telemetrix.wifi_listener import WifiListener
from oasis_msgs.msg import AnalogReading as AnalogReadingMsg
from oasis_msgs.msg import AnalogReadings as AnalogReadingsMsg
from oasis_msgs.msg import AVRConstants as AVRConstantsMsg
from oasis_msgs.msg import CPUFanSpeed as CPUFanSpeedMsg
from oasis_msgs.msg import DigitalReading as DigitalReadingMsg
from oasis_msgs.msg import DigitalWriteCommand as DigitalWriteCommandMsg
from oasis_msgs.msg import EffectKind as EffectKindMsg
from oasis_msgs.msg import EffectMode as EffectModeMsg
from oasis_msgs.msg import I2CDevice as I2CDeviceMsg
from oasis_msgs.msg import I2CDeviceType as I2CDeviceTypeMsg
from oasis_msgs.msg import I2CImu as I2CImuMsg
from oasis_msgs.msg import MCUMemory as MCUMemoryMsg
from oasis_msgs.msg import MCUString as MCUStringMsg
from oasis_msgs.msg import PWMWriteCommand as PWMWriteCommandMsg
from oasis_msgs.msg import ServoWriteCommand as ServoWriteCommandMsg
from oasis_msgs.msg import SystemTelemetry
from oasis_msgs.srv import AnalogRead as AnalogReadSvc
from oasis_msgs.srv import ConfigureEffect as ConfigureEffectSvc
from oasis_msgs.srv import DigitalRead as DigitalReadSvc
from oasis_msgs.srv import DigitalWrite as DigitalWriteSvc
from oasis_msgs.srv import I2CBegin as I2CBeginSvc
from oasis_msgs.srv import I2CEnd as I2CEndSvc
from oasis_msgs.srv import PWMWrite as PWMWriteSvc
from oasis_msgs.srv import ReportMCUMemory as ReportMCUMemorySvc
from oasis_msgs.srv import ServoWrite as ServoWriteSvc
from oasis_msgs.srv import SetAnalogMode as SetAnalogModeSvc
from oasis_msgs.srv import SetDigitalMode as SetDigitalModeSvc
from oasis_msgs.srv import SetEffect as SetEffectSvc
from oasis_msgs.srv import SetSamplingInterval as SetSamplingIntervalSvc


################################################################################
# ROS parameters
################################################################################


NODE_NAME = "telemetrix_bridge"

# ROS parameters
PARAM_COM_PORT = "com_port"
PARAM_BAUD_RATE = "baud_rate"
PARAM_WIFI_PORT = "wifi_port"
PARAM_CACHE_PATH = "cache_path"
PARAM_RESET_PWM_PIN = "reset_pwm_pin"
PARAM_PING_PERIOD_S = "ping_period_s"
PARAM_PING_TIMEOUT_S = "ping_timeout_s"
PARAM_RECONNECT_DELAY_S = "reconnect_delay_s"

# ROS topics
ANALOG_READING_TOPIC = "analog_reading"
ANALOG_READINGS_TOPIC = "analog_readings"
CPU_FAN_SPEED_TOPIC = "cpu_fan_speed"
DIGITAL_READING_TOPIC = "digital_reading"
IMU_TOPIC = "i2c_imu"
MCU_MEMORY_TOPIC = "mcu_memory"
MCU_STRING_TOPIC = "mcu_string"

# New command topics
DIGITAL_WRITE_COMMAND_TOPIC = "digital_write_cmd"
PWM_WRITE_COMMAND_TOPIC = "pwm_write_cmd"
SERVO_WRITE_COMMAND_TOPIC = "servo_write_cmd"
CPU_FAN_WRITE_COMMAND_TOPIC = "cpu_fan_write_cmd"

# ROS services
ANALOG_READ_SERVICE = "analog_read"
CPU_FAN_WRITE_SERVICE = "cpu_fan_write"
DIGITAL_READ_SERVICE = "digital_read"
DIGITAL_WRITE_SERVICE = "digital_write"
CONFIGURE_EFFECT_SERVICE = "configure_effect"
I2C_BEGIN_SERVICE = "i2c_begin"
I2C_END_SERVICE = "i2c_end"
PWM_WRITE_SERVICE = "pwm_write"
REPORT_MCU_MEMORY_SERVICE = "report_mcu_memory"
SERVO_WRITE_SERVICE = "servo_write"
SET_ANALOG_MODE_SERVICE = "set_analog_mode"
SET_CPU_FAN_SAMPLING_INTERVAL_SERVICE = "set_cpu_fan_sampling_interval"
SET_DIGITAL_MODE_SERVICE = "set_digital_mode"
SET_EFFECT_SERVICE = "set_effect"
SET_SAMPLING_INTERVAL_SERVICE = "set_sampling_interval"


################################################################################
# Telemetrix parameters
################################################################################


DEFAULT_COM_PORT = "/dev/ttyACM0"
DEFAULT_PING_PERIOD_S = 1.0
DEFAULT_PING_TIMEOUT_S = 0.5
DEFAULT_RECONNECT_DELAY_S = 1.0

HELIPAD_MODE_NAMES: dict[int, str] = {
    EffectModeMsg.HELIPAD_DISABLED: "disabled",
    EffectModeMsg.HELIPAD_GUIDANCE: "guidance",
    EffectModeMsg.HELIPAD_LANDED: "landed",
}

LED_THRUSTER_MODE_NAMES: dict[int, str] = {
    EffectModeMsg.LED_THRUSTER_DISABLED: "disabled",
    EffectModeMsg.LED_THRUSTER_IDLE: "idle",
    EffectModeMsg.LED_THRUSTER_MOVING: "moving",
}

ResponseT = TypeVar("ResponseT")


def _helipad_mode_name(mode: int) -> str:
    return HELIPAD_MODE_NAMES.get(mode, f"unknown({mode})")


def _led_thruster_mode_name(mode: int) -> str:
    return LED_THRUSTER_MODE_NAMES.get(mode, f"unknown({mode})")


################################################################################
# ROS node
################################################################################


class TelemetrixBridgeNode(rclpy.node.Node, TelemetrixCallback):
    def __init__(self) -> None:
        """
        Initialize resources.
        """
        # Initialize rclpy.node.NODE
        super().__init__(NODE_NAME)
        self.declare_parameter(PARAM_COM_PORT, DEFAULT_COM_PORT)
        self.declare_parameter(PARAM_BAUD_RATE, TelemetrixBridge.BAUD_RATE)
        self.declare_parameter(PARAM_WIFI_PORT, 0)
        self.declare_parameter(PARAM_CACHE_PATH, "")
        self.declare_parameter(PARAM_RESET_PWM_PIN, -1)
        self.declare_parameter(PARAM_PING_PERIOD_S, DEFAULT_PING_PERIOD_S)
        self.declare_parameter(PARAM_PING_TIMEOUT_S, DEFAULT_PING_TIMEOUT_S)
        self.declare_parameter(PARAM_RECONNECT_DELAY_S, DEFAULT_RECONNECT_DELAY_S)

        # Initialize members
        self._com_port: str = str(self.get_parameter(PARAM_COM_PORT).value)
        self._baud_rate: int = int(self.get_parameter(PARAM_BAUD_RATE).value)
        # Hold ownership even while the bridge reconnects
        self._serial_owner: socket.socket | None = claim_serial_port(self._com_port)
        self._wifi: WifiListener | None = None
        wifi_port: int = int(self.get_parameter(PARAM_WIFI_PORT).value)
        if wifi_port:
            try:
                self._wifi = WifiListener.configured(wifi_port)
            except (OSError, ValueError) as exc:
                self.get_logger().warning(
                    f"Using USB only, Wi-Fi listener unavailable: {exc}"
                )
        configured_cache_path: str = str(self.get_parameter(PARAM_CACHE_PATH).value)
        ping_period_s: float = float(self.get_parameter(PARAM_PING_PERIOD_S).value)
        self._ping_timeout_s: float = float(
            self.get_parameter(PARAM_PING_TIMEOUT_S).value
        )
        self._reconnect_delay_s: float = float(
            self.get_parameter(PARAM_RECONNECT_DELAY_S).value
        )
        cache_store: TelemetrixConfigStore = TelemetrixConfigStore(
            (
                TelemetrixConfigStore.default_path(self._com_port)
                if configured_cache_path == ""
                else Path(configured_cache_path)
            )
        )
        self._reset_pwm_pin: int = int(self.get_parameter(PARAM_RESET_PWM_PIN).value)
        self._config_cache: TelemetrixConfigCache = TelemetrixConfigCache(
            cache_store, reset_pwm_pin=self._reset_pwm_pin
        )
        self._config_cache.load(self.get_logger())
        self._motor_window: MotorWindow = MotorWindow()
        self._command_gate: TelemetrixCommandGate = TelemetrixCommandGate()
        self._bridge = TelemetrixBridge(
            self, self._com_port, self._baud_rate, self._wifi
        )
        self._initialized: bool = False
        self._ping_failed: bool = False
        self._connected: bool = False
        self._reconnecting: bool = False
        self._reconnect_thread: Optional[threading.Thread] = None
        self._stopping: threading.Event = threading.Event()
        self._last_uptime_ms: Optional[int] = None

        # Reliable listener QOS profile for subscribers
        qos_profile: rclpy.qos.QoSProfile = (
            rclpy.qos.QoSPresetProfiles.SYSTEM_DEFAULT.value
        )

        # Command subscription QOS profile
        cmd_qos = rclpy.qos.QoSProfile(
            depth=10,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE,
            history=rclpy.qos.QoSHistoryPolicy.KEEP_LAST,
        )

        # Publishers
        self._analog_reading_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=AnalogReadingMsg,
            topic=ANALOG_READING_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )
        self._rail_quality: rclpy.publisher.Publisher | None = None
        if self._reset_pwm_pin == 5:
            self._rail_quality = self.create_publisher(
                UInt32MultiArray,
                "rail_scan",
                qos_profile,
                event_callbacks=publisher_event_callbacks(),
            )
        self._analog_readings_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=AnalogReadingsMsg,
            topic=ANALOG_READINGS_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )
        self._cpu_fan_speed_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=CPUFanSpeedMsg,
            topic=CPU_FAN_SPEED_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )
        self._digital_reading_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=DigitalReadingMsg,
            topic=DIGITAL_READING_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )
        self._i2c_imu_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=I2CImuMsg,
            topic=IMU_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )
        self._mcu_memory_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=MCUMemoryMsg,
            topic=MCU_MEMORY_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )
        self._telemetry_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=SystemTelemetry,
            topic="mcu_telemetry",
            qos_profile=1,
            event_callbacks=publisher_event_callbacks(),
        )
        self._mcu_string_pub: rclpy.publisher.Publisher = self.create_publisher(
            msg_type=MCUStringMsg,
            topic=MCU_STRING_TOPIC,
            qos_profile=qos_profile,
            event_callbacks=publisher_event_callbacks(),
        )

        # Command topic subscriptions
        self._cpu_fan_write_sub = self.create_subscription(
            msg_type=PWMWriteCommandMsg,
            topic=CPU_FAN_WRITE_COMMAND_TOPIC,
            callback=self._on_cpu_fan_write_cmd,
            qos_profile=cmd_qos,
            event_callbacks=subscription_event_callbacks(),
        )
        self._digital_write_sub = self.create_subscription(
            msg_type=DigitalWriteCommandMsg,
            topic=DIGITAL_WRITE_COMMAND_TOPIC,
            callback=self._on_digital_write_cmd,
            qos_profile=cmd_qos,
            event_callbacks=subscription_event_callbacks(),
        )
        self._pwm_write_sub = self.create_subscription(
            msg_type=PWMWriteCommandMsg,
            topic=PWM_WRITE_COMMAND_TOPIC,
            callback=self._on_pwm_write_cmd,
            qos_profile=cmd_qos,
            event_callbacks=subscription_event_callbacks(
                matched=self._motor_match if self._reset_pwm_pin >= 0 else None
            ),
        )
        self._servo_write_sub = self.create_subscription(
            msg_type=ServoWriteCommandMsg,
            topic=SERVO_WRITE_COMMAND_TOPIC,
            callback=self._on_servo_write_cmd,
            qos_profile=cmd_qos,
            event_callbacks=subscription_event_callbacks(),
        )

        # Once the bridge is started, advertise the services
        self._analog_read_service: rclpy.service.Service = self.create_service(
            srv_type=AnalogReadSvc,
            srv_name=ANALOG_READ_SERVICE,
            callback=self._handle_analog_read,
        )
        self._cpu_fan_write_service: rclpy.service.Service = self.create_service(
            srv_type=PWMWriteSvc,
            srv_name=CPU_FAN_WRITE_SERVICE,
            callback=self._handle_cpu_fan_write,
        )
        self._digital_read_service: rclpy.service.Service = self.create_service(
            srv_type=DigitalReadSvc,
            srv_name=DIGITAL_READ_SERVICE,
            callback=self._handle_digital_read,
        )
        self._digital_write_service: rclpy.service.Service = self.create_service(
            srv_type=DigitalWriteSvc,
            srv_name=DIGITAL_WRITE_SERVICE,
            callback=self._handle_digital_write,
        )
        self._configure_effect_service: rclpy.service.Service = self.create_service(
            srv_type=ConfigureEffectSvc,
            srv_name=CONFIGURE_EFFECT_SERVICE,
            callback=self._handle_configure_effect,
        )
        self._i2c_begin_service: rclpy.service.Service = self.create_service(
            srv_type=I2CBeginSvc,
            srv_name=I2C_BEGIN_SERVICE,
            callback=self._handle_i2c_begin,
        )
        self._i2c_end_service: rclpy.service.Service = self.create_service(
            srv_type=I2CEndSvc,
            srv_name=I2C_END_SERVICE,
            callback=self._handle_i2c_end,
        )
        self._pwm_write_service: rclpy.service.Service = self.create_service(
            srv_type=PWMWriteSvc,
            srv_name=PWM_WRITE_SERVICE,
            callback=self._handle_pwm_write,
        )
        self._report_mcu_memory_service: rclpy.service.Service = self.create_service(
            srv_type=ReportMCUMemorySvc,
            srv_name=REPORT_MCU_MEMORY_SERVICE,
            callback=self._handle_report_mcu_memory,
        )
        self._servo_write_service: rclpy.service.Service = self.create_service(
            srv_type=ServoWriteSvc,
            srv_name=SERVO_WRITE_SERVICE,
            callback=self._handle_servo_write,
        )
        self._set_analog_mode_service: rclpy.service.Service = self.create_service(
            srv_type=SetAnalogModeSvc,
            srv_name=SET_ANALOG_MODE_SERVICE,
            callback=self._handle_set_analog_mode,
        )
        self._set_cpu_fan_sampling_interval_service: rclpy.service.Service = (
            self.create_service(
                srv_type=SetSamplingIntervalSvc,
                srv_name=SET_CPU_FAN_SAMPLING_INTERVAL_SERVICE,
                callback=self._handle_set_cpu_fan_sampling_interval,
            )
        )
        self._set_digital_mode_service: rclpy.service.Service = self.create_service(
            srv_type=SetDigitalModeSvc,
            srv_name=SET_DIGITAL_MODE_SERVICE,
            callback=self._handle_set_digital_mode,
        )
        self._set_effect_service: rclpy.service.Service = self.create_service(
            srv_type=SetEffectSvc,
            srv_name=SET_EFFECT_SERVICE,
            callback=self._handle_set_effect,
        )
        self._set_sampling_interval_service: rclpy.service.Service = (
            self.create_service(
                srv_type=SetSamplingIntervalSvc,
                srv_name=SET_SAMPLING_INTERVAL_SERVICE,
                callback=self._handle_set_sampling_interval,
            )
        )

        # Timers
        self._ping: Future[int] | None = None
        self._ping_due: float = 0
        self._ping_expiry: float = 0
        self._ping_period: float = ping_period_s
        self._ping_timer: rclpy.timer.Timer = self.create_timer(
            min(ping_period_s, 0.05), self._on_ping_timer
        )

        self.get_logger().info(
            "Telemetrix ROS endpoints initialized; starting bridge restoration"
        )
        self._start_reconnect_thread(reason="initialization")

    def _on_ping_timer(self) -> None:
        wifi_ready: bool = self._wifi is not None and self._wifi.poll()
        if self._reconnecting:
            return

        if wifi_ready:
            self._start_reconnect_thread(reason="paired Wi-Fi connection")
            return

        if not self._initialized:
            self._start_reconnect_thread(reason="bridge not initialized")
            return

        try:
            now: float = time.monotonic()
            if self._ping is None:
                if now >= self._ping_due:
                    self._ping = self._bridge.request_uptime()
                    self._ping_due = now + self._ping_period
                    self._ping_expiry = now + self._ping_timeout_s
                return
            if not self._ping.done() and now < self._ping_expiry:
                return
            pending, self._ping = self._ping, None
            uptime_ms: int = pending.result(timeout=0)
        except Exception as exc:
            if not self._ping_failed:
                self._ping_failed = True
                self._connected = False
                self.get_logger().error(f"Uptime ping failed: {exc!r}")
                self._start_reconnect_thread(reason="ping failure")
            return

        if not self._uptime_ok(uptime_ms):
            previous_uptime_ms: Optional[int] = self._last_uptime_ms
            self._connected = False
            self.get_logger().warning(
                f"Uptime went backwards (previous={previous_uptime_ms} ms, current={uptime_ms} ms)",
            )
            self._start_reconnect_thread(reason="uptime went backwards")
            return

        if self._ping_failed:
            self._ping_failed = False
            self._connected = True

    def _start_reconnect_thread(self, reason: str) -> None:
        if self._reconnecting or self._stopping.is_set():
            return

        self._reconnecting = True
        self._bridge.revoke_motor()
        self._command_gate.defer_commands()
        self._motor_window = MotorWindow()
        self.get_logger().info("Beginning persisted Telemetrix config replay")
        self._last_uptime_ms = None
        self._ping = None
        self._reconnect_thread = threading.Thread(
            target=self._reconnect_worker, args=(reason,), daemon=True
        )
        self._reconnect_thread.start()

    def _reconnect_worker(self, reason: str) -> None:
        try:
            self.get_logger().warning(
                f"Reconnecting Telemetrix on {self._com_port} (reason={reason})"
            )
            self._initialized = False
            try:
                self._bridge.deinitialize()
            except Exception:
                pass

            while rclpy.ok() and not self._stopping.is_set():
                bridge: Optional[TelemetrixBridge] = None
                try:
                    bridge = TelemetrixBridge(
                        self, self._com_port, self._baud_rate, self._wifi
                    )
                    ok: bool = bridge.initialize_with_retries()
                    if not ok:
                        self.get_logger().warning(
                            "Telemetrix init retries exhausted; will retry after delay"
                        )
                        try:
                            bridge.deinitialize()
                        except Exception:
                            pass
                        self._stopping.wait(self._reconnect_delay_s)
                        continue
                    if self._stopping.is_set():
                        bridge.deinitialize()
                        break

                    uptime_ms: int = bridge.ping_uptime_ms(
                        timeout_s=self._ping_timeout_s
                    )
                    if not self._uptime_ok(uptime_ms):
                        previous_uptime_ms = self._last_uptime_ms
                        self.get_logger().warning(
                            f"Uptime went backwards during reconnect (previous={previous_uptime_ms} ms, current={uptime_ms} ms)"
                        )
                        try:
                            bridge.deinitialize()
                        except Exception:
                            pass
                        self._stopping.wait(self._reconnect_delay_s)
                        continue
                    try:
                        self._config_cache.replay(bridge, self.get_logger())
                    except RuntimeError as exc:
                        self.get_logger().warning(
                            "Config replay failed; restarting reconnect loop"
                        )
                        self.get_logger().warning(f"Replay failure: {exc!r}")
                        try:
                            bridge.deinitialize()
                        except Exception:
                            pass
                        self._stopping.wait(self._reconnect_delay_s)
                        continue
                    if self._stopping.is_set():
                        bridge.deinitialize()
                        break
                    self._bridge = bridge
                    self._initialized = True
                    self._ping_failed = False
                    self._connected = True
                    applied_count, command_errors = (
                        self._command_gate.restore_complete()
                    )
                    if not command_errors:
                        self._motor_window.restored(time.time_ns())
                    self.get_logger().info(
                        "Completed persisted Telemetrix config replay; "
                        f"applied {applied_count} deferred commands"
                    )
                    for command_error in command_errors:
                        self.get_logger().error(
                            f"Deferred Telemetrix command failed: {command_error!r}"
                        )
                    self.get_logger().info("Telemetrix reconnected and config restored")
                    return
                except Exception as exc:
                    self.get_logger().warning(f"Reconnect cycle failed: {exc!r}")
                    if bridge is not None:
                        try:
                            bridge.deinitialize()
                        except Exception:
                            pass
                    self._stopping.wait(self._reconnect_delay_s)
        finally:
            if not rclpy.ok() or self._stopping.is_set():
                failed_count: int = self._command_gate.fail_deferred(
                    RuntimeError("Telemetrix bridge stopped before becoming ready")
                )
                if failed_count > 0:
                    self.get_logger().warning(
                        f"Failed {failed_count} deferred commands during shutdown"
                    )
            self._reconnecting = False

    def _submit_topic_command(self, command: Callable[[], object]) -> None:
        self._command_gate.submit(command, wait=False)

    def _submit_service_command(self, command: Callable[[], ResponseT]) -> ResponseT:
        result: object | None = self._command_gate.submit(command, wait=True)
        if result is None:
            raise RuntimeError("Telemetrix service command returned no response")
        return cast(ResponseT, result)

    def _uptime_ok(self, uptime_ms: int) -> bool:
        previous_uptime_ms: Optional[int] = self._last_uptime_ms
        if previous_uptime_ms is None:
            self._last_uptime_ms = uptime_ms
            return True
        if uptime_ms < previous_uptime_ms:
            return False
        self._last_uptime_ms = uptime_ms
        return True

    def stop(self) -> None:
        """Stop the bridge and cleanup ROS resources"""
        self._bridge.revoke_motor()
        self._stopping.set()
        # Finish admitted writes before queuing the final zero.
        self._command_gate.defer_commands()
        failed_count: int = self._command_gate.fail_deferred(
            RuntimeError("Telemetrix bridge stopped before command execution")
        )
        if failed_count > 0:
            self.get_logger().warning(
                f"Failed {failed_count} deferred commands during shutdown"
            )
        if self._initialized and self._reset_pwm_pin >= 0:
            try:
                self._bridge.pwm_write_async(self._reset_pwm_pin, 0.0).result(
                    timeout=0.1
                )
            except Exception as exc:
                self.get_logger().error(f"Shutdown zero unconfirmed: {exc!r}")
        self._initialized = False
        self._bridge.deinitialize()

        reconnect_thread: Optional[threading.Thread] = self._reconnect_thread
        if (
            reconnect_thread is not None
            and reconnect_thread is not threading.current_thread()
        ):
            reconnect_thread.join()

        self.get_logger().info("Telemetrix bridge deinitialized")

        # Destroy the node explicitly. Problems can occur when the garbage
        # collector automatically destroys the node object after ROS has
        # shut down.
        self.destroy_node()

    def destroy_node(self) -> None:
        """Destroy the node after preventing further command submissions."""
        self._bridge.revoke_motor()
        self._stopping.set()
        self._command_gate.fail_deferred(
            RuntimeError("Telemetrix bridge destroyed before command execution")
        )
        if self._wifi is not None:
            self._wifi.close()
        super().destroy_node()

    def _on_digital_write_cmd(
        self, msg: DigitalWriteCommandMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        if self._reset_pwm_pin == 5 and msg.digital_pin == 4:
            self._command_gate.submit(
                lambda: self._execute_digital_write_cmd(msg, info),
                wait=False,
                defer=False,
            )
        else:
            self._submit_topic_command(lambda: self._execute_digital_write_cmd(msg))

    def _execute_digital_write_cmd(
        self,
        msg: DigitalWriteCommandMsg,
        info: Optional[rclpy.subscription.MessageInfo] = None,
    ) -> None:
        digital_pin: int = msg.digital_pin
        if digital_pin == self._reset_pwm_pin:
            return
        digital_value: bool = msg.digital_value

        if self._reset_pwm_pin == 5 and digital_pin == 4:
            self._bridge.revoke_motor()
            # Order a real zero on the sole serial stream before D4. A stale
            # selector can withdraw, never select or rearm the other topic.
            if not self._initialized:
                return
            self._bridge.pwm_write(5, 0.0)
            if (
                not self._motor_window.select(
                    info.get("source_timestamp", 0) if info else 0, time.time_ns()
                )
                or not info
                or not writer_id(info.get("publisher_gid"))
            ):
                return
        self._config_cache.record_digital_write(digital_pin, digital_value)

        if not self._initialized:
            return

        self.get_logger().debug(
            f"[cmd] Setting digital pin {digital_pin} to {'HIGH' if digital_value else 'LOW'}"
        )

        self._bridge.digital_write(digital_pin, digital_value)

    def _motor_match(self, event: object) -> None:
        """An unmatched writer cannot leave queued duty or a live lease."""
        if getattr(event, "current_count_change", 0) < 0:
            self._bridge.revoke_motor()
            self._motor_window.restored(time.time_ns())
            if self._initialized and self._command_gate.ready:
                self._bridge.pwm_write_async(self._reset_pwm_pin, 0.0)

    def _on_pwm_write_cmd(
        self, msg: PWMWriteCommandMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        self._command_gate.submit(
            lambda: self._execute_pwm_write_cmd(msg, info),
            wait=False,
            defer=msg.digital_pin != self._reset_pwm_pin,
        )

    def _execute_pwm_write_cmd(
        self, msg: PWMWriteCommandMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        digital_pin: int = msg.digital_pin
        duty_cycle: float = msg.duty_cycle
        deadline_ns: Optional[int] = None
        if digital_pin == self._reset_pwm_pin:
            # Telemetrix scales to ten bits but the Uno motor accepts one byte.
            # Reject out-of-range requests before queueing a serial write.
            if not 0.0 <= duty_cycle < 256 / TelemetrixBridge.PWM_MAX:
                self._motor_window.restored(time.time_ns())
                duty_cycle = 0.0
            else:
                monotonic: int = time.monotonic_ns()
                deadline_ns = self._motor_window.admit(
                    duty_cycle,
                    writer_id(info.get("publisher_gid")),
                    info.get("source_timestamp", 0),
                    time.time_ns(),
                    monotonic,
                )
            if duty_cycle != 0.0 and deadline_ns is None:
                self._bridge.revoke_motor()
                return

        if digital_pin == self._reset_pwm_pin and not duty_cycle:
            self._bridge.revoke_motor()
        self._config_cache.record_pwm_write(digital_pin, duty_cycle)

        if not self._initialized:
            return

        self.get_logger().debug(
            f"[cmd] Setting PWM on pin {digital_pin} to duty cycle {duty_cycle}"
        )

        self._bridge.pwm_write_async(digital_pin, duty_cycle, deadline_ns=deadline_ns)

    def _on_servo_write_cmd(self, msg: ServoWriteCommandMsg) -> None:
        self._submit_topic_command(lambda: self._execute_servo_write_cmd(msg))

    def _execute_servo_write_cmd(self, msg: ServoWriteCommandMsg) -> None:
        digital_pin: int = msg.digital_pin
        if digital_pin == self._reset_pwm_pin:
            return
        position: float = msg.position

        self._config_cache.record_servo_write(digital_pin, position)

        if not self._initialized:
            return

        self.get_logger().debug(
            f"[cmd] Setting servo on pin {digital_pin} to position {position}"
        )

        self._bridge.servo_write(digital_pin, position)

    def _on_cpu_fan_write_cmd(self, msg: PWMWriteCommandMsg) -> None:
        self._submit_topic_command(lambda: self._execute_cpu_fan_write_cmd(msg))

    def _execute_cpu_fan_write_cmd(self, msg: PWMWriteCommandMsg) -> None:
        digital_pin: int = msg.digital_pin
        if digital_pin == self._reset_pwm_pin:
            return
        duty_cycle: float = msg.duty_cycle

        self._config_cache.record_cpu_fan_write(digital_pin, duty_cycle)

        if not self._initialized:
            return

        self.get_logger().debug(
            f"[cmd] Setting CPU fan on pin {digital_pin} to duty cycle {duty_cycle}"
        )

        self._bridge.cpu_fan_write(digital_pin, duty_cycle)

    def on_air_quality(
        self,
        timestamp: datetime,
        i2c_port: int,
        i2c_address: int,
        equivalent_co2_ppm: int,
        tvoc_ppb: int,
        air_quality_index: Optional[int],
    ) -> None:
        """Ignore air quality reports received from the MCU."""

    def on_analog_reading(
        self,
        timestamp: datetime,
        analog_pin: int,
        analog_value: float,
        reference_voltage: float,
    ) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        sample: AnalogReadingSample = AnalogReadingSample(
            analog_pin=analog_pin,
            reference_voltage=reference_voltage,
            analog_value=analog_value,
        )
        msg: AnalogReadingMsg = make_analog_reading_msg(
            RosTranslator.convert_timestamp(timestamp), sample
        )

        self._analog_reading_pub.publish(msg)

    def on_analog_readings(
        self, timestamp: datetime, readings: Sequence[AnalogReadingSample]
    ) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        msg: AnalogReadingsMsg = make_analog_readings_msg(
            RosTranslator.convert_timestamp(timestamp), readings
        )

        self._analog_readings_pub.publish(msg)

    def on_rail_scan(
        self, timestamp: datetime, received_us: int, scan: RailScan
    ) -> None:
        """Report timing and ADC extrema on demand alongside the ordinary batch."""
        pub = self._rail_quality
        if self._initialized and pub is not None and pub.get_subscription_count():
            stamp: int = round(timestamp.timestamp() * 1_000_000)
            msg = UInt32MultiArray()
            msg.data = scan.snapshot(stamp, received_us)
            pub.publish(msg)

    def on_cpu_fan_rpm(self, timestamp: datetime, digital_pin: int, rpm: int) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        msg: CPUFanSpeedMsg = CPUFanSpeedMsg()

        # Timestamp in ROS header
        header = HeaderMsg()
        header.stamp = RosTranslator.convert_timestamp(timestamp)
        header.frame_id = ""  # TODO

        msg.header = header
        msg.digital_pin = digital_pin
        msg.fan_speed_rpm = float(rpm)

        self._cpu_fan_speed_pub.publish(msg)

    def on_digital_reading(
        self, timestamp: datetime, digital_pin: int, digital_value: bool
    ) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        sample: DigitalReadingSample = DigitalReadingSample(
            digital_pin=digital_pin,
            digital_value=digital_value,
        )
        msg: DigitalReadingMsg = make_digital_reading_msg(
            RosTranslator.convert_timestamp(timestamp), sample
        )

        self._digital_reading_pub.publish(msg)

    def on_imu_6_axis(
        self,
        timestamp: datetime,
        i2c_port: int,
        i2c_address: int,
        ax: int,
        ay: int,
        az: int,
        gx: int,
        gy: int,
        gz: int,
    ) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        imu_msg: ImuMsg = ImuMsg()
        # Timestamp in ROS header
        imu_msg.header.stamp = RosTranslator.convert_timestamp(timestamp)
        imu_msg.header.frame_id = ""  # TODO

        imu_msg.angular_velocity = Vector3Msg()
        imu_msg.angular_velocity.x = gx
        imu_msg.angular_velocity.x = gy
        imu_msg.angular_velocity.x = gz

        imu_msg.linear_acceleration = Vector3Msg()
        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az

        # TODO: Covariance matrices

        i2c_imu_msg: I2CImuMsg = I2CImuMsg()
        i2c_imu_msg.i2c_device.i2c_device_type = I2CDeviceTypeMsg.MPU6050
        i2c_imu_msg.i2c_device.i2c_port = i2c_port
        i2c_imu_msg.i2c_device.i2c_address = i2c_address
        i2c_imu_msg.imu = imu_msg

        self._i2c_imu_pub.publish(i2c_imu_msg)

    def on_memory_data(
        self,
        total_ram: int,
        static_data_size: int,
        heap_size: int,
        stack_size: int,
        free_ram: int,
        free_heap: int,
        cpu_percent: Optional[int],
    ) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        msg: MCUMemoryMsg = MCUMemoryMsg()

        # Timestamp in ROS header
        header = HeaderMsg()
        header.stamp = self._get_timestamp()
        header.frame_id = ""  # TODO

        msg.header = header
        msg.total_ram = total_ram
        msg.static_data_size = static_data_size
        msg.heap_size = heap_size
        msg.stack_size = stack_size
        msg.free_ram = free_ram
        msg.free_heap = free_heap

        self._mcu_memory_pub.publish(msg)
        if 0 <= free_ram <= total_ram and total_ram > 0:
            telemetry: SystemTelemetry = SystemTelemetry()
            telemetry.header = msg.header
            telemetry.cpu_utilization = (
                float(cpu_percent) if cpu_percent is not None else math.nan
            )
            telemetry.cpu_temperature = math.nan
            telemetry.cpu_thermal_limit = math.nan
            telemetry.cpu_thermal_state = SystemTelemetry.THERMAL_UNKNOWN
            telemetry.cpu_frequency_ghz = math.nan
            telemetry.memory_total_bytes = total_ram
            telemetry.memory_free_bytes = free_ram
            telemetry.memory_used_bytes = total_ram - free_ram
            telemetry.memory_utilization = 100.0 * (total_ram - free_ram) / total_ram
            telemetry.battery_percent = math.nan
            telemetry.battery_remaining_mins = math.nan
            telemetry.system_power = math.nan
            telemetry.input_voltage = math.nan
            self._telemetry_pub.publish(telemetry)

    def on_string_data(self, data: str) -> None:
        """Implement TelemetrixCallback"""
        if not self._initialized:
            return

        msg: MCUStringMsg = MCUStringMsg()

        # Timestamp in ROS header
        header = HeaderMsg()
        header.stamp = self._get_timestamp()
        header.frame_id = ""  # TODO

        msg.header = header
        msg.message = data

        self._mcu_string_pub.publish(msg)

        # Debug logging
        self.get_logger().info(data)

    def _handle_analog_read(
        self, request: AnalogReadSvc.Request, response: AnalogReadSvc.Response
    ) -> AnalogReadSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_analog_read(request, response)
        )

    def _execute_analog_read(
        self, request: AnalogReadSvc.Request, response: AnalogReadSvc.Response
    ) -> AnalogReadSvc.Response:
        """Handle ROS 2 analog pin reads"""
        # Translate parameters
        analog_pin: int = request.analog_pin

        # Debug logging
        self.get_logger().info(f"Reading value for analog pin {analog_pin}")

        # Perform service
        result: Tuple[float, float, datetime] = self._bridge.analog_read(analog_pin)

        # Translate result
        response.stamp = RosTranslator.convert_timestamp(result[2])
        response.reference_voltage = float(result[1])
        response.analog_value = float(result[0])

        return response

    def _handle_cpu_fan_write(
        self, request: PWMWriteSvc.Request, response: PWMWriteSvc.Response
    ) -> PWMWriteSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_cpu_fan_write(request, response)
        )

    def _execute_cpu_fan_write(
        self, request: PWMWriteSvc.Request, response: PWMWriteSvc.Response
    ) -> PWMWriteSvc.Response:
        """Handle ROS 2 CPU fan PWM writes"""
        # Translate parameters
        digital_pin: int = request.digital_pin
        if digital_pin == self._reset_pwm_pin:
            return response
        duty_cycle: float = request.duty_cycle

        # Debug logging
        self.get_logger().info(
            f"Setting CPU fan on pin {digital_pin} to duty cycle {duty_cycle}"
        )

        self._config_cache.record_cpu_fan_write(digital_pin, duty_cycle)

        # Perform service
        self._bridge.cpu_fan_write(digital_pin, duty_cycle)

        return response

    def _handle_digital_read(
        self, request: DigitalReadSvc.Request, response: DigitalReadSvc.Response
    ) -> DigitalReadSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_digital_read(request, response)
        )

    def _execute_digital_read(
        self, request: DigitalReadSvc.Request, response: DigitalReadSvc.Response
    ) -> DigitalReadSvc.Response:
        """Handle ROS 2 digital pin reads"""
        # Translate parameters
        digital_pin: int = request.digital_pin

        # Debug logging
        self.get_logger().info(f"Reading value for digital pin {digital_pin}")

        # Perform service
        result: Tuple[bool, datetime] = self._bridge.digital_read(digital_pin)

        # Translate result
        response.stamp = RosTranslator.convert_timestamp(result[1])
        response.digital_value = (
            AVRConstantsMsg.HIGH if result[0] else AVRConstantsMsg.LOW
        )

        return response

    def _handle_digital_write(
        self, request: DigitalWriteSvc.Request, response: DigitalWriteSvc.Response
    ) -> DigitalWriteSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_digital_write(request, response)
        )

    def _execute_digital_write(
        self, request: DigitalWriteSvc.Request, response: DigitalWriteSvc.Response
    ) -> DigitalWriteSvc.Response:
        """Handle ROS 2 digital pin writes"""
        # Translate parameters
        digital_pin: int = request.digital_pin
        if digital_pin == self._reset_pwm_pin:
            return response
        digital_value: bool = request.digital_value == AVRConstantsMsg.HIGH

        # Debug logging
        self.get_logger().info(
            f"Setting digital pin {digital_pin} value to {'HIGH' if digital_value else 'LOW'}"
        )

        if self._reset_pwm_pin == 5 and digital_pin == 4:
            # The service has no ordered source timestamp
            return response
        self._config_cache.record_digital_write(digital_pin, digital_value)

        # Perform service
        self._bridge.digital_write(digital_pin, digital_value)

        return response

    def _handle_i2c_begin(
        self, request: I2CBeginSvc.Request, response: I2CBeginSvc.Response
    ) -> I2CBeginSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_i2c_begin(request, response)
        )

    def _execute_i2c_begin(
        self, request: I2CBeginSvc.Request, response: I2CBeginSvc.Response
    ) -> I2CBeginSvc.Response:
        """Begin I2C communication on a port and for devices"""
        # Translate parameters
        i2c_port: int = request.i2c_port
        i2c_devices: List[I2CDeviceMsg] = request.i2c_devices

        # Debug logging
        self.get_logger().info(f"Beginning I2C on port {i2c_port}")

        self._config_cache.record_i2c_begin(i2c_port)

        for i2c_device in i2c_devices:
            record_device_type: int = i2c_device.i2c_device_type
            record_address: int = i2c_device.i2c_address

            if record_device_type == I2CDeviceTypeMsg.CCS811:
                self._config_cache.record_ccs811_begin(i2c_port, record_address)
            elif record_device_type == I2CDeviceTypeMsg.MPU6050:
                self._config_cache.record_mpu6050_begin(i2c_port, record_address)

        if not self._initialized:
            self.get_logger().warning("Skipping I2C begin while disconnected")
            return response

        # Perform service for port
        self._bridge.i2c_begin(i2c_port)

        # Perform services for devices
        for i2c_device in i2c_devices:
            i2c_device_type: int = i2c_device.i2c_device_type
            i2c_address: int = i2c_device.i2c_address

            self.get_logger().info(
                f"Beginning I2C device of type {i2c_device_type} with address {hex(i2c_address)}"
            )
            if i2c_device_type == I2CDeviceTypeMsg.CCS811:
                self._bridge.i2c_ccs811_begin(i2c_port, i2c_address)
            elif i2c_device_type == I2CDeviceTypeMsg.MPU6050:
                self._bridge.i2c_mpu6050_begin(i2c_port, i2c_address)

        return response

    def _handle_i2c_end(
        self, request: I2CEndSvc.Request, response: I2CEndSvc.Response
    ) -> I2CEndSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_i2c_end(request, response)
        )

    def _execute_i2c_end(
        self, request: I2CEndSvc.Request, response: I2CEndSvc.Response
    ) -> I2CEndSvc.Response:
        """End I2C communication on a port and for devices"""
        # Translate parameters
        i2c_port: int = request.i2c_port
        i2c_devices: List[I2CDeviceMsg] = request.i2c_devices

        # Debug logging
        self.get_logger().info(f"Ending I2C on port {i2c_port}")

        for i2c_device in i2c_devices:
            record_device_type: int = i2c_device.i2c_device_type
            record_address: int = i2c_device.i2c_address

            if record_device_type == I2CDeviceTypeMsg.CCS811:
                self._config_cache.record_ccs811_end(i2c_port, record_address)
            elif record_device_type == I2CDeviceTypeMsg.MPU6050:
                self._config_cache.record_mpu6050_end(i2c_port, record_address)

        if not self._initialized:
            self.get_logger().warning("Skipping I2C end while disconnected")
            return response

        # Perform services for devices
        for i2c_device in i2c_devices:
            i2c_device_type: int = i2c_device.i2c_device_type
            i2c_address: int = i2c_device.i2c_address

            self.get_logger().info(
                f"Ending I2C device of type {i2c_device_type} with address {hex(i2c_address)}"
            )
            if i2c_device_type == I2CDeviceTypeMsg.CCS811:
                self._bridge.i2c_ccs811_end(i2c_port, i2c_address)
            elif i2c_device_type == I2CDeviceTypeMsg.MPU6050:
                self._bridge.i2c_mpu6050_end(i2c_port, i2c_address)

        return response

    def _handle_pwm_write(
        self, request: PWMWriteSvc.Request, response: PWMWriteSvc.Response
    ) -> PWMWriteSvc.Response:
        if request.digital_pin == self._reset_pwm_pin and request.duty_cycle != 0.0:
            self.get_logger().warning("Motor PWM requires a fresh command topic")
            return response
        return self._submit_service_command(
            lambda: self._execute_pwm_write(request, response)
        )

    def _execute_pwm_write(
        self, request: PWMWriteSvc.Request, response: PWMWriteSvc.Response
    ) -> PWMWriteSvc.Response:
        """Handle ROS 2 PWM pin writes"""
        # Translate parameters
        digital_pin: int = request.digital_pin
        duty_cycle: float = request.duty_cycle
        if digital_pin == self._reset_pwm_pin:
            self._motor_window.restored(time.time_ns())

        # Debug logging
        self.get_logger().info(
            f"Setting PWM on pin {digital_pin} to duty cycle {duty_cycle}"
        )

        if digital_pin == self._reset_pwm_pin and not duty_cycle:
            self._bridge.revoke_motor()
        self._config_cache.record_pwm_write(digital_pin, duty_cycle)

        # Perform service
        self._bridge.pwm_write(digital_pin, duty_cycle)

        return response

    def _handle_configure_effect(
        self,
        request: ConfigureEffectSvc.Request,
        response: ConfigureEffectSvc.Response,
    ) -> ConfigureEffectSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_configure_effect(request, response)
        )

    def _execute_configure_effect(
        self,
        request: ConfigureEffectSvc.Request,
        response: ConfigureEffectSvc.Response,
    ) -> ConfigureEffectSvc.Response:
        """Handle ROS 2 effect configuration requests."""
        effect_kind: int = request.effect_kind
        analog_pins: List[int] = request.analog_pins
        digital_pins: List[int] = request.digital_pins
        pwm_pins: List[int] = request.pwm_pins
        if self._reset_pwm_pin in pwm_pins or self._reset_pwm_pin in digital_pins:
            return response

        if effect_kind not in (EffectKindMsg.HELIPAD, EffectKindMsg.LED_THRUSTER):
            self.get_logger().warning(
                "Unsupported effect kind for configure_effect "
                f"({effect_kind}), ignoring request"
            )
            return response

        if effect_kind == EffectKindMsg.HELIPAD:
            if len(analog_pins) < 1 or len(pwm_pins) < 2:
                self.get_logger().error(
                    "Invalid HELIPAD configuration, expected analog_pins[1] and "
                    "pwm_pins[2]"
                )
                return response

            ir_pin: int = int(analog_pins[0])
            led_pair_a_pin: int = int(pwm_pins[0])
            led_pair_b_pin: int = int(pwm_pins[1])

            self.get_logger().info(
                "Attaching helipad on "
                f"A{ir_pin}, D{led_pair_a_pin}, D{led_pair_b_pin}"
            )

            self._config_cache.record_helipad_attach(
                ir_pin, led_pair_a_pin, led_pair_b_pin
            )

            if not self._initialized:
                self.get_logger().warning("Skipping helipad attach while disconnected")
                return response

            self._bridge.configure_effect(
                effect_kind=effect_kind,
                instance_id=request.instance_id,
                analog_pins=[ir_pin],
                digital_pins=[],
                pwm_pins=[led_pair_a_pin, led_pair_b_pin],
                config_values=[],
            )

            return response

        if len(analog_pins) != 0 or len(digital_pins) != 0 or len(pwm_pins) != 1:
            self.get_logger().error(
                "Invalid LED_THRUSTER configuration, expected "
                "analog_pins=[], digital_pins=[], pwm_pins=[led_pin]"
            )
            return response

        led_pin: int = int(pwm_pins[0])

        self.get_logger().info(f"Attaching LED thruster on D{led_pin}")

        self._config_cache.record_led_thruster_attach(request.instance_id, led_pin)

        if not self._initialized:
            self.get_logger().warning("Skipping LED thruster attach while disconnected")
            return response

        self._bridge.configure_effect(
            effect_kind=effect_kind,
            instance_id=request.instance_id,
            analog_pins=[],
            digital_pins=[],
            pwm_pins=[led_pin],
            config_values=[],
        )

        return response

    def _handle_report_mcu_memory(
        self, request: ReportMCUMemorySvc.Request, response: ReportMCUMemorySvc.Response
    ) -> ReportMCUMemorySvc.Response:
        return self._submit_service_command(
            lambda: self._execute_report_mcu_memory(request, response)
        )

    def _execute_report_mcu_memory(
        self, request: ReportMCUMemorySvc.Request, response: ReportMCUMemorySvc.Response
    ) -> ReportMCUMemorySvc.Response:
        """Handle request to enable/disable MCU memory reporting"""
        # Translate parameters
        reporting_period_ms: int = request.reporting_period_ms

        # Debug logging
        if reporting_period_ms != 0:
            self.get_logger().info(f"Reporting MCU memory at {reporting_period_ms}ms")
        else:
            self.get_logger().info("Disabling MCU memory reporting")

        self._config_cache.record_memory_reporting_interval(reporting_period_ms)

        if not self._initialized:
            self.get_logger().warning(
                "Skipping MCU memory reporting change while disconnected"
            )
            return response

        # Perform service
        self._bridge.set_memory_reporting_interval(reporting_period_ms)

        return response

    def _handle_servo_write(
        self, request: ServoWriteSvc.Request, response: ServoWriteSvc.Response
    ) -> ServoWriteSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_servo_write(request, response)
        )

    def _execute_servo_write(
        self, request: ServoWriteSvc.Request, response: ServoWriteSvc.Response
    ) -> ServoWriteSvc.Response:
        """Handle ROS 2 servo pin writes"""
        # Translate parameters
        digital_pin: int = request.digital_pin
        if digital_pin == self._reset_pwm_pin:
            return response
        position: float = request.position

        # Debug logging
        self.get_logger().info(
            f"Setting servo on pin {digital_pin} to position {position}"
        )

        self._config_cache.record_servo_write(digital_pin, position)

        # Perform service
        self._bridge.servo_write(digital_pin, position)

        return response

    def _handle_set_analog_mode(
        self, request: SetAnalogModeSvc.Request, response: SetAnalogModeSvc.Response
    ) -> SetAnalogModeSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_set_analog_mode(request, response)
        )

    def _execute_set_analog_mode(
        self, request: SetAnalogModeSvc.Request, response: SetAnalogModeSvc.Response
    ) -> SetAnalogModeSvc.Response:
        """Handle ROS 2 analog pin mode changes"""
        # Translate parameters
        analog_pin: int = request.analog_pin
        analog_mode: AnalogMode

        try:
            analog_mode = RosTranslator.analog_mode_to_telemetrix(request.analog_mode)
        except KeyError:
            self.get_logger().error(
                f"Invalid analog mode ({request.analog_mode}), disabling pin"
            )
            analog_mode = AnalogMode.DISABLED

        # Debug logging
        self.get_logger().info(f"Setting analog pin {analog_pin} to mode {analog_mode}")

        self._config_cache.record_analog_mode(analog_pin, analog_mode)

        if not self._initialized:
            self.get_logger().warning("Skipping analog mode change while disconnected")
            return response

        # Perform service
        self._bridge.set_analog_mode(analog_pin, analog_mode)

        return response

    def _handle_set_cpu_fan_sampling_interval(
        self,
        request: SetSamplingIntervalSvc.Request,
        response: SetSamplingIntervalSvc.Response,
    ) -> SetSamplingIntervalSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_set_cpu_fan_sampling_interval(request, response)
        )

    def _execute_set_cpu_fan_sampling_interval(
        self,
        request: SetSamplingIntervalSvc.Request,
        response: SetSamplingIntervalSvc.Response,
    ) -> SetSamplingIntervalSvc.Response:
        """Handle ROS 2 CPU fan sampling interval changes"""
        # Translate parameters
        sampling_interval_ms: int = request.sampling_interval_ms

        # Debug logging
        self.get_logger().info(
            f"Setting CPU fan sampling interval to {sampling_interval_ms} ms"
        )

        self._config_cache.record_cpu_fan_sampling_interval(sampling_interval_ms)

        if not self._initialized:
            self.get_logger().warning(
                "Skipping CPU fan sampling interval change while disconnected"
            )
            return response

        # Perform service
        self._bridge.set_cpu_fan_sampling_interval(sampling_interval_ms)

        return response

    def _handle_set_digital_mode(
        self, request: SetDigitalModeSvc.Request, response: SetDigitalModeSvc.Response
    ) -> SetDigitalModeSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_set_digital_mode(request, response)
        )

    def _execute_set_digital_mode(
        self, request: SetDigitalModeSvc.Request, response: SetDigitalModeSvc.Response
    ) -> SetDigitalModeSvc.Response:
        """Handle ROS 2 digital pin mode changes"""
        # Translate parameters
        digital_pin: int = request.digital_pin
        digital_mode: DigitalMode

        try:
            digital_mode = RosTranslator.digital_mode_to_telemetrix(
                request.digital_mode
            )
        except KeyError:
            self.get_logger().error(
                f"Invalid digital mode ({request.digital_mode}), disabling pin"
            )
            digital_mode = DigitalMode.DISABLED

        # Debug logging
        self.get_logger().info(
            f"Setting digital pin {digital_pin} to mode {digital_mode}"
        )

        if digital_pin == self._reset_pwm_pin and digital_mode != DigitalMode.PWM:
            return response
        self._config_cache.record_digital_mode(digital_pin, digital_mode)

        if not self._initialized:
            self.get_logger().warning("Skipping digital mode change while disconnected")
            return response

        # Perform service
        self._bridge.set_digital_mode(digital_pin, digital_mode)

        return response

    def _handle_set_effect(
        self,
        request: SetEffectSvc.Request,
        response: SetEffectSvc.Response,
    ) -> SetEffectSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_set_effect(request, response)
        )

    def _execute_set_effect(
        self,
        request: SetEffectSvc.Request,
        response: SetEffectSvc.Response,
    ) -> SetEffectSvc.Response:
        """Handle ROS 2 effect mode changes."""
        effect_kind: int = request.effect_kind

        if effect_kind == EffectKindMsg.HELIPAD:
            mode: int = request.mode

            if mode not in (
                EffectModeMsg.HELIPAD_DISABLED,
                EffectModeMsg.HELIPAD_GUIDANCE,
                EffectModeMsg.HELIPAD_LANDED,
            ):
                self.get_logger().error(
                    f"Invalid helipad mode ({mode}), defaulting to disabled"
                )
                mode = EffectModeMsg.HELIPAD_DISABLED

            self.get_logger().info(
                f"Setting helipad mode to {_helipad_mode_name(mode)}"
            )

            self._config_cache.record_helipad_mode(mode)

            if not self._initialized:
                self.get_logger().warning(
                    "Skipping helipad mode change while disconnected"
                )
                return response

            self._bridge.set_effect(
                effect_kind=effect_kind,
                instance_id=request.instance_id,
                mode=mode,
                values=[],
            )

            return response

        if effect_kind == EffectKindMsg.LED_THRUSTER:
            mode = request.mode

            if mode not in (
                EffectModeMsg.LED_THRUSTER_DISABLED,
                EffectModeMsg.LED_THRUSTER_IDLE,
                EffectModeMsg.LED_THRUSTER_MOVING,
            ):
                self.get_logger().error(
                    f"Invalid LED_THRUSTER mode ({mode}), defaulting to disabled"
                )
                mode = EffectModeMsg.LED_THRUSTER_DISABLED

            self.get_logger().info(
                f"Setting LED thruster mode to {_led_thruster_mode_name(mode)}"
            )

            self._config_cache.record_led_thruster_state(mode)

            if not self._initialized:
                self.get_logger().warning(
                    "Skipping LED thruster mode change while disconnected"
                )
                return response

            self._bridge.set_effect(
                effect_kind=effect_kind,
                instance_id=request.instance_id,
                mode=mode,
                values=[],
            )

            return response

        if effect_kind not in (EffectKindMsg.HELIPAD, EffectKindMsg.LED_THRUSTER):
            self.get_logger().warning(
                f"Unsupported effect kind for set_effect ({effect_kind})"
            )
            return response

        return response

    def _handle_set_sampling_interval(
        self,
        request: SetSamplingIntervalSvc.Request,
        response: SetSamplingIntervalSvc.Response,
    ) -> SetSamplingIntervalSvc.Response:
        return self._submit_service_command(
            lambda: self._execute_set_sampling_interval(request, response)
        )

    def _execute_set_sampling_interval(
        self,
        request: SetSamplingIntervalSvc.Request,
        response: SetSamplingIntervalSvc.Response,
    ) -> SetSamplingIntervalSvc.Response:
        """Handle ROS 2 sampling interval changes"""
        # Translate parameters
        sampling_interval_ms: int = request.sampling_interval_ms

        # Debug logging
        self.get_logger().info(
            f"Setting sampling interval to {sampling_interval_ms} ms"
        )

        self._config_cache.record_sampling_interval(sampling_interval_ms)

        if not self._initialized:
            self.get_logger().warning(
                "Skipping sampling interval change while disconnected"
            )
            return response

        # Perform service
        self._bridge.set_sampling_interval(sampling_interval_ms)

        return response

    def _get_timestamp(self) -> TimeMsg:
        return self.get_clock().now().to_msg()
