################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Install lightweight ROS and launch stubs for non-ROS test environments."""

from __future__ import annotations

import importlib
import sys
from pathlib import Path
from types import ModuleType
from types import SimpleNamespace
from typing import Any


def install_test_stubs() -> None:
    """Install test-only stand-ins for ROS packages that may be absent."""

    _install_ament_index_python_stub()
    _install_builtin_interfaces_stub()
    _install_geometry_msgs_stub()
    _install_sensor_msgs_stub()
    _install_std_msgs_stub()
    _install_std_srvs_stub()
    _install_oasis_msgs_stub()
    _install_launch_stub()
    _install_launch_ros_stub()
    _install_rclpy_stub()


def _module_exists(module_name: str) -> bool:
    try:
        importlib.import_module(module_name)
    except ModuleNotFoundError:
        return False

    return True


def _register_module(module_name: str, module: ModuleType) -> None:
    sys.modules[module_name] = module


def _set_module_attr(module: ModuleType, name: str, value: Any) -> None:
    setattr(module, name, value)


def _make_package(module_name: str) -> ModuleType:
    module: ModuleType = ModuleType(module_name)
    module.__path__ = []
    return module


class _Time:
    def __init__(self, sec: int = 0, nanosec: int = 0) -> None:
        self.sec: int = sec
        self.nanosec: int = nanosec


class _Header:
    def __init__(self) -> None:
        self.stamp: _Time = _Time()
        self.frame_id: str = ""


class _Bool:
    def __init__(self) -> None:
        self.data: bool = False


class _Float32:
    def __init__(self, data: float = 0.0) -> None:
        self.data: float = data


class _String:
    def __init__(self, data: str = "") -> None:
        self.data: str = data


class _Message:
    def __init__(self, **kwargs: Any) -> None:
        for name, value in kwargs.items():
            setattr(self, name, value)


class _ServiceType:
    class Request(_Message):
        pass

    class Response(_Message):
        pass


class _AVRConstants:
    ANALOG_DISABLED: int = 0
    ANALOG_INPUT: int = 1

    DIGITAL_DISABLED: int = 0
    DIGITAL_INPUT: int = 1
    DIGITAL_INPUT_PULLUP: int = 2
    DIGITAL_OUTPUT: int = 3
    DIGITAL_PWM: int = 4
    DIGITAL_SERVO: int = 5
    DIGITAL_CPU_FAN_PWM: int = 6
    DIGITAL_CPU_FAN_TACHOMETER: int = 7

    LOW: int = 0
    HIGH: int = 1


class _AnalogReading:
    def __init__(self) -> None:
        self.analog_pin: int = 0
        self.analog_value: float = 0.0


class _AnalogReadings:
    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.readings: list[_AnalogReading] = []


class _DigitalReading:
    def __init__(self) -> None:
        self.digital_pin: int = 0
        self.digital_value: int = 0


class _DigitalWriteCommand:
    def __init__(self) -> None:
        self.digital_pin: int = 0
        self.digital_value: int = 0


class _DigitalButton:
    def __init__(self) -> None:
        self.name: str = ""
        self.pressed: bool = False


class _AnalogButton:
    def __init__(self) -> None:
        self.name: str = ""
        self.magnitude: float = 0.0


class _AnalogStick:
    def __init__(self) -> None:
        self.name: str = ""
        self.x: float = 0.0
        self.y: float = 0.0


class _BoundingBox:
    def __init__(self) -> None:
        self.x_center: float = 0.0
        self.y_center: float = 0.0
        self.width: float = 0.0
        self.height: float = 0.0


class _CameraScene:
    def __init__(self) -> None:
        import time

        self.header = _Header()
        self.header.stamp.sec, self.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        self.bounding_boxes: list[_BoundingBox] = []


class _PeripheralConstants:
    TYPE_JOYSTICK: int = 1


class _PeripheralInfo:
    vendor_id: int = 0
    product_id: int = 0
    name: str = ""

    def __init__(self) -> None:
        self.address: str = ""
        self.type: int = 0


class _PeripheralInput:
    name: str = ""
    controller_profile: str = ""

    def __init__(self) -> None:
        import time

        self.header = _Header()
        self.header.stamp.sec, self.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        self.address: str = ""
        self.digital_buttons: list[_DigitalButton] = []
        self.analog_buttons: list[_AnalogButton] = []
        self.analog_sticks: list[_AnalogStick] = []


class _PeripheralScan:
    def __init__(self) -> None:
        self.header = _Header()
        self.peripherals: list[_PeripheralInfo] = []


class _PWMWriteCommand:
    def __init__(self) -> None:
        self.digital_pin: int = 0
        self.pwm_value: float = 0.0


class _EffectKind:
    HELIPAD: int = 1
    LED_THRUSTER: int = 2


class _EffectMode:
    HELIPAD_DISABLED: int = 1
    HELIPAD_GUIDANCE: int = 2
    HELIPAD_LANDED: int = 3
    LED_THRUSTER_DISABLED: int = 4
    LED_THRUSTER_IDLE: int = 5
    LED_THRUSTER_MOVING: int = 6


class _RailUncertainty:
    def __init__(self) -> None:
        self.header: _Header = _Header()


class _ConductorState:
    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.supply_voltage: float = 0.0
        self.supply_voltage_stddev: float = 0.0
        self.motor_voltage: float = 0.0
        self.motor_voltage_stddev: float = 0.0
        self.duty_cycle: float = 0.0
        self.motor_current: float = 0.0
        self.motor_ff1_count: int = 0
        self.motor_ff2_count: int = 0
        self.cpu_fan_speed_rpm: float = 0.0
        self.total_ram: int = 0
        self.ram_utilization: float = 0.0


class _PowerMeter:
    contract = 3
    epoch_ns = 1
    words_present = True
    sequence = 1
    verified_scan = 0
    filter_length = 3
    filter_count = 1
    filtered = True
    voltage_current_word = 0
    fault_word = 0
    range_amperes = 30
    STATUS_OK: int = 0
    STATUS_STALE: int = 1
    STATUS_DISCONNECTED: int = 2
    STATUS_ERROR: int = 3

    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.overcurrent: bool = False
        self.current: float = 0.0
        self.power: float = 0.0
        self.voltage: float = 0.0
        self.status: int = self.STATUS_OK


class _MCUMemory:
    def __init__(self) -> None:
        self.total_ram: int = 0
        self.ram_utilization: float = 0.0


class _SerialDevice:
    def __init__(self) -> None:
        self.device: str = ""
        self.name: str = ""
        self.description: str = ""
        self.hardware_id: str = ""
        self.usb_device: list[_UsbDevice] = []


class _SerialDeviceScan:
    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.serial_devices: list[_SerialDevice] = []


class _UsbDevice:
    def __init__(self) -> None:
        self.vendor_id: int = 0
        self.product_id: int = 0
        self.serial_number: str = ""
        self.location: str = ""
        self.manufacturer: str = ""
        self.product: str = ""


class _Vector3:
    def __init__(self) -> None:
        self.x: float = 0.0
        self.y: float = 0.0
        self.z: float = 0.0


class _Quaternion:
    def __init__(self) -> None:
        self.x: float = 0.0
        self.y: float = 0.0
        self.z: float = 0.0
        self.w: float = 1.0


class _Imu:
    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.orientation: _Quaternion = _Quaternion()
        self.orientation_covariance: list[float] = [0.0] * 9
        self.angular_velocity: _Vector3 = _Vector3()
        self.angular_velocity_covariance: list[float] = [0.0] * 9
        self.linear_acceleration: _Vector3 = _Vector3()
        self.linear_acceleration_covariance: list[float] = [0.0] * 9


class _BatteryState:
    POWER_SUPPLY_STATUS_UNKNOWN: int = 0
    POWER_SUPPLY_STATUS_CHARGING: int = 1
    POWER_SUPPLY_STATUS_DISCHARGING: int = 2
    POWER_SUPPLY_STATUS_NOT_CHARGING: int = 3
    POWER_SUPPLY_STATUS_FULL: int = 4

    POWER_SUPPLY_HEALTH_UNKNOWN: int = 0
    POWER_SUPPLY_HEALTH_GOOD: int = 1
    POWER_SUPPLY_HEALTH_OVERHEAT: int = 2
    POWER_SUPPLY_HEALTH_DEAD: int = 3
    POWER_SUPPLY_HEALTH_OVERVOLTAGE: int = 4
    POWER_SUPPLY_HEALTH_UNSPEC_FAILURE: int = 5
    POWER_SUPPLY_HEALTH_COLD: int = 6
    POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE: int = 7
    POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE: int = 8

    POWER_SUPPLY_TECHNOLOGY_UNKNOWN: int = 0
    POWER_SUPPLY_TECHNOLOGY_NIMH: int = 1
    POWER_SUPPLY_TECHNOLOGY_LION: int = 2
    POWER_SUPPLY_TECHNOLOGY_LIPO: int = 3
    POWER_SUPPLY_TECHNOLOGY_LIFE: int = 4
    POWER_SUPPLY_TECHNOLOGY_NICD: int = 5
    POWER_SUPPLY_TECHNOLOGY_LIMN: int = 6

    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.voltage: float = 0.0
        self.temperature: float = 0.0
        self.current: float = 0.0
        self.charge: float = 0.0
        self.capacity: float = 0.0
        self.design_capacity: float = 0.0
        self.percentage: float = 0.0
        self.power_supply_status: int = self.POWER_SUPPLY_STATUS_UNKNOWN
        self.power_supply_health: int = self.POWER_SUPPLY_HEALTH_UNKNOWN
        self.power_supply_technology: int = self.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        self.present: bool = False
        self.cell_voltage: list[float] = []
        self.cell_temperature: list[float] = []
        self.location: str = ""
        self.serial_number: str = ""


class _Twist:
    def __init__(self) -> None:
        self.linear: _Vector3 = _Vector3()
        self.angular: _Vector3 = _Vector3()


class _TwistWithCovariance:
    def __init__(self) -> None:
        self.twist: _Twist = _Twist()
        self.covariance: list[float] = [0.0] * 36


class _TwistWithCovarianceStamped:
    def __init__(self) -> None:
        self.header: _Header = _Header()
        self.twist: _TwistWithCovariance = _TwistWithCovariance()


class _UPSStatus:
    def __init__(
        self,
        manufacturer: str = "",
        model: str = "",
        serial_number: str = "",
        input_voltage: float = 0.0,
        output_voltage: float = 0.0,
        battery_voltage: float = 0.0,
        battery_current: float = 0.0,
        battery_temperature: float = 0.0,
        battery_charge: int = 0,
        battery_runtime: int = 0,
        load: float = 0.0,
        load_total: float = 0.0,
        status: str = "",
        battery_type: str = "",
    ) -> None:
        self.manufacturer: str = manufacturer
        self.model: str = model
        self.serial_number: str = serial_number
        self.input_voltage: float = input_voltage
        self.output_voltage: float = output_voltage
        self.battery_voltage: float = battery_voltage
        self.battery_current: float = battery_current
        self.battery_temperature: float = battery_temperature
        self.battery_charge: int = battery_charge
        self.battery_runtime: int = battery_runtime
        self.load: float = load
        self.load_total: float = load_total
        self.status: str = status
        self.battery_type: str = battery_type


class _UPSCommand:
    class Request:
        def __init__(self) -> None:
            self.command: str = ""
            self.delay: float = 0.0

    class Response:
        pass


class _SetAnalogMode:
    class Request:
        def __init__(self) -> None:
            self.analog_pin: int = 0
            self.analog_mode: int = 0

    class Response:
        pass


class _SetDigitalMode:
    class Request:
        def __init__(self) -> None:
            self.digital_pin: int = 0
            self.digital_mode: int = 0

    class Response:
        pass


class _ConfigureEffect:
    class Request:
        def __init__(self) -> None:
            self.effect_kind: int = 0
            self.pin_pair_a: int = 0
            self.pin_pair_b: int = 0

    class Response:
        pass


class _SetEffect:
    class Request:
        def __init__(self) -> None:
            self.effect_kind: int = 0
            self.effect_mode: int = 0

    class Response:
        def __init__(self) -> None:
            self.success: bool = True


class _SetSamplingInterval:
    class Request:
        def __init__(self) -> None:
            self.sampling_interval_ms: int = 0

    class Response:
        pass


class _ReportMCUMemory:
    class Request:
        def __init__(self) -> None:
            self.reporting_period_ms: int = 0

    class Response:
        pass


class _CaptureInput:
    class Request:
        def __init__(self) -> None:
            self.capture: int = 0
            self.peripheral_address: str = ""
            self.controller_profile: str = ""

    class Response:
        pass


class _GetMACAddress:
    class Request:
        def __init__(self) -> None:
            self.hostname: str = ""

    class Response:
        def __init__(self) -> None:
            self.mac_address: str = ""


class _WoLCommand:
    class Request:
        def __init__(self) -> None:
            self.mac_address: str = ""

    class Response:
        pass


class _Future:
    def done(self) -> bool:
        return True

    def result(self) -> object:
        return object()

    def exception(self) -> None:
        return None


class _Client:
    def __init__(self, *_: Any, **__: Any) -> None:
        pass

    def call_async(self, request: object) -> _Future:
        del request
        return _Future()


class _Publisher:
    def __init__(
        self,
        *_: Any,
        topic: str = "",
        qos_profile: Any = None,
        msg_type: type[Any] | None = None,
        event_callbacks: Any = None,
        **__: Any,
    ) -> None:
        self.topic: str = topic
        self.qos_profile: Any = qos_profile
        self.msg_type: type[Any] | None = msg_type
        self.event_callbacks: Any = event_callbacks
        self.messages: list[Any] = []

    def publish(self, message: Any) -> None:
        self.messages.append(message)


class _Subscription:
    def get_publisher_count(self) -> int:
        return 1

    def __init__(
        self,
        *_: Any,
        topic: str = "",
        callback: Any = None,
        qos_profile: Any = None,
        event_callbacks: Any = None,
        **__: Any,
    ) -> None:
        self.topic: str = topic
        self.callback: Any = callback
        self.qos_profile: Any = qos_profile
        self.event_callbacks: Any = event_callbacks


class _EventCallbacks:
    def __init__(self, *, use_default_callbacks: bool = True, **callbacks: Any) -> None:
        self.use_default_callbacks: bool = use_default_callbacks
        for name, callback in callbacks.items():
            setattr(self, name, callback)


class _Service:
    def __init__(
        self,
        srv_type: type[Any] | None = None,
        srv_name: str = "",
        callback: Any = None,
    ) -> None:
        self.srv_type: type[Any] | None = srv_type
        self.srv_name: str = srv_name
        self.callback: Any = callback


class _Timer:
    def __init__(self, period_sec: float, callback: Any) -> None:
        self.period_sec: float = period_sec
        self.callback: Any = callback


class _Parameter:
    def __init__(self, value: Any) -> None:
        self.value: Any = value


class _Logger:
    def __init__(self) -> None:
        self.messages: list[tuple[str, str]] = []

    def set_level(self, level: int) -> None:
        del level
        return None

    def debug(self, message: str) -> None:
        self.messages.append(("debug", message))

    def info(self, message: str) -> None:
        self.messages.append(("info", message))

    def warning(self, message: str) -> None:
        self.messages.append(("warning", message))

    def error(self, message: str) -> None:
        self.messages.append(("error", message))


class _ClockNow:
    def __init__(self) -> None:
        import time

        self.nanoseconds: int = time.time_ns()

    def to_msg(self) -> _Time:
        return _Time(*divmod(self.nanoseconds, 10**9))


class _Clock:
    def now(self) -> _ClockNow:
        return _ClockNow()


class _Node:
    def __init__(self, name: str) -> None:
        self._name: str = name
        self._parameters: dict[str, _Parameter] = {}
        self._logger: _Logger = _Logger()
        self.publishers: list[_Publisher] = []
        self.subscriptions: list[_Subscription] = []

    def declare_parameter(self, name: str, default_value: Any) -> _Parameter:
        parameter: _Parameter = _Parameter(default_value)
        self._parameters[name] = parameter
        return parameter

    def get_parameter(self, name: str) -> _Parameter:
        return self._parameters[name]

    def create_publisher(
        self,
        msg_type: type[Any],
        topic: str,
        qos_profile: Any,
        *,
        event_callbacks: Any = None,
    ) -> _Publisher:
        publisher: _Publisher = _Publisher(
            topic=topic,
            qos_profile=qos_profile,
            msg_type=msg_type,
            event_callbacks=event_callbacks,
        )
        self.publishers.append(publisher)
        return publisher

    def create_subscription(
        self,
        msg_type: type[Any],
        topic: str,
        callback: Any,
        qos_profile: Any,
        *,
        event_callbacks: Any = None,
    ) -> _Subscription:
        del msg_type
        subscription: _Subscription = _Subscription(
            topic=topic,
            callback=callback,
            qos_profile=qos_profile,
            event_callbacks=event_callbacks,
        )
        self.subscriptions.append(subscription)
        return subscription

    def create_service(
        self,
        srv_type: type[Any],
        srv_name: str,
        callback: Any,
    ) -> _Service:
        return _Service(
            srv_type=srv_type,
            srv_name=srv_name,
            callback=callback,
        )

    def create_client(
        self,
        srv_type: type[Any],
        srv_name: str,
    ) -> _Client:
        del srv_type, srv_name
        return _Client()

    def create_timer(self, period_sec: float, callback: Any) -> _Timer:
        return _Timer(period_sec, callback)

    def destroy_node(self) -> None:
        return None

    def get_logger(self) -> _Logger:
        return self._logger

    def get_clock(self) -> _Clock:
        return _Clock()


class _QoSProfile:
    def __init__(
        self,
        *_: Any,
        history: Any = None,
        depth: int | None = None,
        reliability: Any = None,
        durability: Any = None,
        **__: Any,
    ) -> None:
        self.history: Any = history
        self.depth: int | None = depth
        self.reliability: Any = reliability
        self.durability: Any = durability


class _PresetProfile:
    def __init__(self) -> None:
        self.value: _QoSProfile = _QoSProfile()


class _QoSPresetProfiles:
    SENSOR_DATA: _PresetProfile = _PresetProfile()
    SYSTEM_DEFAULT: _PresetProfile = _PresetProfile()


class _QoSReliabilityPolicy:
    RELIABLE: int = 1
    BEST_EFFORT: int = 2


class _QoSHistoryPolicy:
    KEEP_LAST: int = 1
    KEEP_ALL: int = 2


class _QoSDurabilityPolicy:
    VOLATILE: int = 1
    TRANSIENT_LOCAL: int = 2


class _LoggingSeverity:
    DEBUG: int = 10


class _TimeHandle:
    pass


class _LaunchDescription:
    def __init__(self) -> None:
        self.actions: list[Any] = []

    def add_action(self, action: Any) -> None:
        self.actions.append(action)


class _LaunchContext:
    pass


class _Substitution:
    def __init__(self, *values: Any) -> None:
        self.values: tuple[Any, ...] = values


class _LaunchNode:
    def __init__(self, **kwargs: Any) -> None:
        self.kwargs: dict[str, Any] = kwargs


class _ComposableNode:
    def __init__(self, **kwargs: Any) -> None:
        self.kwargs: dict[str, Any] = kwargs
        self.node_namespace: list[str] | None = _as_substitutions(
            kwargs.get("namespace")
        )
        self.node_name: list[str] | None = _as_substitutions(kwargs.get("name"))
        self.remappings: list[tuple[list[str], list[str]]] | None = None
        raw_remappings: Any = kwargs.get("remappings")
        if raw_remappings is not None:
            self.remappings = [
                (_as_substitutions(source) or [], _as_substitutions(destination) or [])
                for source, destination in raw_remappings
            ]


def _as_substitutions(value: Any) -> list[str] | None:
    if value is None:
        return None
    if isinstance(value, list):
        return value
    return [str(value)]


def _perform_substitutions(context: _LaunchContext, substitutions: list[str]) -> str:
    del context
    return "".join(str(substitution) for substitution in substitutions)


def _get_package_share_directory(package_name: str) -> str:
    repository_root: Path = Path(__file__).resolve().parents[2]
    return str(repository_root / package_name)


def _install_ament_index_python_stub() -> None:
    if _module_exists("ament_index_python"):
        return

    ament_index_module: ModuleType = ModuleType("ament_index_python")
    _set_module_attr(
        ament_index_module,
        "get_package_share_directory",
        _get_package_share_directory,
    )
    _register_module("ament_index_python", ament_index_module)


def _install_builtin_interfaces_stub() -> None:
    if _module_exists("builtin_interfaces.msg"):
        return

    builtin_interfaces_module: ModuleType = _make_package("builtin_interfaces")
    builtin_interfaces_msg_module: ModuleType = ModuleType("builtin_interfaces.msg")
    _set_module_attr(builtin_interfaces_msg_module, "Time", _Time)
    _set_module_attr(builtin_interfaces_module, "msg", builtin_interfaces_msg_module)
    _register_module("builtin_interfaces", builtin_interfaces_module)
    _register_module("builtin_interfaces.msg", builtin_interfaces_msg_module)


def _install_geometry_msgs_stub() -> None:
    if _module_exists("geometry_msgs.msg"):
        return

    geometry_msgs_module: ModuleType = _make_package("geometry_msgs")
    geometry_msgs_msg_module: ModuleType = ModuleType("geometry_msgs.msg")
    _set_module_attr(geometry_msgs_msg_module, "Vector3", _Vector3)
    _set_module_attr(
        geometry_msgs_msg_module,
        "TwistWithCovarianceStamped",
        _TwistWithCovarianceStamped,
    )
    _set_module_attr(geometry_msgs_module, "msg", geometry_msgs_msg_module)
    _register_module("geometry_msgs", geometry_msgs_module)
    _register_module("geometry_msgs.msg", geometry_msgs_msg_module)


def _install_sensor_msgs_stub() -> None:
    try:
        sensor_msgs_msg_module: ModuleType = importlib.import_module("sensor_msgs.msg")
    except ModuleNotFoundError:
        sensor_msgs_module: ModuleType = _make_package("sensor_msgs")
        sensor_msgs_msg_module = ModuleType("sensor_msgs.msg")
        _set_module_attr(sensor_msgs_module, "msg", sensor_msgs_msg_module)
        _register_module("sensor_msgs", sensor_msgs_module)
        _register_module("sensor_msgs.msg", sensor_msgs_msg_module)
    else:
        _set_module_attr(sensor_msgs_msg_module, "Imu", _Imu)
        _set_module_attr(sensor_msgs_msg_module, "BatteryState", _BatteryState)
        return

    _set_module_attr(sensor_msgs_msg_module, "Imu", _Imu)
    _set_module_attr(sensor_msgs_msg_module, "BatteryState", _BatteryState)


def _install_std_msgs_stub() -> None:
    if _module_exists("std_msgs") and _module_exists("std_msgs.msg"):
        std_msgs_module = importlib.import_module("std_msgs")
        std_msgs_msg_module = importlib.import_module("std_msgs.msg")
    else:
        std_msgs_module = _make_package("std_msgs")
        std_msgs_msg_module = ModuleType("std_msgs.msg")

    _set_module_attr(std_msgs_msg_module, "Bool", _Bool)
    _set_module_attr(std_msgs_msg_module, "Float32", _Float32)
    _set_module_attr(std_msgs_msg_module, "UInt32MultiArray", SimpleNamespace)
    _set_module_attr(std_msgs_msg_module, "Header", _Header)
    _set_module_attr(std_msgs_msg_module, "String", _String)
    _set_module_attr(std_msgs_module, "msg", std_msgs_msg_module)
    _register_module("std_msgs", std_msgs_module)
    _register_module("std_msgs.msg", std_msgs_msg_module)


def _install_std_srvs_stub() -> None:
    if _module_exists("std_srvs.srv"):
        return
    package: ModuleType = _make_package("std_srvs")
    services: ModuleType = ModuleType("std_srvs.srv")
    _set_module_attr(services, "SetBool", _ServiceType)
    _set_module_attr(package, "srv", services)
    _register_module("std_srvs", package)
    _register_module("std_srvs.srv", services)


def _install_oasis_msgs_stub() -> None:
    if (
        _module_exists("oasis_msgs")
        and _module_exists("oasis_msgs.msg")
        and _module_exists("oasis_msgs.srv")
    ):
        oasis_msgs_module = importlib.import_module("oasis_msgs")
        oasis_msgs_msg_module = importlib.import_module("oasis_msgs.msg")
        oasis_msgs_srv_module = importlib.import_module("oasis_msgs.srv")
    else:
        oasis_msgs_module = _make_package("oasis_msgs")
        oasis_msgs_msg_module = ModuleType("oasis_msgs.msg")
        oasis_msgs_srv_module = ModuleType("oasis_msgs.srv")
        _set_module_attr(oasis_msgs_msg_module, "DiskPartition", _Message)
        _set_module_attr(oasis_msgs_msg_module, "NetworkAddress", _Message)
        _set_module_attr(oasis_msgs_msg_module, "NetworkInterface", _Message)
        _set_module_attr(oasis_msgs_msg_module, "SystemTelemetry", _Message)

    _set_module_attr(oasis_msgs_msg_module, "AnalogReading", _AnalogReading)
    _set_module_attr(oasis_msgs_msg_module, "AnalogReadings", _AnalogReadings)
    _set_module_attr(oasis_msgs_msg_module, "AirQualityIndex", _Message)
    _set_module_attr(oasis_msgs_msg_module, "AVRConstants", _AVRConstants)
    _set_module_attr(oasis_msgs_msg_module, "BoundingBox", _BoundingBox)
    _set_module_attr(oasis_msgs_msg_module, "BoxcarEstimate", _Message)
    _set_module_attr(oasis_msgs_msg_module, "CameraScene", _CameraScene)
    _set_module_attr(oasis_msgs_msg_module, "CPUFanSpeed", _Message)
    _set_module_attr(oasis_msgs_msg_module, "DigitalReading", _DigitalReading)
    _set_module_attr(oasis_msgs_msg_module, "AnalogButton", _AnalogButton)
    _set_module_attr(oasis_msgs_msg_module, "AnalogStick", _AnalogStick)
    _set_module_attr(oasis_msgs_msg_module, "ConductorState", _ConductorState)
    _set_module_attr(oasis_msgs_msg_module, "RGB", _Message)
    _set_module_attr(oasis_msgs_msg_module, "RailUncertainty", _RailUncertainty)
    _set_module_attr(oasis_msgs_msg_module, "DigitalButton", _DigitalButton)
    _set_module_attr(oasis_msgs_msg_module, "DigitalWriteCommand", _DigitalWriteCommand)
    _set_module_attr(oasis_msgs_msg_module, "EffectKind", _EffectKind)
    _set_module_attr(oasis_msgs_msg_module, "EffectMode", _EffectMode)
    _set_module_attr(oasis_msgs_msg_module, "GasConcentration", _Message)
    _set_module_attr(oasis_msgs_msg_module, "I2CDevice", _Message)
    _set_module_attr(oasis_msgs_msg_module, "I2CDeviceType", _Message)
    _set_module_attr(oasis_msgs_msg_module, "I2CImu", _Message)
    _set_module_attr(oasis_msgs_msg_module, "MCUMemory", _MCUMemory)
    _set_module_attr(oasis_msgs_msg_module, "MCUString", _Message)
    _set_module_attr(oasis_msgs_msg_module, "PeripheralConstants", _PeripheralConstants)
    _set_module_attr(oasis_msgs_msg_module, "PeripheralInfo", _PeripheralInfo)
    _set_module_attr(oasis_msgs_msg_module, "PeripheralInput", _PeripheralInput)
    _set_module_attr(oasis_msgs_msg_module, "PeripheralScan", _PeripheralScan)
    _set_module_attr(oasis_msgs_msg_module, "PWMWriteCommand", _PWMWriteCommand)
    _set_module_attr(oasis_msgs_msg_module, "PowerMeterV3", _PowerMeter)
    _set_module_attr(oasis_msgs_msg_module, "ServoWriteCommand", _Message)
    _set_module_attr(oasis_msgs_msg_module, "SerialDevice", _SerialDevice)
    _set_module_attr(oasis_msgs_msg_module, "SerialDeviceScan", _SerialDeviceScan)
    _set_module_attr(oasis_msgs_msg_module, "UPSStatus", _UPSStatus)
    _set_module_attr(oasis_msgs_msg_module, "UsbDevice", _UsbDevice)
    _set_module_attr(oasis_msgs_srv_module, "CaptureInput", _CaptureInput)
    _set_module_attr(oasis_msgs_srv_module, "AnalogRead", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "ConfigureEffect", _ConfigureEffect)
    _set_module_attr(oasis_msgs_srv_module, "DigitalRead", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "DigitalWrite", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "GetMACAddress", _GetMACAddress)
    _set_module_attr(oasis_msgs_srv_module, "I2CBegin", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "I2CEnd", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "PWMWrite", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "ReportMCUMemory", _ReportMCUMemory)
    _set_module_attr(oasis_msgs_srv_module, "ServoWrite", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "SetAnalogMode", _SetAnalogMode)
    _set_module_attr(oasis_msgs_srv_module, "SetDigitalMode", _SetDigitalMode)
    _set_module_attr(oasis_msgs_srv_module, "SetEffect", _SetEffect)
    _set_module_attr(oasis_msgs_srv_module, "SetRGB", _ServiceType)
    _set_module_attr(oasis_msgs_srv_module, "SetSamplingInterval", _SetSamplingInterval)
    _set_module_attr(oasis_msgs_srv_module, "UPSCommand", _UPSCommand)
    _set_module_attr(oasis_msgs_srv_module, "WoLCommand", _WoLCommand)
    _set_module_attr(oasis_msgs_module, "msg", oasis_msgs_msg_module)
    _set_module_attr(oasis_msgs_module, "srv", oasis_msgs_srv_module)
    _register_module("oasis_msgs", oasis_msgs_module)
    _register_module("oasis_msgs.msg", oasis_msgs_msg_module)
    _register_module("oasis_msgs.srv", oasis_msgs_srv_module)


def _install_launch_stub() -> None:
    if _module_exists("launch.launch_description"):
        return

    launch_module: ModuleType = _make_package("launch")
    actions: ModuleType = ModuleType("launch.actions")
    _set_module_attr(actions, "OpaqueFunction", _LaunchNode)
    _set_module_attr(actions, "Shutdown", _LaunchNode)
    _set_module_attr(launch_module, "actions", actions)
    _register_module("launch.actions", actions)
    launch_context_module: ModuleType = ModuleType("launch.launch_context")
    launch_description_module: ModuleType = ModuleType("launch.launch_description")
    launch_substitutions_module: ModuleType = ModuleType("launch.substitutions")
    launch_utilities_module: ModuleType = ModuleType("launch.utilities")
    _set_module_attr(launch_context_module, "LaunchContext", _LaunchContext)
    _set_module_attr(
        launch_description_module,
        "LaunchDescription",
        _LaunchDescription,
    )
    _set_module_attr(launch_module, "launch_description", launch_description_module)
    _set_module_attr(launch_module, "launch_context", launch_context_module)
    _set_module_attr(
        launch_substitutions_module,
        "PathJoinSubstitution",
        _Substitution,
    )
    _set_module_attr(launch_module, "substitutions", launch_substitutions_module)
    _set_module_attr(
        launch_utilities_module, "perform_substitutions", _perform_substitutions
    )
    _set_module_attr(launch_module, "utilities", launch_utilities_module)
    _register_module("launch", launch_module)
    _register_module("launch.launch_context", launch_context_module)
    _register_module("launch.launch_description", launch_description_module)
    _register_module("launch.substitutions", launch_substitutions_module)
    _register_module("launch.utilities", launch_utilities_module)


def _install_launch_ros_stub() -> None:
    if _module_exists("launch_ros.actions"):
        return

    launch_ros_module: ModuleType = _make_package("launch_ros")
    launch_ros_actions_module: ModuleType = ModuleType("launch_ros.actions")
    launch_ros_descriptions_module: ModuleType = ModuleType("launch_ros.descriptions")
    launch_ros_substitutions_module: ModuleType = ModuleType("launch_ros.substitutions")
    _set_module_attr(
        launch_ros_actions_module,
        "ComposableNodeContainer",
        _LaunchNode,
    )
    _set_module_attr(launch_ros_actions_module, "Node", _LaunchNode)
    _set_module_attr(
        launch_ros_descriptions_module,
        "ComposableNode",
        _ComposableNode,
    )
    _set_module_attr(launch_ros_module, "actions", launch_ros_actions_module)
    _set_module_attr(
        launch_ros_substitutions_module,
        "FindPackageShare",
        _Substitution,
    )
    _set_module_attr(
        launch_ros_module,
        "substitutions",
        launch_ros_substitutions_module,
    )
    _set_module_attr(
        launch_ros_module,
        "descriptions",
        launch_ros_descriptions_module,
    )
    _register_module("launch_ros", launch_ros_module)
    _register_module("launch_ros.actions", launch_ros_actions_module)
    _register_module("launch_ros.descriptions", launch_ros_descriptions_module)
    _register_module("launch_ros.substitutions", launch_ros_substitutions_module)


def _install_rclpy_stub() -> None:
    if _module_exists("rclpy"):
        return

    rclpy_module: ModuleType = _make_package("rclpy")
    rclpy_client_module: ModuleType = ModuleType("rclpy.client")
    rclpy_event_handler_module: ModuleType = ModuleType("rclpy.event_handler")
    rclpy_logging_module: ModuleType = ModuleType("rclpy.logging")
    rclpy_node_module: ModuleType = ModuleType("rclpy.node")
    rclpy_publisher_module: ModuleType = ModuleType("rclpy.publisher")
    rclpy_qos_module: ModuleType = ModuleType("rclpy.qos")
    rclpy_service_module: ModuleType = ModuleType("rclpy.service")
    rclpy_serialization_module: ModuleType = ModuleType("rclpy.serialization")
    rclpy_subscription_module: ModuleType = ModuleType("rclpy.subscription")
    rclpy_task_module: ModuleType = ModuleType("rclpy.task")
    rclpy_time_module: ModuleType = ModuleType("rclpy.time")
    rclpy_timer_module: ModuleType = ModuleType("rclpy.timer")

    def _init(*_: Any, **__: Any) -> None:
        return None

    def _shutdown(*_: Any, **__: Any) -> None:
        return None

    def _ok() -> bool:
        return False

    def _spin_until_future_complete(
        node: object,
        future: _Future,
        *_: Any,
        **__: Any,
    ) -> None:
        del node, future
        return None

    _set_module_attr(rclpy_module, "init", _init)
    _set_module_attr(
        rclpy_module,
        "spin_until_future_complete",
        _spin_until_future_complete,
    )
    _set_module_attr(rclpy_module, "shutdown", _shutdown)
    _set_module_attr(rclpy_module, "ok", _ok)
    _set_module_attr(rclpy_client_module, "Client", _Client)
    _set_module_attr(
        rclpy_event_handler_module,
        "PublisherEventCallbacks",
        _EventCallbacks,
    )
    _set_module_attr(
        rclpy_event_handler_module,
        "SubscriptionEventCallbacks",
        _EventCallbacks,
    )
    _set_module_attr(rclpy_logging_module, "LoggingSeverity", _LoggingSeverity)
    _set_module_attr(rclpy_logging_module, "RcutilsLogger", _Logger)
    _set_module_attr(rclpy_node_module, "Node", _Node)
    _set_module_attr(rclpy_publisher_module, "Publisher", _Publisher)
    _set_module_attr(rclpy_qos_module, "DurabilityPolicy", _QoSDurabilityPolicy)
    _set_module_attr(rclpy_qos_module, "HistoryPolicy", _QoSHistoryPolicy)
    _set_module_attr(rclpy_qos_module, "QoSHistoryPolicy", _QoSHistoryPolicy)
    _set_module_attr(rclpy_qos_module, "QoSProfile", _QoSProfile)
    _set_module_attr(rclpy_qos_module, "QoSPresetProfiles", _QoSPresetProfiles)
    _set_module_attr(rclpy_qos_module, "QoSDurabilityPolicy", _QoSDurabilityPolicy)
    _set_module_attr(rclpy_qos_module, "ReliabilityPolicy", _QoSReliabilityPolicy)
    _set_module_attr(
        rclpy_qos_module,
        "QoSReliabilityPolicy",
        _QoSReliabilityPolicy,
    )

    def no_cdr(data: bytes, cls: type[Any]) -> Any:
        raise RuntimeError("CDR requires a real ROS installation")

    _set_module_attr(rclpy_serialization_module, "deserialize_message", no_cdr)
    _set_module_attr(rclpy_service_module, "Service", _Service)
    _set_module_attr(rclpy_subscription_module, "Subscription", _Subscription)
    _set_module_attr(rclpy_subscription_module, "MessageInfo", dict)
    _set_module_attr(rclpy_task_module, "Future", _Future)
    _set_module_attr(rclpy_time_module, "Time", _TimeHandle)
    _set_module_attr(rclpy_timer_module, "Timer", _Timer)

    _set_module_attr(rclpy_module, "client", rclpy_client_module)
    _set_module_attr(rclpy_module, "event_handler", rclpy_event_handler_module)
    _set_module_attr(rclpy_module, "logging", rclpy_logging_module)
    _set_module_attr(rclpy_module, "node", rclpy_node_module)
    _set_module_attr(rclpy_module, "publisher", rclpy_publisher_module)
    _set_module_attr(rclpy_module, "qos", rclpy_qos_module)
    _set_module_attr(rclpy_module, "serialization", rclpy_serialization_module)
    _set_module_attr(rclpy_module, "service", rclpy_service_module)
    _set_module_attr(rclpy_module, "subscription", rclpy_subscription_module)
    _set_module_attr(rclpy_module, "task", rclpy_task_module)
    _set_module_attr(rclpy_module, "time", rclpy_time_module)
    _set_module_attr(rclpy_module, "timer", rclpy_timer_module)

    _register_module("rclpy", rclpy_module)
    _register_module("rclpy.client", rclpy_client_module)
    _register_module("rclpy.event_handler", rclpy_event_handler_module)
    _register_module("rclpy.logging", rclpy_logging_module)
    _register_module("rclpy.node", rclpy_node_module)
    _register_module("rclpy.publisher", rclpy_publisher_module)
    _register_module("rclpy.qos", rclpy_qos_module)
    _register_module("rclpy.serialization", rclpy_serialization_module)
    _register_module("rclpy.service", rclpy_service_module)
    _register_module("rclpy.subscription", rclpy_subscription_module)
    _register_module("rclpy.task", rclpy_task_module)
    _register_module("rclpy.time", rclpy_time_module)
    _register_module("rclpy.timer", rclpy_timer_module)
