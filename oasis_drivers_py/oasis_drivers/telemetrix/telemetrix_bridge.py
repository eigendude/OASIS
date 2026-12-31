################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import asyncio
import os
import threading
import time
from collections.abc import Sequence
from concurrent.futures import Future
from datetime import datetime
from datetime import timezone
from typing import Any
from typing import Awaitable
from typing import Coroutine
from typing import List
from typing import Optional
from typing import Tuple
from typing import TypeVar
from typing import cast

from telemetrix_aio import private_constants
from telemetrix_aio import telemetrix_aio

from oasis_drivers.mcu.mcu_readings import AnalogReadingSample
from oasis_drivers.mcu.rail_scan import RailScan
from oasis_drivers.mcu.rail_scan import ScanClock
from oasis_drivers.telemetrix.motor_window import MotorFence
from oasis_drivers.telemetrix.motor_window import MotorPermit
from oasis_drivers.telemetrix.motor_window import motor_permit
from oasis_drivers.telemetrix.telemetrix_callback import TelemetrixCallback
from oasis_drivers.telemetrix.telemetrix_constants import TelemetrixConstants
from oasis_drivers.telemetrix.telemetrix_types import AnalogMode
from oasis_drivers.telemetrix.telemetrix_types import DigitalMode
from oasis_drivers.telemetrix.wifi_listener import WifiListener
from oasis_drivers.telemetrix.wifi_listener import WifiStream


# TODO: Upstream feature flag
private_constants.PrivateConstants.I2C_FEATURE = 0x40


_T = TypeVar("_T")


def _to_coroutine(awaitable: Awaitable[_T]) -> Coroutine[Any, Any, _T]:
    """Safely coerce awaitables returned by Telemetrix into coroutines."""

    return cast(Coroutine[Any, Any, _T], awaitable)


class _SerialBoard(telemetrix_aio.TelemetrixAIO):
    """Prefer a paired Wi-Fi stream, otherwise open USB at the configured baud rate."""

    baud_rate: int
    wifi: WifiListener | None

    async def shutdown(self) -> None:
        try:
            await super().shutdown()
        finally:
            if isinstance(self.serial_port, WifiStream):
                await self.serial_port.close()

    async def _manual_open(self) -> None:
        stream: WifiStream | None = self.wifi.take() if self.wifi else None
        if stream is not None:
            self.serial_port = stream
            self.com_port = f"Wi-Fi TCP from {stream.peer}"
        else:
            self.serial_port = telemetrix_aio.TelemetrixAioSerial(
                self.com_port,
                self.baud_rate,
                telemetrix_aio_instance=self,
                close_loop_on_error=self.close_loop_on_shutdown,
            )
            # Opening mEDBG resets the Uno. Let NINA start before probing USB.
            await asyncio.sleep(2.0 if self.wifi is not None else self.arduino_wait)
        await self._send_command([private_constants.PrivateConstants.ARE_U_THERE])
        reply: int | list[int] = await asyncio.wait_for(self.serial_port.read(3), 1.0)
        if reply != [
            2,
            private_constants.PrivateConstants.I_AM_HERE_REPORT,
            self.arduino_instance_id,
        ]:
            raise RuntimeError("Unexpected Telemetrix board identity")


class TelemetrixBridge:
    """
    Bridge to Telemetrix server running on a microcontroller.
    """

    # Telemetrix parameters
    BAUD_RATE = 115200
    ARDUINO_INSTANCE_ID = 1
    ARDUINO_WAIT_SECS = 4  # Wait time changed from 2s in Firmata to 4s in Telemetrix
    HANDSHAKE_ATTEMPTS = 3
    HANDSHAKE_RETRY_DELAY_S = 1.0
    SHUTDOWN_TIMEOUT_S = 2.0
    # Retry the read-only query halfway through Door's 1.5 s Wi-Fi deadline
    WIFI_UPTIME_RETRY_S = 0.75

    # Telemetrix callback data indices
    CB_PIN_MODE = 0
    CB_PIN = 1
    CB_VALUE = 2
    CB_TIME = 3

    # ADC parameters
    ANALOG_MAX: int = (1 << 10) - 1  # Max 10-bit analog reading is 1023
    ANALOG_REFERENCE: float = 5.0  # Volts (TODO: Where to get this number?)
    PWM_MAX: int = (1 << 10) - 1  # Max 10-bit value is 1023
    CPU_FAN_MAX: int = 0xFFFF  # CPU fan PWM uses 2-byte duty cycle

    def __init__(
        self,
        callback: TelemetrixCallback,
        com_port: str,
        baud_rate: int = BAUD_RATE,
        wifi: WifiListener | None = None,
    ) -> None:
        # Construction parameters
        self._callback = callback
        self._scan_clock: ScanClock = ScanClock()
        self._com_port = com_port
        self._baud_rate: int = baud_rate
        self._wifi: WifiListener | None = wifi

        # Initialize asyncio event loop for running bridge in a new thread
        self._loop: asyncio.AbstractEventLoop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_thread)

        # Initialize telemetrix
        self._board = self._create_board()

        self._uptime_lock = threading.Lock()
        self._uptime_waiter: Optional[Future[int]] = None

    def _create_board(self) -> telemetrix_aio.TelemetrixAIO:
        impl: type = telemetrix_aio.TelemetrixAIO
        if (
            os.environ.get("OASIS_STATION_DRIVER") == "bridge"
            or os.getenv("OASIS_FALCON_UNO") == "bridge"
        ):
            from oasis_drivers.serial.inherited import RetainedBoard

            impl = RetainedBoard
        elif self._wifi is not None or self._baud_rate != self.BAUD_RATE:
            impl = _SerialBoard
        board = impl(
            com_port=self._com_port,
            arduino_instance_id=self.ARDUINO_INSTANCE_ID,
            arduino_wait=self.ARDUINO_WAIT_SECS,
            autostart=False,
            loop=self._loop,
            shutdown_on_exception=True,
            close_loop_on_shutdown=False,
        )

        if isinstance(board, _SerialBoard):
            board.baud_rate = self._baud_rate
            board.wifi = self._wifi

        # Install custom report handlers
        board.report_dispatch.update(
            {TelemetrixConstants.MEMORY_REPORT: self._memory_report}
        )
        board.report_dispatch.update(
            {TelemetrixConstants.CPU_FAN_TACH_REPORT: self._on_cpu_fan_rpm}
        )
        board.report_dispatch.update(
            {TelemetrixConstants.AQ_CO2_TVOC_REPORT: self._on_air_quality}
        )
        board.report_dispatch.update(
            {TelemetrixConstants.IMU_6_AXIS_REPORT: self._on_imu_6_axis}
        )
        board.report_dispatch.update(
            {TelemetrixConstants.UPTIME_REPORT: self._on_uptime_report}
        )
        board.report_dispatch.update(
            {TelemetrixConstants.ANALOG_BATCH_REPORT: self._on_analog_readings}
        )
        return board

    def initialize_with_retries(self) -> bool:
        """Initialize the bridge with retry logic for USB reconnects"""
        if not self._thread.is_alive():
            self._thread.start()

        for attempt in range(1, self.HANDSHAKE_ATTEMPTS + 1):
            try:
                future: Future = asyncio.run_coroutine_threadsafe(
                    self._board.start_aio(), self._loop
                )
                future.result(timeout=self.ARDUINO_WAIT_SECS + 2.0)
                self._log_reported_features()
                return True
            except Exception as error:
                print(f"Telemetrix handshake failed {error!r}", flush=True)
                self._shutdown_board_best_effort()
                self._board = self._create_board()
                if attempt < self.HANDSHAKE_ATTEMPTS:
                    time.sleep(self.HANDSHAKE_RETRY_DELAY_S)

        return False

    def _log_reported_features(self) -> None:
        # Get the reported features
        # TODO: Proper logging
        print("Reported features:")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.ONEWIRE_FEATURE
        ):
            print("  - 1-Wire")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.DHT_FEATURE
        ):
            print("  - DHT")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.STEPPERS_FEATURE
        ):
            print("  - Steppers")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.SPI_FEATURE
        ):
            print("  - SPI")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.SERVO_FEATURE
        ):
            print("  - Servo")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.SONAR_FEATURE
        ):
            print("  - Sonar")
        if (
            self._board.reported_features
            & private_constants.PrivateConstants.I2C_FEATURE
        ):
            print("  - I2C")

    def _shutdown_board_best_effort(self) -> None:
        if self._loop.is_closed() or not self._loop.is_running():
            return

        try:
            future: Future = asyncio.run_coroutine_threadsafe(
                self._board.shutdown(), self._loop
            )
            future.result(timeout=self.SHUTDOWN_TIMEOUT_S)
        except Exception:
            # Best-effort shutdown. Any exceptions or timeouts are ignored so
            # that teardown can continue.
            pass

    def deinitialize(self) -> None:
        """Stop communicating and deinitialize the bridge"""
        self.revoke_motor()
        if self._loop.is_closed():
            return

        self._shutdown_board_best_effort()

        def _cancel_tasks_and_stop() -> None:
            pending = asyncio.all_tasks(loop=self._loop)
            for task in pending:
                task.cancel()
            self._loop.stop()

        try:
            self._loop.call_soon_threadsafe(_cancel_tasks_and_stop)
        except RuntimeError:
            # The loop may already be stopped. Continue with teardown.
            pass

        if self._thread.is_alive():
            self._thread.join(timeout=self.SHUTDOWN_TIMEOUT_S)

        if self._thread.is_alive():
            return

        self._loop.close()

    def _run_thread(self) -> None:
        """Run the asyncio event loop in a thread to process Telemetrix coroutines"""
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def set_analog_mode(self, analog_pin: int, analog_mode: AnalogMode) -> None:
        """
        Set the analog mode of a specified analog pin.

        :param analog_pin: Analog pin number (ex. A2 is specified as 2)
        :param analog_mode: The new mode for the analog pin
        """
        coroutine: Awaitable[None]

        # Create coroutine
        if analog_mode == AnalogMode.DISABLED:
            coroutine = self._board.disable_analog_reporting(analog_pin)
        elif analog_mode == AnalogMode.INPUT:
            coroutine = self._board.set_pin_mode_analog_input(
                pin_number=analog_pin,
                differential=0,
                callback=self._analog_read_callback,
            )
        else:
            raise ValueError(f"Invalid analog mode: {analog_mode}")

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def analog_read(self, analog_pin: int) -> Tuple[float, float, datetime]:
        """
        Retrieve the last data update for the specified analog pin.

        :param analog_pin: Analog pin number (ex. A2 is specified as 2)

        :return: Last reported analog value and a timestamp of the reading
        """
        # Create coroutine
        coroutine: Awaitable[Tuple[int, int]] = self._board.analog_read(analog_pin)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Get result
        result: Tuple[int, int] = future.result()

        # Translate result
        analog_value: float = float(result[0]) / self.ANALOG_MAX
        reference_voltage: float = self.ANALOG_REFERENCE
        timestamp: datetime = self._get_timestamp(result[1])

        return analog_value, reference_voltage, timestamp

    def set_digital_mode(self, digital_pin: int, digital_mode: DigitalMode) -> None:
        """
        Set the digital mode of a specified digital pin.

        :param digital_pin: Digital pin number
        :param digital_mode: The new mode for the digital pin
        """
        coroutine: Awaitable[None]

        # Used for custom Telemetrix commands
        command: List[int]

        # Create coroutine
        if digital_mode == DigitalMode.DISABLED:
            coroutine = self._board.disable_digital_reporting(digital_pin)
        elif digital_mode == DigitalMode.INPUT:
            coroutine = self._board.set_pin_mode_digital_input(
                digital_pin, self._digital_read_callback
            )
        elif digital_mode == DigitalMode.INPUT_PULLUP:
            coroutine = self._board.set_pin_mode_digital_input_pullup(
                digital_pin, self._digital_read_callback
            )
        elif digital_mode == DigitalMode.OUTPUT:
            coroutine = self._board.set_pin_mode_digital_output(digital_pin)
        elif digital_mode == DigitalMode.PWM:
            coroutine = self._board.set_pin_mode_analog_output(digital_pin)
        elif digital_mode == DigitalMode.SERVO:
            # TODO: Expose min_pulse and max_pulse parameters
            coroutine = self._board.set_pin_mode_servo(digital_pin)
        elif digital_mode == DigitalMode.CPU_FAN_PWM:
            command = [TelemetrixConstants.CPU_FAN_PWM_ATTACH, digital_pin]
            coroutine = self._board._send_command(command)
        elif digital_mode == DigitalMode.CPU_FAN_TACHOMETER:
            command = [TelemetrixConstants.CPU_FAN_TACH_ATTACH, digital_pin]
            coroutine = self._board._send_command(command)
        else:
            raise ValueError(f"Invalid digital mode: {digital_mode}")

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def digital_read(self, digital_pin: int) -> Tuple[bool, datetime]:
        """
        Retrieve the last data update for the specified digital pin.

        :param digital_pin: Digital pin number

        :return: Last reported digital value and a timestamp of the reading
        """
        # Create coroutine
        coroutine: Awaitable[Tuple[int, int]] = self._board.digital_read(digital_pin)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Get result
        result: Tuple[int, int] = future.result()

        # Translate result
        digital_value: bool = bool(result[0])
        timestamp: datetime = self._get_timestamp(result[1])

        return digital_value, timestamp

    def cpu_fan_write(self, digital_pin: int, duty_cycle: float) -> None:
        """
        Set the duty cycle of a CPU fan.

        :param digital_pin: Digital pin number
        :param duty_cycle: CPU fan duty cycle (0.0 - 1.0)
        """
        # Scale value to integer expected by Telemetrix
        value_int: int = int(duty_cycle * self.CPU_FAN_MAX)

        # Create command
        value_msb: int = (value_int >> 8) & 0xFF
        value_lsb: int = value_int & 0xFF
        command: List[int] = [
            TelemetrixConstants.CPU_FAN_WRITE,
            digital_pin,
            value_msb,
            value_lsb,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def digital_write(self, digital_pin: int, digital_value: bool) -> None:
        """
        Set the specified digital pin to the specified value.

        :param digital_pin: Digital pin number
        :param digital_value: Pin value (True for 1, False for 0)
        """
        # Translate parameters
        value_int = 1 if digital_value else 0

        # Create coroutine
        coroutine: Awaitable[None] = self._board.digital_write(digital_pin, value_int)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def i2c_begin(self, i2c_port: int) -> None:
        """
        Establish the specified I2C port for utilization.

        :param i2c_port: The I2C port index of the microcontroller (0 = i2c1, 1 = i2c2)
        """
        # Create coroutine
        coroutine: Awaitable[None] = self._board.set_pin_mode_i2c(i2c_port)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def i2c_ccs811_begin(self, i2c_port: int, i2c_address: int) -> None:
        """
        Establish a CCS811 air quality sensor for utilization.

        :param i2c_port: The I2C port index of the microcontroller (0 = i2c1, 1 = i2c2)
        :param i2c_address: The I2C address of the device
        """
        # Create command
        command: List[int] = [
            TelemetrixConstants.I2C_CCS811_BEGIN,
            i2c_port,
            i2c_address,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def i2c_ccs811_end(self, i2c_port: int, i2c_address: int) -> None:
        """
        End utilization of a CCS811 air quality sensor.

        :param i2c_port: The I2C port index of the microcontroller (0 = i2c1, 1 = i2c2)
        :param i2c_address: The I2C address of the device
        """
        # Create command
        command: List[int] = [
            TelemetrixConstants.I2C_CCS811_END,
            i2c_port,
            i2c_address,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def i2c_mpu6050_begin(self, i2c_port: int, i2c_address: int) -> None:
        """
        Establish an MPU6050 IMU sensor for utilization.

        :param i2c_port: The I2C port index of the microcontroller (0 = i2c1, 1 = i2c2)
        :param i2c_address: The I2C address of the device
        """
        # Create command
        command: List[int] = [
            TelemetrixConstants.I2C_MPU6050_BEGIN,
            i2c_port,
            i2c_address,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def i2c_mpu6050_end(self, i2c_port: int, i2c_address: int) -> None:
        """
        End utilization of an MPU6050 IMU sensor.

        :param i2c_port: The I2C port index of the microcontroller (0 = i2c1, 1 = i2c2)
        :param i2c_address: The I2C address of the device
        """
        # Create command
        command: List[int] = [
            TelemetrixConstants.I2C_MPU6050_END,
            i2c_port,
            i2c_address,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def configure_effect(
        self,
        effect_kind: int,
        instance_id: int,
        analog_pins: List[int],
        digital_pins: List[int],
        pwm_pins: List[int],
        config_values: List[float],
    ) -> None:
        """
        Configure an effect instance on the microcontroller.

        Pin values are encoded as uint8 to match AVR pin numbering.
        """
        if config_values:
            raise ValueError(
                "configure_effect currently does not support config_values"
            )

        analog_pin_count: int = len(analog_pins)
        digital_pin_count: int = len(digital_pins)
        pwm_pin_count: int = len(pwm_pins)

        pin: int
        for pin in analog_pins + digital_pins + pwm_pins:
            if pin < 0 or pin > 0xFF:
                raise ValueError(f"Invalid pin value: {pin}")

        command: List[int] = [
            TelemetrixConstants.CONFIGURE_EFFECT,
            effect_kind & 0xFF,
            instance_id & 0xFF,
            analog_pin_count & 0xFF,
            digital_pin_count & 0xFF,
            pwm_pin_count & 0xFF,
            0,  # config_value_count
        ]
        command.extend(analog_pins)
        command.extend(digital_pins)
        command.extend(pwm_pins)

        coroutine: Awaitable[None] = self._board._send_command(command)
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )
        future.result()

    def set_effect(
        self,
        effect_kind: int,
        instance_id: int,
        mode: int,
        values: List[float],
    ) -> None:
        """
        Set runtime mode for an effect instance on the microcontroller.
        """
        value_count: int = len(values)
        if value_count > 0xFF:
            raise ValueError(f"Too many effect values: {value_count}")

        value_ints: List[int] = []
        value: float
        for value in values:
            clamped_value: float = max(0.0, min(value, 1.0))
            value_ints.append(int(round(clamped_value * 255.0)))

        command: List[int] = [
            TelemetrixConstants.SET_EFFECT,
            effect_kind & 0xFF,
            instance_id & 0xFF,
            mode & 0xFF,
            value_count & 0xFF,
        ]
        command.extend(value_ints)

        coroutine: Awaitable[None] = self._board._send_command(command)
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )
        future.result()

    _motor_fence: MotorFence | None = None
    _motor_pin: int | None = None

    def revoke_motor(self) -> None:
        """Invalidate uncommitted live writes without cancelling any zero."""
        if self._motor_fence is not None:
            self._motor_fence.revoke()

    def pwm_write_async(
        self, digital_pin: int, duty_cycle: float, *, deadline_ns: Optional[int] = None
    ) -> Future:
        """
        Queue a PWM write on the Telemetrix asyncio loop.

        :param digital_pin: Digital pin number
        :param duty_cycle: PWM duty cycle (0.0 - 1.0)

        :return: Future for the queued PWM write
        """
        # Scale value to integer expected by Telemetrix
        value_int: int = int(duty_cycle * self.PWM_MAX)

        board = self._board
        permit: MotorPermit | None = None
        if deadline_ns is not None:
            if self._motor_fence is None:
                self._motor_fence = MotorFence()
            self._motor_pin = digital_pin
            fence: MotorFence = self._motor_fence
            permit = MotorPermit(fence, fence.generation, deadline_ns)
        elif digital_pin == self._motor_pin and value_int == 0:
            self.revoke_motor()

        async def send() -> None:
            if board is not self._board or (permit and not permit.current()):
                return
            token = motor_permit.set(permit)
            try:
                await board.analog_write(digital_pin, value_int)
            finally:
                motor_permit.reset(token)

        return asyncio.run_coroutine_threadsafe(send(), self._loop)

    def pwm_write(self, digital_pin: int, duty_cycle: float) -> None:
        """
        Set the specified PWM pin to the specified value.

        :param digital_pin: Digital pin number
        :param duty_cycle: PWM duty cycle (0.0 - 1.0)
        """
        # Wait for completion
        future: Future = self.pwm_write_async(digital_pin, duty_cycle)
        future.result()

    def set_sampling_interval(self, sampling_interval_ms: int) -> None:
        """
        Set the sampling interval of the microcontroller.

        :param sampling_interval_ms: The sampling interval, in ms
        """
        coroutine: Awaitable[None]

        # Create coroutine
        coroutine = self._board.set_analog_scan_interval(sampling_interval_ms)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def set_cpu_fan_sampling_interval(self, sampling_interval_ms: int) -> None:
        """
        Set the CPU fan tachometer scanning interval.

        :param sampling_interval_ms: sampling interval between 0 - 2^32-1, in milliseconds
        """
        # Generate command
        command = [
            TelemetrixConstants.SET_CPU_FAN_SAMPLING_INTERVAL,
            (sampling_interval_ms >> 24) & 0xFF,
            (sampling_interval_ms >> 16) & 0xFF,
            (sampling_interval_ms >> 8) & 0xFF,
            sampling_interval_ms & 0xFF,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def set_memory_reporting_interval(self, reporting_interval_ms: int) -> None:
        """
        Set the memory reporting interval.

        :param reporting_interval_ms: value of 0 - 0xffffffff milliseconds
        """
        command = [
            TelemetrixConstants.SET_MEMORY_REPORTING_INTERVAL,
            (reporting_interval_ms >> 24) & 0xFF,
            (reporting_interval_ms >> 16) & 0xFF,
            (reporting_interval_ms >> 8) & 0xFF,
            reporting_interval_ms & 0xFF,
        ]

        # Create coroutine
        coroutine: Awaitable[None] = self._board._send_command(command)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    def request_uptime(self) -> Future[int]:
        """Send one asynchronous query without blocking PWM callbacks."""
        waiter: Future[int] = Future()
        with self._uptime_lock:
            if self._uptime_waiter is not None and not self._uptime_waiter.done():
                raise RuntimeError("uptime already pending")
            self._uptime_waiter = waiter

        async def send() -> None:
            try:
                await self._board._send_command(
                    [TelemetrixConstants.GET_UPTIME_COMMAND]
                )
                # A lost reply can coexist with live memory reports. Keep the
                # same waiter and deadline, as reopening USB resets the Uno.
                if self._wifi is not None and isinstance(
                    self._board.serial_port, WifiStream
                ):
                    await asyncio.wait(
                        [asyncio.wrap_future(waiter)], timeout=self.WIFI_UPTIME_RETRY_S
                    )
                    if not waiter.done():
                        await self._board._send_command(
                            [TelemetrixConstants.GET_UPTIME_COMMAND]
                        )
            except Exception as exc:
                if not waiter.done():
                    waiter.set_exception(exc)

        asyncio.run_coroutine_threadsafe(send(), self._loop)
        return waiter

    def ping_uptime_ms(self, timeout_s: float = 0.5) -> int:
        """Wait for startup validation in the restoration worker only."""
        waiter: Future[int] = self.request_uptime()
        try:
            return waiter.result(timeout=timeout_s)
        finally:
            waiter.cancel()

    def servo_write(self, digital_pin: int, position: float) -> None:
        """
        Retrieve the last data update for the specified PWM pin.

        :param digital_pin: Digital pin number
        :param position: The desired servo position, from 0.0 to 1.0
        """
        # Scale value to integer expected by Telemetrix
        value_int = int(position * self.PWM_MAX)  # TODO: Max value?

        # Create coroutine
        coroutine: Awaitable[None] = self._board.servo_write(digital_pin, value_int)

        # Dispatch to asyncio
        future: Future = asyncio.run_coroutine_threadsafe(
            _to_coroutine(coroutine), self._loop
        )

        # Wait for completion
        future.result()

    async def _analog_read_callback(self, data: List[int]) -> None:
        """
        Report data changes on analog pins.

        This will print the pin number, its reported value and the date and
        time when the change occurred.

        :param data: [pin_mode, pin, current_reported_value, timestamp]
        """
        # Translate parameters
        analog_pin: int = data[self.CB_PIN]
        analog_value: float = float(data[self.CB_VALUE]) / self.ANALOG_MAX
        reference_voltage: float = self.ANALOG_REFERENCE
        timestamp: datetime = self._get_timestamp(data[self.CB_TIME])

        self._callback.on_analog_reading(
            timestamp, analog_pin, analog_value, reference_voltage
        )

    async def _digital_read_callback(self, data: List[Any]) -> None:
        """
        Report data changes on digital pins.

        This will print the pin number, its reported value and the date and
        time when the change occurred.

        :param data: [pin_mode, pin, current_reported_value, timestamp]
        """
        digital_pin: int = data[self.CB_PIN]
        digital_value: bool = True if data[self.CB_VALUE] else False
        timestamp: datetime = self._get_timestamp(data[self.CB_TIME])

        self._callback.on_digital_reading(timestamp, digital_pin, digital_value)

    async def _on_analog_readings(self, data: List[int]) -> None:
        """
        Handle a batched report of analog readings from one scan cycle.

        :param data: The report payload
        """
        report_data: Sequence[int] = self._strip_optional_report_type(
            data, TelemetrixConstants.ANALOG_BATCH_REPORT
        )
        if len(report_data) < 1:
            return

        count: int = report_data[0]
        if len(report_data) < 1 + (count * 3):
            return

        timestamp: datetime = datetime.now(timezone.utc)
        extension: Sequence[int] = report_data[1 + count * 3 :]
        scan: RailScan | None = None
        received: int = time.time_ns() // 1000
        if extension:
            scan = RailScan.decode(extension)
            pins = report_data[1 : 1 + count * 3 : 3]
            if scan is None or pins.count(3) != 1 or pins.count(4) != 1:
                return
            stamp: int = self._scan_clock.estimate(scan, received, len(report_data) + 2)
            timestamp = datetime.fromtimestamp(stamp / 1_000_000, timezone.utc)
        readings: list[AnalogReadingSample] = []
        offset: int = 1
        for _ in range(count):
            analog_pin: int = report_data[offset]
            raw_value: int = (report_data[offset + 1] << 8) | report_data[offset + 2]
            value: float = float(raw_value)
            if scan is not None and analog_pin in (3, 4):
                average: float | None = scan.value(analog_pin, raw_value)
                if average is None:
                    return
                value = average
            analog_value: float = value / self.ANALOG_MAX
            readings.append(
                AnalogReadingSample(
                    analog_pin=analog_pin,
                    reference_voltage=self.ANALOG_REFERENCE,
                    analog_value=analog_value,
                )
            )
            offset += 3

        self._callback.on_analog_readings(timestamp, readings)
        if scan is not None:
            self._callback.on_rail_scan(timestamp, received, scan)

    async def _on_cpu_fan_rpm(self, data: List[int]) -> None:
        """
        Handle reports on the speed of CPU fans.

        :param data: The CPU fan speed message
        """
        timestamp: datetime = datetime.now(timezone.utc)

        try:
            # Translate parameters
            digital_pin: int = data[0]
            fan_rpm: int = (data[1] << 24) | (data[2] << 16) | (data[3] << 8) | data[4]
        except IndexError:
            return

        # Dispatch callback
        self._callback.on_cpu_fan_rpm(timestamp, digital_pin, fan_rpm)

    async def _on_uptime_report(self, data: List[int]) -> None:
        """
        Handle reports of the microcontroller uptime.

        :param data: The report message
        """
        index: int
        if len(data) >= 5 and data[0] == TelemetrixConstants.UPTIME_REPORT:
            index = 1
        elif len(data) >= 4:
            index = 0
        else:
            return

        uptime_ms: int = (
            (data[index] << 24)
            | (data[index + 1] << 16)
            | (data[index + 2] << 8)
            | data[index + 3]
        )

        # Fulfill the future waiting for the uptime report
        with self._uptime_lock:
            waiter: Optional[Future[int]] = self._uptime_waiter
            if waiter is not None and not waiter.done():
                waiter.set_result(uptime_ms)
                self._uptime_waiter = None

    async def _on_air_quality(self, data: List[int]) -> None:
        """
        Handle reports of an air quality sensor with AQI and gas modalities.

        :param data: The report message
        """
        timestamp: datetime = datetime.now(timezone.utc)
        air_quality_index: Optional[int] = None

        try:
            # Translate parameters
            i2c_port: int = data[0]
            i2c_address: int = data[1]
            equivalent_co2_ppm: int = int.from_bytes(
                data[2:4], byteorder="big", signed=False
            )
            tvoc_ppb: int = int.from_bytes(data[4:6], byteorder="big", signed=False)

            if len(data) >= 7:
                air_quality_index = data[6]
        except IndexError:
            return

        # Dispatch callback
        self._callback.on_air_quality(
            timestamp,
            i2c_port,
            i2c_address,
            equivalent_co2_ppm,
            tvoc_ppb,
            air_quality_index,
        )

    async def _on_imu_6_axis(self, data: List[int]) -> None:
        """
        Handle reports of a 6-axis IMU.

        :param data: The report message
        """
        timestamp: datetime = datetime.now(timezone.utc)

        try:
            # Translate parameters
            i2c_port: int = data[0]
            i2c_address: int = data[1]
            ax: int = int.from_bytes(data[2:4], byteorder="big", signed=True)
            ay: int = int.from_bytes(data[4:6], byteorder="big", signed=True)
            az: int = int.from_bytes(data[6:8], byteorder="big", signed=True)
            gx: int = int.from_bytes(data[8:10], byteorder="big", signed=True)
            gy: int = int.from_bytes(data[10:12], byteorder="big", signed=True)
            gz: int = int.from_bytes(data[12:14], byteorder="big", signed=True)
        except IndexError:
            return

        # Dispatch callback
        self._callback.on_imu_6_axis(
            timestamp, i2c_port, i2c_address, ax, ay, az, gx, gy, gz
        )

    async def _memory_report(self, data: List[int]) -> None:
        """
        Handle reports on memory statistics

        :param data: The memory report message
        """
        try:
            # Translate parameters
            total_ram: int = (data[0] << 16) | (data[1] << 8) | data[2]

            data = data[3:]
            static_data_size: int = (data[0] << 16) | (data[1] << 8) | data[2]

            data = data[3:]
            heap_size: int = (data[0] << 16) | (data[1] << 8) | data[2]

            data = data[3:]
            stack_size: int = (data[0] << 16) | (data[1] << 8) | data[2]

            data = data[3:]
            free_ram: int = (data[0] << 16) | (data[1] << 8) | data[2]

            data = data[3:]
            free_heap: int = (data[0] << 16) | (data[1] << 8) | data[2]
        except IndexError:
            return

        # Uno reports append CPU after free_heap. Older boards omit it.
        cpu_percent: Optional[int] = (
            data[3] if len(data) == 4 and 0 <= data[3] <= 100 else None
        )
        self._callback.on_memory_data(
            total_ram,
            static_data_size,
            heap_size,
            stack_size,
            free_ram,
            free_heap,
            cpu_percent,
        )

    async def _on_string_data(self, data: List[int]) -> None:
        """
        Handle string messages

        This is the message handler for String data messages.

        :param data: The message
        """
        reply: str = ""

        data = data[1:-1]
        for x in data:
            reply_data: int = x
            if reply_data:
                reply += chr(reply_data)

        self._callback.on_string_data(reply)

    @staticmethod
    def _get_timestamp(unix_time: int) -> datetime:
        if unix_time == 0:
            # A timestamp of 0 means that no reading has been reported yet
            return datetime.fromtimestamp(unix_time)
        else:
            # TODO: Timezone awareness? pymata-express uses time.time(), which
            # is timezone-insensitive
            # return datetime.utcfromtimestamp(unix_time)
            return datetime.fromtimestamp(unix_time)

    @staticmethod
    def _strip_optional_report_type(
        data: Sequence[int], report_type: int
    ) -> Sequence[int]:
        if len(data) > 0 and data[0] == report_type:
            return data[1:]

        return data
