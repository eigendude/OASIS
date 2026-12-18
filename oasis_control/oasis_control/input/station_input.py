################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

#
# Manager for a LEGO train station's input
#

import time
from collections.abc import Callable
from typing import Dict
from typing import Optional

import rclpy.client
import rclpy.node
import rclpy.qos
import rclpy.subscription
import rclpy.task

from oasis_control.input.kid_mode import kid_mode_train_command
from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.input.motor_voltage import NOMINAL_MOTOR_VOLTAGE
from oasis_control.input.park_mode import TrainParkMode
from oasis_control.input.person_cruise import PersonCruise
from oasis_control.lego_models.station_manager import StationManager
from oasis_control.traction.control import Control
from oasis_control.traction.control import Limits
from oasis_control.traction.manual import ManualAuthority
from oasis_control.traction.output import MAX_BOOSTED_TRAIN_COMMAND
from oasis_control.traction.output import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.traction.output import MOTOR_EPSILON
from oasis_control.traction.output import Output
from oasis_control.traction.reservation import Intent
from oasis_drivers.ros.event_callbacks import subscription_event_callbacks
from oasis_msgs.msg import CameraScene as CameraSceneMsg
from oasis_msgs.msg import PeripheralConstants as PeripheralConstantsMsg
from oasis_msgs.msg import PeripheralInfo as PeripheralInfoMsg
from oasis_msgs.msg import PeripheralInput as PeripheralInputMsg
from oasis_msgs.msg import PeripheralScan as PeripheralScanMsg
from oasis_msgs.srv import CaptureInput as CaptureInputSvc


################################################################################
# Input parameters
################################################################################


# The Kodi controller profile that peripheral input is translated to
CONTROLLER_PROFILE = "game.controller.default"

COMMAND_TIMEOUT_SEC = 0.25

# Unitless duty-cycle delta required before repeating train command debug logs.
# This reports meaningful speed changes while ignoring controller jitter.
TRAIN_COMMAND_DEBUG_DUTY_EPSILON: float = (
    NOMINAL_MOTOR_VOLTAGE * MOTOR_DUTY_CYCLE_PER_VOLT / 10.0
)

################################################################################
# ROS parameters
################################################################################


# Subscribers
SUBSCRIBE_PERIPHERAL_INPUT = "input"
SUBSCRIBE_PERIPHERALS = "peripherals"

# Service clients
CLIENT_CAPTURE_INPUT = "capture_input"


################################################################################
# ROS node
################################################################################


class StationInput:
    """
    A ROS node that manages input for a model train station.
    """

    def __init__(
        self,
        node: rclpy.node.Node,
        station_manager: StationManager,
        park_mode: TrainParkMode,
        report_traction: Optional[
            Callable[[Optional[PeripheralInputMsg], bool], None]
        ] = None,
        *,
        limits: Limits = Limits(),
    ) -> None:
        """
        Initialize resources.
        """
        # Construction parameters
        self._node = node
        self.output: Output = Output(station_manager)
        self.manual: ManualAuthority = ManualAuthority()
        self.control: Control = Control(self.output, self.manual, limits)
        self._park_mode: TrainParkMode = park_mode
        self._report_traction = report_traction

        # Initialize peripheral state
        self._joysticks: Dict[str, str] = {}

        # MCU configuration spins ROS callbacks before the watchdog is running
        self._ready: bool = False
        self._started_ns: int = 0

        # Initialize input state
        self._report_stamps: dict[str, int] = {}
        self._b_held: set[str] = set()
        self._estop: bool = False
        self._awaiting_neutral: bool = False
        self._estop_release_stamp_ns: int = 0
        self._last_scene_stamp_ns: int = 0
        self._scene_deadline = 0.0
        self._scene_needs_clear = True
        self._last_y_button: bool = False  # Set to the last value of the Y button
        self._x_button: bool = False
        self._last_x_button: bool = False  # Set to the last logged X button value
        self._last_start_button: bool = False
        self._kid_mode: bool = False
        self._last_select_button: bool = False
        self._hold_speed: bool = (
            False  # True to hold a steady speed, toggled with Y button
        )
        self._person_cruise: PersonCruise = PersonCruise()
        self._last_logged_motor_duty_command: Optional[float] = None

        # Reliable listener QOS profile for subscribers
        qos_profile: rclpy.qos.QoSProfile = (
            rclpy.qos.QoSPresetProfiles.SYSTEM_DEFAULT.value
        )

        # Subscribers
        self._peripheral_input_sub: rclpy.subscription.Subscription[
            PeripheralInputMsg
        ] = self._node.create_subscription(
            msg_type=PeripheralInputMsg,
            topic=SUBSCRIBE_PERIPHERAL_INPUT,
            callback=self._on_peripheral_input,
            qos_profile=qos_profile,
            event_callbacks=subscription_event_callbacks(),
        )
        self._peripherals_sub: rclpy.subscription.Subscription[PeripheralScanMsg] = (
            self._node.create_subscription(
                msg_type=PeripheralScanMsg,
                topic=SUBSCRIBE_PERIPHERALS,
                callback=self._on_peripheral_scan,
                qos_profile=qos_profile,
                event_callbacks=subscription_event_callbacks(),
            )
        )

        # Service clients
        self._capture_input_client: rclpy.client.Client[
            CaptureInputSvc.Request, CaptureInputSvc.Response
        ] = self._node.create_client(
            srv_type=CaptureInputSvc, srv_name=CLIENT_CAPTURE_INPUT
        )

    @property
    def requested_command(self) -> float:
        return self.output.request

    @property
    def target_voltage(self) -> float:
        return self.output.voltage

    @property
    def awaiting_neutral(self) -> bool:
        return self._awaiting_neutral or self.control.takeover

    @property
    def inhibit(self) -> str:
        """Manual gates that must be clear for a supervised session."""
        if not self._ready:
            return "not_ready"
        if self._estop:
            return "estop"
        if self.awaiting_neutral:
            return "neutral_required"
        if self.mode != "free" or self._person_cruise.active:
            return "manual_mode"
        return ""

    @property
    def mode(self) -> str:
        if self._kid_mode:
            return "kid"
        if self._park_mode.active:
            return "park"
        if self._hold_speed:
            return "hold"
        return "free"

    @property
    def magnitude(self) -> float:
        return self.output.magnitude

    @property
    def reverse(self) -> bool:
        return self.output.reverse

    def initialize(self) -> bool:
        self.output.initialize()
        self._started_ns = time.time_ns()
        self._report_stamps.clear()
        self.manual.neutral.clear()
        self._ready = True
        return True

    def shutdown(self) -> bool:
        """Stop even a manual owner. Only an idle, clear exit can be clean."""
        idle: bool = (
            self._ready
            and not self.estop
            and not self.control.session
            and not self.control.permitted
            and not self.output.request
            and not self.output.magnitude
        )
        self._ready = False
        try:
            self.control.revoke("shutdown")
        finally:
            self.output.stop()
        return idle

    @property
    def hold_speed(self) -> bool:
        return self._hold_speed

    @property
    def kid_mode(self) -> bool:
        return self._kid_mode

    @property
    def estop(self) -> bool:
        return self._estop

    @property
    def park_input_enabled(self) -> bool:
        return not (self.control.exclusive or self._estop or self.awaiting_neutral)

    def finish_park(self) -> None:
        if self.park_input_enabled:
            self._stop_train()
            self._node.get_logger().info("Park mode complete; train parked")

    def _expire_commands(self, now: float) -> None:
        if self.manual.expire(now):
            if not self._estop:
                self.control.stop_reason = "controller_timeout"
            if not self._person_cruise.active:
                self._cancel_park_mode()
                self._stop_train()
                self._scene_needs_clear = True
        if self._scene_deadline and now >= self._scene_deadline:
            self._scene_deadline = 0.0
            self._last_scene_stamp_ns = 0
            self._scene_needs_clear = True
            if self._person_cruise.active:
                self._stop_train()

    def check_command_timeout(self) -> None:
        # Only a fresh command from the controlling source may renew motor PWM.
        self._expire_commands(time.monotonic())

    def update_autonomous_train_control(self) -> None:
        self.check_command_timeout()
        if (
            self.control.exclusive
            or self._estop
            or self.awaiting_neutral
            or self._kid_mode
        ):
            return

        if self._park_mode.active:
            self._apply_park_mode(self._now_sec())
            return

        if self._hold_speed:
            self._apply_hold_speed()

    def update_camera_scene(
        self,
        camera_scene_msg: CameraSceneMsg,
        now_sec: float,
        published_ns: int,
    ) -> None:
        if not self._ready:
            return

        now = time.monotonic()
        self._expire_commands(now)
        # Camera headers use the Kinect clock. Check transport age with the
        # DDS publication time, and use frame stamps to reject repeated images.
        age: float = (time.time_ns() - published_ns) * 1e-9
        stamp = camera_scene_msg.header.stamp
        frame_ns: int = stamp.sec * 10**9 + stamp.nanosec
        if (
            not -COMMAND_TIMEOUT_SEC < age < COMMAND_TIMEOUT_SEC
            or published_ns <= self._started_ns
            or frame_ns <= self._last_scene_stamp_ns
        ):
            return
        self._last_scene_stamp_ns = frame_ns
        self._scene_deadline = now + COMMAND_TIMEOUT_SEC - max(age, 0.0)
        if self.control.exclusive or self._estop or self.awaiting_neutral:
            return
        if self._scene_needs_clear:
            if camera_scene_msg.bounding_boxes:
                return
            self._scene_needs_clear = False
        if self._kid_mode:
            self._person_cruise.cancel()
            return

        cruise_change: Optional[bool] = self._person_cruise.update(
            (bounding_box.x_center for bounding_box in camera_scene_msg.bounding_boxes),
            now_sec,
            activation_allowed=not self._park_mode.active,
        )
        if cruise_change is True:
            self._enable_person_cruise()
        elif cruise_change is False:
            self._disable_person_cruise()
        elif self._person_cruise.active:
            self._apply_hold_speed()

    def engage_estop(self, source: str) -> None:
        """Latch a stop on the Station executor without taking input ownership.

        A supervisor can receive just this bound callback. Repeated calls
        cannot release the latch or bypass the neutral interlock.
        """
        if self._estop:
            return
        self._estop = True
        self.control.stop_reason = "estop"
        active: bool = bool(self.control.exclusive)
        self.control.revoke("estop")
        self._awaiting_neutral = True
        self.manual.neutral.clear()
        if self._ready and not active:
            self.output.stop()
        self._node.get_logger().info(f"Train E-stop engaged by {source}")

    def _update_estop(
        self, address: str, b_down: bool, previously_seen: bool, stamp_ns: int
    ) -> None:
        # Overlapping presses constitute one stop. A newly connected pad can
        # always stop, but must report B released before it can clear a stop
        if b_down:
            if address not in self._b_held and (
                not self._estop
                or (self._ready and not self._b_held and previously_seen)
            ):
                if self._estop:
                    self._estop = False
                    self._awaiting_neutral = True
                    self.manual.neutral.clear()
                    self._estop_release_stamp_ns = stamp_ns
                    self._node.get_logger().info(f"Train E-stop cleared by {address}")
                else:
                    self.engage_estop(address)
            self._b_held.add(address)
        else:
            self._b_held.discard(address)

    def _accept_driver_report(self, msg: PeripheralInputMsg) -> bool:
        address: str = msg.address
        now: float = time.monotonic()
        self._expire_commands(now)
        stamp_ns: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        wall_ns: int = time.time_ns()
        age: float = (wall_ns - stamp_ns) * 1e-9
        previous_stamp: int = self._report_stamps.get(address, 0)
        if (
            not -COMMAND_TIMEOUT_SEC < age < COMMAND_TIMEOUT_SEC
            or stamp_ns <= self._started_ns
            or stamp_ns <= previous_stamp
        ):
            if address == self.manual.owner:
                self.manual.interrupt_idle()
            self.manual.reason = "stale_or_duplicate"
            return False
        self._report_stamps[address] = stamp_ns
        deadline: float = now + COMMAND_TIMEOUT_SEC - max(age, 0.0)
        if address == self.manual.owner:
            self.manual.deadline = deadline

        b_down: bool = any(b.name == "b" and b.pressed for b in msg.digital_buttons)
        self._update_estop(
            address,
            b_down,
            previous_stamp > 0 and wall_ns - previous_stamp < COMMAND_TIMEOUT_SEC * 1e9,
            stamp_ns,
        )
        if (
            not self._ready
            or self._estop
            or b_down
            or stamp_ns <= self._estop_release_stamp_ns
        ):
            self.manual.interrupt_idle()
            self.manual.reason = "not_ready" if not self._ready else "estop_gate"
            return False
        confirm: bool = any(b.name == "a" and b.pressed for b in msg.digital_buttons)
        clear: bool = (
            not any(b.name != "a" and b.pressed for b in msg.digital_buttons)
            and all(abs(b.magnitude) <= MOTOR_EPSILON for b in msg.analog_buttons)
            and all(abs(stick.y) <= MOTOR_EPSILON for stick in msg.analog_sticks)
        )
        if (
            self.control.session
            and self.control.gate
            and self.control.gate.optional_pad
        ):
            clear = clear and all(
                abs(stick.x) <= MOTOR_EPSILON for stick in msg.analog_sticks
            )
        intent: Intent = Intent(
            address, confirm, clear, stamp_ns, wall_ns, int(now * 1e9)
        )
        if not self.control.accept_manual(
            intent, now, deadline, self._awaiting_neutral
        ):
            # An ownerless neutral report satisfies the interlock even
            # while autonomous grants are disabled. It confers no ownership
            # and must never reach the motion or mode interpreters.
            if intent.neutral and self.manual.reason == "neutral":
                self._awaiting_neutral = False
            return False
        if self._awaiting_neutral:
            self._awaiting_neutral = False
            self._last_y_button = False
            self._last_start_button = False
            self._last_select_button = False
            if self._park_mode.active:
                self._park_mode.activate(self._now_sec())
        return True

    def _on_peripheral_input(self, peripheral_input_msg: PeripheralInputMsg) -> None:
        self.manual.reason = "unknown_device"
        accepted: bool = (
            peripheral_input_msg.address in self._joysticks
            and self._accept_driver_report(peripheral_input_msg)
        )
        if accepted:
            self._apply_driver_report(peripheral_input_msg)
        if self._ready and self._report_traction is not None:
            self._report_traction(peripheral_input_msg, accepted)

    def _apply_driver_report(self, peripheral_input_msg: PeripheralInputMsg) -> None:
        # Look for button states
        a_button: bool = False
        x_button: bool = False
        y_button: bool = False
        start_button: bool = False
        select_button: bool = False
        left_trigger: float = 0.0
        right_trigger: float = 0.0
        left_y: float = 0.0
        right_y: float = 0.0

        for digital_button in peripheral_input_msg.digital_buttons:
            digital_button_name: str = digital_button.name
            pressed: bool = True if digital_button.pressed else False

            if digital_button_name == "a":
                a_button = pressed
            if digital_button_name == "x":
                x_button = pressed
            if digital_button_name == "y":
                y_button = pressed
            if digital_button_name == "start":
                start_button = pressed
            if digital_button_name == "back":
                select_button = pressed

        select_changed: bool = self._last_select_button != select_button
        self._last_select_button = select_button
        if select_changed and select_button:
            self._kid_mode = not self._kid_mode
            self._cancel_park_mode()
            self._end_cruise()
            self._stop_train()
            self._node.get_logger().info(
                f"Kid mode {'enabled' if self._kid_mode else 'disabled'}"
            )
            return

        if self._kid_mode:
            for analog_stick in peripheral_input_msg.analog_sticks:
                stick_name: str = analog_stick.name

                if stick_name == "leftstick":
                    left_y = analog_stick.y
                elif stick_name == "rightstick":
                    right_y = analog_stick.y

            kid_train_command: float = kid_mode_train_command(
                left_y,
                right_y,
            )
            self._apply_train_command(
                kid_train_command,
                boost_enabled=False,
            )
            return

        for analog_button in peripheral_input_msg.analog_buttons:
            analog_button_name: str = analog_button.name
            analog_magnitude: float = analog_button.magnitude

            if analog_button_name == "lefttrigger":
                left_trigger = analog_magnitude
            elif analog_button_name == "righttrigger":
                right_trigger = analog_magnitude

        self._x_button = x_button

        # Raw controller trigger command, normalized to [-1, 1]
        trigger_command: float = right_trigger - left_trigger
        manual_train_command_active: bool = abs(trigger_command) >= MOTOR_EPSILON

        # Zero train command if A or X buttons are not pressed
        train_command: float = trigger_command
        if not a_button and not x_button:
            train_command = 0.0

        # Toggle hold speed when Y button is pressed
        if self._last_y_button != y_button:
            self._last_y_button = y_button
            if y_button:
                self._hold_speed = not self._hold_speed

        if self._last_start_button != start_button:
            self._last_start_button = start_button
            if start_button:
                self._activate_park_mode()

        # Disable hold speed if manual train ownership or park mode is active
        if a_button or manual_train_command_active or self._park_mode.active:
            self._person_cruise.cancel()
            self._hold_speed = False

        if a_button or y_button:
            self._cancel_park_mode()

        if self._park_mode.active:
            self._end_cruise()
            self.update_autonomous_train_control()
            return

        self._log_boost_change(x_button)

        if self._hold_speed:
            if not self._person_cruise.active:
                self.update_autonomous_train_control()
            return

        self._apply_train_command(train_command, boost_enabled=x_button)

    def _apply_hold_speed(self) -> None:
        if not self._hold_speed:
            return

        self._apply_train_command(1.0, boost_enabled=self._x_button)

    def _apply_park_mode(self, now_sec: float) -> None:
        if not self._park_mode.active:
            return

        self._end_cruise()
        effective_command: float = self._park_mode.command
        if self._x_button:
            effective_command *= MAX_BOOSTED_TRAIN_COMMAND

        ramped_command: float = self._park_mode.limit_command(
            effective_command,
            now_sec,
        )
        self._apply_train_command(
            -ramped_command,
            boost_enabled=False,
            reverse_when_stopped=True,
            command_is_effective=True,
        )

    def _apply_train_command(
        self,
        command: float,
        boost_enabled: bool,
        reverse_when_stopped: bool = False,
        command_is_effective: bool = False,
    ) -> None:
        self.output.manual(
            command, boost_enabled, reverse_when_stopped, command_is_effective
        )
        motor_duty_command: float = self.output.magnitude
        target_motor_voltage: float = self.output.voltage

        previous_logged_duty: Optional[float] = self._last_logged_motor_duty_command
        should_log_train_command: bool = previous_logged_duty is None
        if previous_logged_duty is not None:
            stopped_changed: bool = (previous_logged_duty == 0.0) != (
                motor_duty_command == 0.0
            )
            duty_changed: bool = (
                abs(motor_duty_command - previous_logged_duty)
                >= TRAIN_COMMAND_DEBUG_DUTY_EPSILON
            )
            should_log_train_command = stopped_changed or duty_changed

        if should_log_train_command:
            self._last_logged_motor_duty_command = motor_duty_command

            self._node.get_logger().debug(
                "Train command: "
                f"v={target_motor_voltage:.2f}V "
                f"cmd={command:.3f} "
                f"duty={motor_duty_command:.3f}"
            )

    def _log_boost_change(self, x_button: bool) -> None:
        if x_button == self._last_x_button:
            return

        self._last_x_button = x_button

        self._node.get_logger().debug(
            "Train boost: "
            f"{'enabled' if x_button else 'disabled'} "
            f"x={MAX_BOOSTED_TRAIN_COMMAND:.3f} "
            f"max={MAX_MOTOR_VOLTAGE:.2f}V"
        )

    def _activate_park_mode(self) -> None:
        if not self._park_mode.enabled:
            self._node.get_logger().info("Park mode disabled")
            return

        self._end_cruise()

        now_sec: float = self._now_sec()
        if self._park_mode.activate(now_sec):
            self._node.get_logger().info("Park mode active; reversing train")

    def _now_sec(self) -> float:
        return float(self._node.get_clock().now().nanoseconds) * 1.0e-9

    def _cancel_park_mode(self) -> None:
        if self._park_mode.cancel():
            self._node.get_logger().info("Park mode cancelled")

    def _stop_train(self) -> None:
        self._end_cruise()
        self._last_logged_motor_duty_command = None
        self.output.stop(reset_direction=True)
        if self._ready and self._report_traction is not None:
            self._report_traction(None, False)

    def _enable_person_cruise(self) -> None:
        self._hold_speed = True
        self._node.get_logger().info(
            "Person detected in hallway right third; cruise enabled"
        )
        self.update_autonomous_train_control()

    def _disable_person_cruise(self) -> None:
        hold_speed_was_active: bool = self._hold_speed
        if hold_speed_was_active:
            self._hold_speed = False

        self._node.get_logger().info("Person left hallway right third; cruise disabled")

        if not self._park_mode.active:
            self._apply_train_command(0.0, boost_enabled=self._x_button)

    def _end_cruise(self) -> None:
        self._person_cruise.cancel()
        self._hold_speed = False

    def _on_peripheral_scan(self, peripheral_scan_msg: PeripheralScanMsg) -> None:
        peripheral: PeripheralInfoMsg

        # Check for newly connected joysticks
        for peripheral in peripheral_scan_msg.peripherals:
            # Translate parameters
            peripheral_address: str = peripheral.address

            # Look for joystick types
            if peripheral.type != PeripheralConstantsMsg.TYPE_JOYSTICK:
                continue

            # Update peripheral state
            self._joysticks[peripheral_address] = CONTROLLER_PROFILE

            # Open the joystick to capture input
            self._open_joystick(peripheral_address, CONTROLLER_PROFILE)

        # Check for disconnected joysticks
        joysticks_copy = self._joysticks.copy()
        for address, profile in joysticks_copy.items():
            found: bool = any(
                peripheral.address == address
                for peripheral in peripheral_scan_msg.peripherals
            )
            if not found:
                self._node.get_logger().debug(
                    f"Closing joystick {address} of type {profile}"
                )
                del self._joysticks[address]
                self._b_held.discard(address)
                self._report_stamps.pop(address, None)
                self.control.disconnect(address)
                if address == self.manual.owner:
                    self._expire_commands(time.monotonic())

    def _open_joystick(self, peripheral_address: str, controller_profile: str) -> None:
        # Create message
        capture_input_svc = CaptureInputSvc.Request()
        capture_input_svc.capture = 1
        capture_input_svc.peripheral_address = peripheral_address
        capture_input_svc.controller_profile = CONTROLLER_PROFILE

        # Call service
        future: rclpy.task.Future = self._capture_input_client.call_async(
            capture_input_svc
        )

        # Wait for result
        future.result()
