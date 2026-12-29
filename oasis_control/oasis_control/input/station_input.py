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

import math
import os
import time
from pathlib import Path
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
from oasis_control.measurement.electrical import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.measurement.support import Row
from oasis_control.ros.publishers import identities
from oasis_control.train.supervision import FRESH_NS
from oasis_control.train.supervision import Channel
from oasis_drivers.ros.event_callbacks import subscription_event_callbacks
from oasis_drivers.telemetrix.motor_window import writer_id
from oasis_msgs.msg import CameraScene as CameraSceneMsg
from oasis_msgs.msg import PeripheralConstants as PeripheralConstantsMsg
from oasis_msgs.msg import PeripheralInput as PeripheralInputMsg
from oasis_msgs.msg import PeripheralScan as PeripheralScanMsg
from oasis_msgs.srv import CaptureInput as CaptureInputSvc


################################################################################
# Input parameters
################################################################################


# The Kodi controller profile that peripheral input is translated to
CONTROLLER_PROFILE = "game.controller.default"

# Unitless command cap while X is pressed, derived from the boosted voltage
# target divided by the nominal voltage target
MAX_BOOSTED_TRAIN_COMMAND: float = MAX_MOTOR_VOLTAGE / NOMINAL_MOTOR_VOLTAGE

# Motor duty commands below this magnitude are treated as stopped
MOTOR_EPSILON: float = 0.001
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
        *,
        stop_file: Optional[Path] = None,
    ) -> None:
        """
        Initialize resources.
        """
        # Construction parameters
        self._node = node
        self._station_manager: StationManager = station_manager
        self._park_mode: TrainParkMode = park_mode

        # Initialize peripheral state
        self._joysticks: Dict[str, str] = {}

        # MCU configuration spins ROS callbacks before the watchdog is running
        self._ready: bool = False
        self.channel: Channel | None = None
        self.channel_fault: bool = False
        self.input_events: list[Row] = []
        self._pad_scan: tuple[str, bytes, tuple[str, ...]] | None = None
        self._scan_source: bytes = b""
        self._last_pad: tuple[int, float, float] = (0, 0, 0)
        self._pad_source: tuple[str, bytes] = ("", b"")
        self._lease: str = ""
        self._lease_reverse: bool = False
        self._handoff_pad: str = ""
        self._handoff_deadline: float = 0

        # Initialize input state
        self._controller_deadline = 0.0
        self._controller_owner = ""
        self._report_stamps: dict[str, int] = {}
        self._b_held: set[str] = set()
        self._neutral_deadlines: dict[str, float] = {}
        self._neutral_since: dict[str, tuple[float, int]] = {}
        self._devices: dict[str, tuple[str, int, int]] = {}
        self._stop_pads: set[str] = set()
        self._scan_ns: int = 0
        self._scan_deadline: float = 0
        self._stop_file: Optional[Path] = stop_file
        self._estop: bool = stop_file is not None and os.path.lexists(stop_file)
        self._awaiting_neutral: bool = False
        self._estop_release_stamp_ns: int = time.time_ns() if self._estop else 0
        self._clear_after: dict[str, float] = {}
        self._connected_ns: dict[str, int] = {}
        self._last_input_ns: int = 0
        self.interlock_generation: int = 0
        self.stop_timing: dict[str, int] = {}
        self._last_scene_stamp_ns: int = 0
        self._scene_deadline = 0.0
        self._scene_needs_clear = True
        self._magnitude: float = 0.0
        self._reverse: bool = False  # True if magnitude is in reverse (high DIR pin)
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
            callback=self._read_input,
            qos_profile=qos_profile,
            event_callbacks=subscription_event_callbacks(),
        )
        self._peripherals_sub: rclpy.subscription.Subscription[PeripheralScanMsg] = (
            self._node.create_subscription(
                msg_type=PeripheralScanMsg,
                topic=SUBSCRIBE_PERIPHERALS,
                callback=self._read_scan,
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
    def magnitude(self) -> float:
        return self._magnitude

    @property
    def reverse(self) -> bool:
        return self._reverse

    def initialize(self) -> bool:
        # A restarted producer can inherit either D4 state. Do not select
        # a direction while the prior movement's rest is unresolved
        self._station_manager.set_motor_pwm(0.0, False)
        self._ready = True
        return True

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
    def manual_owner(self) -> str:
        return self._controller_owner

    @property
    def supervisor(self) -> str:
        """Identify one fresh neutral pad with a mapped B on the live input path."""
        now: float = time.monotonic()
        if (
            self._estop
            or self._awaiting_neutral
            or self._controller_owner
            or now >= self._scan_deadline
            or self._peripheral_input_sub.get_publisher_count() != 1
            or self._peripherals_sub.get_publisher_count() != 1
        ):
            return ""
        ready: list[str] = [
            address for address in self._stop_pads if self._stable(address, now)
        ]
        return ready[0] if len(ready) == 1 else ""

    def _stable(self, address: str, now: float) -> bool:
        # Require a full command lease in both clocks. A burst of delayed
        # reports cannot release the owner, nor can the passage of time alone
        start: tuple[float, int] | None = self._neutral_since.get(address)
        return (
            start is not None
            and now < self._neutral_deadlines.get(address, 0)
            and now - start[0] >= COMMAND_TIMEOUT_SEC
            and (self._report_stamps[address] - start[1]) * 1e-9 >= COMMAND_TIMEOUT_SEC
        )

    def require_neutral(self) -> None:
        """Check writer availability without acquiring it or issuing a command."""
        if self._estop:
            raise RuntimeError("Station E-stop latched")
        if (
            not self._ready
            or self._lease
            or self._controller_owner
            or self._awaiting_neutral
            or self._kid_mode
            or self._person_cruise.active
            or self._park_mode.active
            or self._hold_speed
            or self._magnitude
            or self._reverse
        ):
            raise RuntimeError("Station writer is unavailable")

    @property
    def parking(self) -> bool:
        return self._park_mode.active

    @property
    def leased(self) -> bool:
        return bool(self._lease)

    def bind_stop(self, session: int) -> None:
        """Pin the current stop path at admission. No button edge is required."""
        self.channel = self.stop_path(session)
        self.channel_fault = False
        self.input_events = []

    def stop_path(self, session: int) -> Channel:
        """Check the current mapped B path without claiming or refreshing it."""
        self.require_neutral()
        address: str = self.supervisor
        stamp, receipt, deadline = self._last_pad
        if (
            self.channel
            or not address
            or not self._pad_scan
            or self._pad_scan[0] != address
            or self._pad_source[0] != address
            or self._report_stamps.get(address) != stamp
        ):
            raise RuntimeError("Need one captured DualSense")
        _, scan, connections = self._pad_scan
        source: bytes = self._pad_source[1]
        current: Channel = Channel(
            session, address, source, scan, connections, stamp, receipt, deadline
        )
        if (
            not source
            or not scan
            or source[:12] != scan[:12]
            or not connections
            or connections != self._connections()
            or not current.alive(time.monotonic(), time.time_ns())
        ):
            raise RuntimeError("Unverified DualSense stop channel")
        return current

    def _channel_live(self) -> bool:
        now: float = time.monotonic()
        return bool(
            self.channel
            and self.channel.alive(now, time.time_ns())
            and now < self._scan_deadline
            and self._peripheral_input_sub.get_publisher_count() == 1
            and self._peripherals_sub.get_publisher_count() == 1
        )

    def _record_input(self, channel: Channel, cause: str, **values: object) -> None:
        # Only edges and faults enter the next journal batch. Preserve the
        # last event and flag overflow even under a burst of callbacks.
        item: Row = dict(channel.status(), cause=cause, **values)
        if len(self.input_events) >= 16:
            item["dropped"] = self.input_events.pop().get("dropped", 0) + 1
        self.input_events.append(item)

    def _lost_channel(self, cause: str = "channel_expired", **values: object) -> None:
        if self.channel:
            prior: Channel = self.channel
            self.channel_fault = True
            self.channel = None
            if self._lease or self._handoff_pad:
                self.protect()
            else:
                self._interlock(time.time_ns())
            self._record_input(prior, cause, observed_ns=time.time_ns(), **values)

    def _connections(self) -> tuple[str, ...]:
        # Kodi creates a separate motion publisher for each connection,
        # including replacement at the same address. Subscribe to no IMU.
        for topic, gid in (
            ("input", self._pad_source[1]),
            ("peripherals", self._scan_source),
        ):
            nodes = identities(self._node, "/oasis/megapegasus/" + topic)
            if nodes != [("kodi_megapegasus", "/oasis", gid)]:
                return ()
        return tuple(
            sorted(
                endpoint.hex()
                for name, namespace, endpoint in identities(
                    self._node, "/oasis/megapegasus/input/imu"
                )
                if name == "kodi_megapegasus" and namespace == "/oasis"
            )
        )

    def _read_scan(
        self, msg: PeripheralScanMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        gid: bytes = writer_id(info.get("publisher_gid"))
        matches: list[str] = [
            p.address
            for p in msg.peripherals
            if p.type == PeripheralConstantsMsg.TYPE_JOYSTICK
            and (p.vendor_id, p.product_id) == (1356, 3302)
        ]
        self._pad_scan = None
        self._scan_source = gid
        if (
            len(matches) == 1
            and sum(p.address == matches[0] for p in msg.peripherals) == 1
            and msg.header.frame_id == "megapegasus"
            and gid
            and stamp > self._scan_ns
            and 0 <= time.time_ns() - stamp < 2_000_000_000
        ):
            if any(
                p.address == matches[0]
                and p.name == "DualSense Wireless Controller"
                and p.capturing_input == 1
                and p.controller_profile == "game.controller.ps4.dualshock4"
                for p in msg.peripherals
            ):
                self._pad_scan = (matches[0], gid, self._connections())
        g: Channel | None = self.channel
        if g and (
            self._pad_scan != (g.address, g.scan, g.connections)
            or not self._channel_live()
        ):
            self._lost_channel(
                (
                    "scan_changed"
                    if self._pad_scan != (g.address, g.scan, g.connections)
                    else "scan_expired"
                ),
                scan_ns=stamp,
                observed_gid=gid.hex(),
                addresses=matches,
                observed_connections=self._pad_scan[2] if self._pad_scan else (),
            )
        self._on_peripheral_scan(msg)

    def poll_inputs(self) -> None:
        """Take pending reports on their original readers before a due pass."""
        # Bound an input burst by the same per-turn work limit as commands.
        # Excess samples stay on their original subscriptions.
        for sub, message, callback in (
            (self._peripheral_input_sub, PeripheralInputMsg, self._read_input),
            (self._peripherals_sub, PeripheralScanMsg, self._read_scan),
        ):
            with sub.handle:
                for _ in range(16):
                    pair = sub.handle.take_message(message, False)
                    if pair is None:
                        break
                    callback(*pair)

    def _read_input(
        self, msg: PeripheralInputMsg, info: rclpy.subscription.MessageInfo
    ) -> None:
        now: float = time.monotonic()
        wall: int = time.time_ns()
        stamp: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if any(b.name == "b" and b.pressed for b in msg.digital_buttons):
            if self.channel:
                prior: Channel = self.channel
                self._press_stop(msg.address, stamp, False)
                self._record_input(
                    prior,
                    "emergency_stop",
                    report_ns=stamp,
                    receipt_ns=wall,
                    report_address=msg.address,
                )
                return
        elif self.channel or (self._pad_scan and msg.address == self._pad_scan[0]):
            gid: bytes = writer_id(info.get("publisher_gid"))
            mapped: bool = (
                msg.name == "DualSense Wireless Controller"
                and msg.controller_profile == CONTROLLER_PROFILE
                and msg.header.frame_id == "megapegasus"
                and bool(gid)
                and stamp > self._report_stamps.get(msg.address, 0)
                and sum(b.name == "b" for b in msg.digital_buttons) == 1
                and sorted(b.name for b in msg.analog_buttons)
                == ["lefttrigger", "righttrigger"]
                and sorted(b.name for b in msg.analog_sticks)
                == ["leftstick", "rightstick"]
                and all(math.isfinite(b.magnitude) for b in msg.analog_buttons)
                and all(
                    math.isfinite(s.y) and math.isfinite(s.x) for s in msg.analog_sticks
                )
                and 0 <= wall - stamp < FRESH_NS
            )
            g: Channel | None = self.channel
            if g:
                loss: str = ""
                if not mapped:
                    loss = "invalid_report"
                elif msg.address != g.address or gid != g.source:
                    loss = "identity_changed"
                elif not self._channel_live() or not g.advance(now, wall, stamp):
                    loss = "channel_expired"
                if loss:
                    self._lost_channel(
                        loss,
                        report_ns=stamp,
                        receipt_ns=wall,
                        report_address=msg.address,
                        observed_gid=gid.hex(),
                        report_age_ns=wall - stamp,
                        frame=msg.header.frame_id,
                        profile=msg.controller_profile,
                        controller=msg.name,
                        b_count=sum(b.name == "b" for b in msg.digital_buttons),
                        triggers=[b.name for b in msg.analog_buttons],
                        sticks=[s.name for s in msg.analog_sticks],
                    )
                    return
            self._pad_source = (msg.address, gid if mapped else b"")
            self._last_pad = (stamp, now, now + (FRESH_NS - (wall - stamp)) / 1e9)
        self._on_peripheral_input(msg)

    def acquire(self) -> None:
        """Claim this callback group only from fresh, supervised neutral."""
        self.require_neutral()
        if self.channel and not self._channel_live():
            raise RuntimeError("Stop input lost")
        pad: str = self.supervisor
        if not pad or not self._station_manager.single_writer:
            raise RuntimeError("Missing neutral pad or sole writer")
        self._lease_reverse = False
        self._station_manager.set_motor_pwm(0.0, False, renew=True)
        self._lease = pad

    def select_direction(self, reverse: bool, deadline: float) -> None:
        """Owner has verified physical rest and fresh unpowered feedback."""
        self.check_lease(deadline)
        if not self.channel or self._station_manager.motor_duty_cycle:
            raise RuntimeError("Need resident authority and zero demand")
        self._station_manager.set_motor_direction(reverse)
        self._lease_reverse = reverse

    def release(self) -> None:
        """Withdraw even if a previous publish failed after reaching DDS."""
        if not self._handoff_pad:
            self.channel = None
        if self._lease:
            self._lease = ""
            # A queued pre-release report cannot rearm or start a latched mode
            self._interlock(time.time_ns())
            self._station_manager.set_motor_pwm(0.0, self._lease_reverse, renew=True)

    def hold_for_zero(self) -> None:
        """Keep all motion interlocked across release and zero verification."""
        self._handoff_pad = self._lease
        self._handoff_deadline = (
            self.channel.deadline
            if self.channel
            else self._neutral_deadlines[self._lease]
        )

    def check_handoff(self) -> None:
        """Require live stop input even while neutral cannot arm motion."""
        if (
            self._estop
            or self._handoff_pad not in self._devices
            or time.monotonic() >= min(self._scan_deadline, self._handoff_deadline)
            or self._peripheral_input_sub.get_publisher_count() != 1
            or self._peripherals_sub.get_publisher_count() != 1
        ):
            raise RuntimeError("Lost stop input during withdrawal")

    def finish_handoff(self) -> None:
        """Discard even neutral reports produced during the zero recording."""
        self.check_handoff()
        self._handoff_pad = ""
        self._interlock(time.time_ns())

    def _interlock(self, stamp_ns: int) -> None:
        if not self._handoff_pad:
            self.channel = None
        self.interlock_generation += 1
        self._estop_release_stamp_ns = max(self._estop_release_stamp_ns, stamp_ns)
        self._awaiting_neutral = True
        self._neutral_since.clear()
        self._neutral_deadlines.clear()
        self._clear_after.clear()

    def _persist(self, stopped: bool) -> None:
        path: Path | None = self._stop_file
        if path is None:
            return
        if stopped:
            path.touch(mode=0o600)
        else:
            path.unlink(missing_ok=True)
        if stopped:
            self.stop_timing["touched_ns"] = time.monotonic_ns()
        parent: int = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(parent)
        finally:
            os.close(parent)

    def protect(self) -> None:
        """Latch before attempting withdrawal, even without a surviving lease."""
        self._estop = True
        self._handoff_pad = ""
        self._interlock(time.time_ns())
        self._magnitude = 0.0
        failure: BaseException | None = None
        try:
            if self._lease:
                self.release()
            elif self._ready:
                self._station_manager.set_motor_pwm(0.0, self._reverse)
        except BaseException as error:
            failure = error
            raise
        finally:
            self.stop_timing = {
                "zero_attempted_ns": time.monotonic_ns(),
                "withdraw_wall_ns": time.time_ns(),
            }
            try:
                self._persist(True)
            except BaseException as exc:
                if failure is None:
                    raise
                failure.add_note(f"Stop persistence: {exc!r}")
                raise failure from exc
            self.stop_timing["persisted_ns"] = time.monotonic_ns()

    def check_lease(self, deadline: float) -> None:
        """Check the current writer and source even on ticks without a write."""
        if self.channel:
            if not self._channel_live():
                raise RuntimeError("Stop input expired")
            # Neutral is an admission and handoff condition. The live
            # resident lease is bound to the verified emergency channel.
            if (
                self._lease != self.channel.address
                or self._controller_owner
                or self._estop
                or self._awaiting_neutral
            ):
                raise RuntimeError("Lost resident ownership")
        elif not self._lease or self._lease != self.supervisor:
            raise RuntimeError("Lost Station supervisor")
        if not self._station_manager.single_writer:
            raise RuntimeError("Lost sole Station writer")
        now: float = time.monotonic()
        if not now < deadline:
            raise RuntimeError(f"Expired Station deadline {deadline} at {now}")

    def dispatch(self, duty: float, deadline: float) -> float:
        """One fresh supervised write. No timer may replay a cached value."""
        try:
            if not 0 <= duty <= MAX_MOTOR_VOLTAGE * MOTOR_DUTY_CYCLE_PER_VOLT:
                raise RuntimeError("Invalid Station duty")
            self.check_lease(deadline)
            self._station_manager.set_motor_pwm(duty, self._lease_reverse, renew=True)
            return time.monotonic()
        except BaseException:
            self.release()
            raise

    def update_checkerboard_status(
        self,
        checkerboard_visible: bool,
    ) -> None:
        if self._estop or self._awaiting_neutral:
            return
        if self._park_mode.update_checkerboard_status(checkerboard_visible):
            self._stop_train()
            self._node.get_logger().info("Park mode complete; train parked")

    def _expire_commands(self, now: float) -> None:
        if self._controller_owner and now >= self._controller_deadline:
            self._controller_owner = ""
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
        if self.channel and not self._channel_live():
            self._lost_channel()
        self._expire_commands(time.monotonic())

    def update_autonomous_train_control(self) -> None:
        self.check_command_timeout()
        if self._estop or self._awaiting_neutral or self._kid_mode:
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
            or frame_ns <= self._last_scene_stamp_ns
        ):
            return
        if self._lease:
            return
        self._last_scene_stamp_ns = frame_ns
        self._scene_deadline = now + COMMAND_TIMEOUT_SEC - max(age, 0.0)
        if self._estop or self._awaiting_neutral:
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

    def _press_stop(self, address: str, stamp_ns: int, clear: bool) -> None:
        # Engagement has no trip-time or neutral prerequisite. Overlapping
        # presses consume every pending release, including on other pads.
        if address in self._b_held:
            return
        held: bool = bool(self._b_held)
        self._b_held.add(address)
        self._clear_after.clear()
        if not self._estop:
            self.protect()
            action: str = "engaged"
        elif clear and not held:
            # Invalidate even queued post-press motion before removing the
            # marker. Child mode is a restriction, not a motion request.
            self._interlock(max(time.time_ns(), stamp_ns))
            self._stop_train()
            self._cancel_park_mode()
            self._x_button = False
            self._controller_owner = ""
            self._controller_deadline = 0.0
            self._scene_needs_clear = True
            try:
                self._persist(False)
            except BaseException:
                self._persist(True)
                raise
            self._estop = False
            action = "cleared"
        else:
            return
        self._node.get_logger().info(
            f"Train E-stop {action} by {address} source_ns={stamp_ns} "
            f"barrier_ns={self._estop_release_stamp_ns} receipt_ns={self._last_input_ns}"
        )

    def _accept_driver_report(self, msg: PeripheralInputMsg) -> bool:
        address: str = msg.address
        now: float = time.monotonic()
        self._expire_commands(now)
        stamp_ns: int = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        wall: int = time.time_ns()
        if wall < self._last_input_ns:
            if self.channel:
                self._lost_channel(
                    "wall_regression",
                    previous_ns=self._last_input_ns,
                    receipt_ns=wall,
                    report_ns=stamp_ns,
                )
                return False
            self._interlock(self._last_input_ns)
            if self._lease:
                self.release()
            elif self._ready:
                self._cancel_park_mode()
                self._stop_train()
                self._controller_owner = ""
        self._last_input_ns = wall
        age: float = (wall - stamp_ns) * 1e-9
        previous_stamp: int = self._report_stamps.get(address, 0)
        b_down: bool = any(b.name == "b" and b.pressed for b in msg.digital_buttons)
        matches: bool = address not in self._devices or (
            msg.name == self._devices[address][0]
            and msg.controller_profile == CONTROLLER_PROFILE
        )
        if not matches:
            self._stop_pads.discard(address)
            self._neutral_since.pop(address, None)
            self._neutral_deadlines.pop(address, None)
        fresh: bool = -COMMAND_TIMEOUT_SEC < age < COMMAND_TIMEOUT_SEC
        if not matches or not fresh or stamp_ns <= previous_stamp:
            self._clear_after.pop(address, None)
            # Delayed B can only engage, never clear or grant control
            if b_down:
                self._press_stop(address, stamp_ns, False)
            return False
        self._report_stamps[address] = stamp_ns
        deadline: float = now + COMMAND_TIMEOUT_SEC - max(age, 0.0)
        past_barrier: bool = stamp_ns > max(
            self._estop_release_stamp_ns, self._connected_ns.get(address, 0)
        )
        eligible: bool = (
            self._ready
            and past_barrier
            and age >= 0
            and (address not in self._devices or now < self._scan_deadline)
        )
        mapped: bool = address not in self._devices or (
            any(b.name == "b" for b in msg.digital_buttons)
            and {"lefttrigger", "righttrigger"} <= {b.name for b in msg.analog_buttons}
        )
        # A mixed takeover and B can engage, never authorize a clear
        neutral: bool = (
            not any(b.pressed and b.name != "b" for b in msg.digital_buttons)
            and all(
                math.isfinite(b.magnitude) and abs(b.magnitude) <= MOTOR_EPSILON
                for b in msg.analog_buttons
            )
            and all(
                math.isfinite(stick.y) and abs(stick.y) <= MOTOR_EPSILON
                for stick in msg.analog_sticks
            )
        )
        if b_down:
            self._press_stop(
                address,
                stamp_ns,
                eligible
                and neutral
                and mapped
                and now < self._clear_after.get(address, 0),
            )
            return False
        if mapped:
            self._b_held.discard(address)
        self._clear_after.pop(address, None)
        if not self._ready or not past_barrier:
            return False
        if self._estop:
            if eligible and neutral and not self._b_held and mapped:
                self._clear_after[address] = deadline
            return False
        if self._handoff_pad:
            # B was handled above. Neither held controls nor a neutral sample
            # can authorize a command until the owner has verified withdrawal
            if (
                address == self._handoff_pad
                and mapped
                and eligible
                and now < self._handoff_deadline
            ):
                self._handoff_deadline = deadline
            return False
        if self._awaiting_neutral and not (eligible and mapped):
            return False
        if address == self._controller_owner:
            self._controller_deadline = deadline
        armed: bool = now < self._neutral_deadlines.get(address, 0)
        if not armed or not neutral:
            self._neutral_since.pop(address, None)
        if neutral:
            self._neutral_since.setdefault(address, (now, stamp_ns))
            self._neutral_deadlines[address] = deadline
        else:
            self._neutral_deadlines.pop(address, None)
        self._stop_pads.discard(address)
        if address in self._devices and neutral and mapped:
            self._stop_pads.add(address)
        if self._lease:
            if self.channel:
                channel: Channel = self.channel
                takeover: bool = False
                if not neutral and any(
                    b.pressed and b.name in ("a", "x") for b in msg.digital_buttons
                ):
                    # Use the existing manual traction combination. An isolated
                    # trigger, stick or mode key never commands the resident.
                    triggers: dict[str, float] = {
                        b.name: b.magnitude for b in msg.analog_buttons
                    }
                    takeover = (
                        abs(triggers["righttrigger"] - triggers["lefttrigger"])
                        >= MOTOR_EPSILON
                    )
                    if takeover:
                        self.release()
                if takeover or armed != neutral:
                    cause: str = (
                        "resident_neutral" if neutral else "resident_non_neutral"
                    )
                    self._record_input(
                        channel,
                        "manual_takeover" if takeover else cause,
                        receipt_ns=wall,
                        buttons=[b.name for b in msg.digital_buttons if b.pressed],
                        triggers={b.name: b.magnitude for b in msg.analog_buttons},
                        sticks={s.name: (s.x, s.y) for s in msg.analog_sticks},
                    )
            elif not neutral:
                self.release()
            return False
        if self._controller_owner and address != self._controller_owner:
            return False
        if self._awaiting_neutral:
            if not neutral:
                return False
            self._awaiting_neutral = False
            self._last_y_button = False
            self._last_start_button = False
            self._last_select_button = False

        if not self._controller_owner:
            if neutral or not armed:
                return False
            self.interlock_generation += 1
            self._controller_owner = address
            self._controller_deadline = deadline
            self._neutral_deadlines.clear()
            self._neutral_since.clear()
            self._node.get_logger().info(f"Manual train control claimed by {address}")
        elif (
            neutral
            and self._stable(address, now)
            and not (
                self._magnitude
                or self._reverse
                or self._hold_speed
                or self._kid_mode
                or self._person_cruise.active
                or self._park_mode.active
            )
        ):
            # Leave the neutral interlock armed for immediate takeover
            self._controller_owner = ""
            self._controller_deadline = 0
            self._node.get_logger().info(f"Manual train control released by {address}")
            return False
        return True

    def _on_peripheral_input(self, peripheral_input_msg: PeripheralInputMsg) -> None:
        if (
            peripheral_input_msg.address in self._joysticks
            and self._accept_driver_report(peripheral_input_msg)
        ):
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
        input_limit: float = MAX_BOOSTED_TRAIN_COMMAND if command_is_effective else 1.0
        unboosted_safe_train_command: float = max(
            -input_limit,
            min(command, input_limit),
        )

        # X scales the command toward the measured maximum voltage target
        safe_train_command: float = unboosted_safe_train_command
        if boost_enabled:
            safe_train_command *= MAX_BOOSTED_TRAIN_COMMAND

        safe_train_command = max(
            -MAX_BOOSTED_TRAIN_COMMAND,
            min(safe_train_command, MAX_BOOSTED_TRAIN_COMMAND),
        )

        reverse: bool = safe_train_command < 0.0 or (
            safe_train_command == 0.0 and reverse_when_stopped
        )
        target_motor_voltage: float = safe_train_command * NOMINAL_MOTOR_VOLTAGE
        motor_duty_command: float = (
            abs(target_motor_voltage) * MOTOR_DUTY_CYCLE_PER_VOLT
        )

        # Update direction
        if self._reverse != reverse:
            self._reverse = reverse

            self._node.get_logger().debug(
                f"Direction: {'backward' if reverse else 'forward'}"
            )

            self._station_manager.set_motor_direction(reverse)

        # Snap magnitude to 0 if nearby
        if motor_duty_command < MOTOR_EPSILON:
            motor_duty_command = 0.0

        if motor_duty_command == 0.0:
            target_motor_voltage = 0.0

        # Update magnitude
        self._magnitude = motor_duty_command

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
                f"cmd={safe_train_command:.3f} "
                f"duty={motor_duty_command:.3f}"
            )

        # HUD motor voltage is measured separately from ADC telemetry;
        # this value is only the H-bridge duty command
        self._station_manager.set_motor_pwm(motor_duty_command, self._reverse)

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
        self._magnitude = 0.0
        self._reverse = False
        self._last_logged_motor_duty_command = None

        # Stop and operator latch reset must never select a direction
        self._station_manager.set_motor_pwm(0.0, False, renew=True)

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
        stamp = peripheral_scan_msg.header.stamp
        ns: int = stamp.sec * 10**9 + stamp.nanosec
        age: float = (time.time_ns() - ns) * 1e-9
        # Kodi scans once per second. Allow one missed scan, and never
        # let a reordered removal erase a newer controller connection
        if ns <= self._scan_ns or not -COMMAND_TIMEOUT_SEC < age < 2:
            return
        self._scan_ns = ns
        now: float = time.monotonic()
        self._scan_deadline = now + 2 - max(age, 0)
        current: dict[str, tuple[str, int, int]] = {
            p.address: (p.name, p.vendor_id, p.product_id)
            for p in peripheral_scan_msg.peripherals
            if p.type == PeripheralConstantsMsg.TYPE_JOYSTICK
        }
        for address in list(self._joysticks):
            if address not in current or current[address] != self._devices.get(address):
                if self._handoff_pad == address:
                    self.protect()
                if self._lease == address:
                    self.release()
                self.interlock_generation += 1
                self._clear_after.clear()
                self._connected_ns.pop(address, None)
                del self._joysticks[address]
                self._b_held.discard(address)
                self._stop_pads.discard(address)
                self._report_stamps.pop(address, None)
                self._neutral_since.pop(address, None)
                self._neutral_deadlines.pop(address, None)
                if address == self._controller_owner:
                    self._controller_deadline = 0
                    self._expire_commands(now)
                self._node.get_logger().info(
                    f"Train controller removed or replaced at {address}"
                )
        for added in current.keys() - self._devices.keys():
            self._connected_ns[added] = max(ns, time.time_ns())
            self._clear_after.clear()
            self.interlock_generation += 1
        self._devices = current
        for address in current:
            self._joysticks[address] = CONTROLLER_PROFILE
            # Retry capture when reports disappear, even if Kodi retained
            # the address. Keep the working capture intact during a run
            if ns - self._report_stamps.get(address, 0) > COMMAND_TIMEOUT_SEC * 1e9:
                self._open_joystick(address, CONTROLLER_PROFILE)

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
