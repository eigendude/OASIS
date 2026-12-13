################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Exclusive, supervised voltage sessions. All calls run on one executor."""

from __future__ import annotations

import math
import re
import secrets
from dataclasses import dataclass
from enum import IntEnum

from oasis_control.input.motor_voltage import NOMINAL_MOTOR_VOLTAGE
from oasis_control.traction.manual import ManualAuthority
from oasis_control.traction.output import Output


# All three leases expire within Station's existing 250 ms watchdog period
TIMEOUT_NS: int = 250_000_000
# Limit one ramp step to the nominal 50 ms executor tick after scheduling delays
STEP_NS: int = 50_000_000
# Reject wall-clock steps larger than 10 ms relative to the monotonic clock
CLOCK_TOLERANCE_NS: int = 10_000_000


class Operation(IntEnum):
    """Wire operations. Only PERMIT and WITHDRAW belong to the supervisor."""

    ACQUIRE = 1
    SET_VOLTAGE = 2
    HEARTBEAT = 3
    RELEASE = 4
    CANCEL = 5
    PERMIT = 6
    WITHDRAW = 7


@dataclass(frozen=True)
class Limits:
    """Startup policy with independent, operator-pinned DDS writers."""

    enabled: bool = False
    # Lowercase hex for separate 16-byte Fast DDS publisher GIDs
    driver: str = ""
    supervisor: str = ""
    # Symmetric command ceiling in V, never above nominal manual voltage
    max_voltage: float = 3.0
    # Positive slew limits in V/s for increasing and decreasing magnitude
    acceleration: float = 1.0
    deceleration: float = 2.0

    def __post_init__(self) -> None:
        """Reject invalid startup policies before hardware initialization."""
        if not self.enabled:
            return
        for gid in (self.driver, self.supervisor):
            if not re.fullmatch("[0-9a-f]{32}", gid) or int(gid, 16) == 0:
                raise ValueError("Missing or invalid authorized publisher GID")
        if self.driver == self.supervisor:
            raise ValueError("Supervisor and driver must be distinct writers")
        for value in (self.max_voltage, self.acceleration, self.deceleration):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Expected finite positive voltage and slew limits")
        if self.max_voltage > NOMINAL_MOTOR_VOLTAGE:
            raise ValueError("Autonomous limit exceeds nominal voltage")


@dataclass(frozen=True)
class Command:
    """One request and its transport metadata, before any trust checks."""

    operation: int
    # Station epoch for supervisor and acquisition, session for other requests
    token: str
    # Positive, strictly increasing per publisher
    sequence: int
    # Signed volts, zero except on SET_VOLTAGE
    voltage: float
    # Header creation time and DDS write time in Unix ns
    stamp_ns: int
    source_ns: int
    # Transport-derived GID in lowercase hex
    writer: str


@dataclass(frozen=True)
class Observation:
    """Station-local inputs sampled on every tick and request."""

    # Monotonic time for all deadlines and Unix time for transport age
    now_ns: int
    wall_ns: int
    # Nonempty reason blocks ownership and stops an active session
    inhibit: str = ""
    # Cumulative driver and feedback fault count catches short transients
    faults: int = 0


class Control:
    """Single-owner arbiter. Only a tick can write nonzero autonomous duty."""

    def __init__(self, output: Output, manual: ManualAuthority, limits: Limits) -> None:
        self.output: Output = output
        self.manual: ManualAuthority = manual
        self.limits: Limits = limits
        self.command: Command | None = None
        self.accepted: bool = False
        self.reason: str = "no_command"
        self.stop_reason: str = ""
        self._takeover: str = ""
        self.epoch: str = secrets.token_hex(16)
        self.session: str = ""
        self._permit: int = 0
        self._heartbeat: int = 0
        self._setpoint: int = 0
        self._last: dict[str, Command] = {}
        self._previous: Observation | None = None
        self._step_ns: int = 0
        self._ramp: float = 0.0

    @property
    def owner(self) -> str:
        if self.session:
            return "autonomous"
        return "manual" if self.manual.owner else "none"

    @property
    def permitted(self) -> bool:
        return self._permit != 0

    def revoke(self, reason: str) -> None:
        """Invalidate authority before attempting an immediate software zero."""
        active: bool = bool(self.session)
        self.session = ""
        self.epoch = secrets.token_hex(16)
        self._permit = self._heartbeat = self._setpoint = 0
        self._ramp = 0.0
        if active:
            self.stop_reason = reason
            self.manual.neutral.clear()
            self.output.stop()

    @property
    def takeover(self) -> bool:
        return bool(self._takeover)

    def disconnect(self, address: str) -> None:
        self.manual.neutral.pop(address, None)
        if address == self._takeover:
            self._takeover = ""
        if address == self.manual.owner:
            self.manual.deadline = 0.0

    def accept_manual(
        self, address: str, neutral: bool, now: float, deadline: float, interlock: bool
    ) -> bool:
        """Require a fresh neutral from the controller that interrupted a lease."""
        if not neutral and (self.session or self.permitted):
            self._takeover = address
            self.manual.neutral.clear()
            self.revoke("manual_takeover")
        if self._takeover:
            if not neutral or self._takeover != address:
                self.manual.reason = "neutral_required"
                return False
            self._takeover = ""

        accepted: bool = self.manual.accept(address, neutral, now, deadline, interlock)
        if self.limits.enabled and not neutral and not self.manual.owner:
            # Held input before acquisition also blocks a pending supervisor
            self._takeover = address
        return accepted

    def _check(self, state: Observation) -> str:
        previous: Observation | None = self._previous
        self._previous = state
        if not self.limits.enabled:
            return "disabled"
        if state.inhibit:
            return state.inhibit
        if self.manual.owner:
            return "manual_owner"
        if self.takeover:
            return "neutral_required"
        if previous is not None:
            elapsed: int = state.now_ns - previous.now_ns
            skew: int = state.wall_ns - previous.wall_ns - elapsed
            if elapsed < 0 or abs(skew) > CLOCK_TOLERANCE_NS:
                return "clock_jump"
            if state.faults != previous.faults:
                return "hardware_fault"
        if self.permitted and state.now_ns >= self._permit:
            return "supervision_timeout"
        if self.session:
            if state.now_ns >= self._heartbeat:
                return "heartbeat_timeout"
            if state.now_ns >= self._setpoint:
                return "command_timeout"
        return ""

    def _validate(self, cmd: Command, state: Observation) -> str:
        if min(cmd.stamp_ns, cmd.source_ns) <= 0 or not (
            0 <= state.wall_ns - cmd.stamp_ns < TIMEOUT_NS
            and 0 <= state.wall_ns - cmd.source_ns < TIMEOUT_NS
        ):
            return "stale_or_future"
        prev: Command | None = self._last.get(cmd.writer)
        if cmd.sequence <= 0 or (
            prev
            and (
                cmd.sequence <= prev.sequence
                or cmd.stamp_ns <= prev.stamp_ns
                or cmd.source_ns <= prev.source_ns
            )
        ):
            return "out_of_order"
        self._last[cmd.writer] = cmd
        if not math.isfinite(cmd.voltage) or (
            cmd.operation != Operation.SET_VOLTAGE and cmd.voltage != 0
        ):
            return "invalid_voltage"
        if cmd.writer == self.limits.supervisor:
            if cmd.operation not in (Operation.PERMIT, Operation.WITHDRAW):
                return "wrong_role"
            return "" if cmd.token == self.epoch else "wrong_epoch"
        if cmd.operation == Operation.ACQUIRE:
            if self.session:
                return "already_owned"
            if cmd.token != self.epoch:
                return "wrong_epoch"
            return "" if self.permitted else "no_supervision"
        if cmd.operation not in (
            Operation.SET_VOLTAGE,
            Operation.HEARTBEAT,
            Operation.RELEASE,
            Operation.CANCEL,
        ):
            return "invalid_operation"
        return "" if self.session and cmd.token == self.session else "wrong_session"

    def receive(self, cmd: Command, state: Observation) -> bool:
        """Check existing deadlines before considering any renewal."""
        self.command = cmd
        self.accepted = False
        self.reason = self._check(state)
        if self.reason:
            if (
                self.permitted
                or self.limits.enabled
                and cmd.writer in (self.limits.driver, self.limits.supervisor)
            ):
                self.revoke(self.reason)
            return False
        if cmd.writer not in (self.limits.driver, self.limits.supervisor):
            self.reason = "unauthorized"
            if not cmd.writer or (self.session and cmd.token == self.session):
                self.revoke(self.reason)
            return False
        self.reason = self._validate(cmd, state)
        if self.reason:
            self.revoke(self.reason)
            return False

        age: int = state.wall_ns - min(cmd.stamp_ns, cmd.source_ns)
        deadline: int = state.now_ns + TIMEOUT_NS - age
        op: int = cmd.operation
        if op == Operation.PERMIT:
            self._permit = deadline
        elif op == Operation.ACQUIRE:
            self.manual.neutral.clear()
            self.output.stop()
            self.session = secrets.token_hex(16)
            self._step_ns = state.now_ns
            self._heartbeat = self._setpoint = deadline
        elif op == Operation.SET_VOLTAGE:
            self._setpoint = deadline
            self.output.request = cmd.voltage / NOMINAL_MOTOR_VOLTAGE
            limit: float = self.limits.max_voltage
            if self.output.limited == 0 and self._ramp == 0:
                self._step_ns = state.now_ns
            self.output.limited = max(-limit, min(limit, cmd.voltage))
        elif op == Operation.HEARTBEAT:
            self._heartbeat = deadline
        else:
            self.revoke(Operation(op).name.lower())
        self.accepted = True
        self.reason = "accepted"
        return True

    def tick(self, state: Observation) -> None:
        reason: str = self._check(state)
        if reason:
            if self.permitted:
                self.revoke(reason)
            return
        if not self.session:
            return

        dt: float = min(state.now_ns - self._step_ns, STEP_NS) * 1e-9
        self._step_ns = state.now_ns
        goal: float = self.output.limited
        if goal * self._ramp < 0:
            goal = 0.0
        rate: float = (
            self.limits.acceleration
            if abs(goal) > abs(self._ramp)
            else self.limits.deceleration
        )
        step: float = rate * dt
        self._ramp = max(self._ramp - step, min(self._ramp + step, goal))
        self.output.apply(self._ramp, self.output.reverse)
