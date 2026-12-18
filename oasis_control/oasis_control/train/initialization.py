################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Human-assisted placement policy. No ROS or traction output dependencies."""

from __future__ import annotations

import math
from dataclasses import dataclass

from oasis_control.traction.reservation import Intent
from oasis_control.train.placement import FRESH_NS


# Budget for isolated startup and camera checks before a campaign request.
# This deadline never extends a lease, the confirmation or the motion budget.
CAMPAIGN_STANDBY_NS: int = 900_000_000_000
# The two-second dwell is evidence of readiness, never evidence of wheel speed
SETTLE_SECONDS: float = 2.0
# Near-zero differential voltage band in V, twice Station's 50 mV deadband
ZERO_VOLTS: float = 0.10
# Bound an unanswered confirmation to one minute after reserving zero output
CONFIRM_NS: int = 60_000_000_000


@dataclass(frozen=True)
class Transition:
    """Order within a session and timestamp each operator-facing state change."""

    session: str
    sequence: int
    phase: str
    reason: str
    monotonic_ns: int
    stamp_ns: int
    operator: str


class Initialization:
    """A pending request may observe manual driving but cannot command it."""

    def __init__(
        self,
        seconds: float = SETTLE_SECONDS,
        tolerance: float = ZERO_VOLTS,
        *,
        preapproved: bool = False,
        optional_pad: bool = False,
    ) -> None:
        if not math.isfinite(seconds) or seconds <= 0 or not 0 < tolerance <= 0.5:
            raise ValueError("Invalid settling period or zero voltage tolerance")
        if optional_pad and not preapproved:
            raise ValueError("Operator confirmation requires a controller")
        self.optional_pad = optional_pad
        self._online: bool | None = None
        self.preapproved: bool = preapproved
        self._consumed: bool = False
        self._neutral_stamp: int = 0
        self.dwell_ns: int = math.ceil(seconds * 1e9)
        self.tolerance: float = tolerance
        self.session: str = ""
        self.phase: str = "idle"
        self.operator: str = ""
        self.exclusive: bool = False
        self.authorized_ns: int = 0
        self.running: bool = False
        self.events: list[Transition] = []
        self.opened_wall: int = 0
        self._sequence: int = 0
        self._deadline: int = 0
        self._held: set[str] = set()
        self._condition: int = 0
        self._low: bool = False
        self._since: int | None = None
        self._reserved_ns: int = 0
        self._reserved_wall: int = 0
        self._interrupted: bool = False

    @property
    def consumed(self) -> bool:
        return self.preapproved and self._consumed

    def _enter(self, phase: str, reason: str, now: int, wall: int) -> None:
        self.phase = phase
        self._sequence += 1
        self.events.append(
            Transition(
                self.session, self._sequence, phase, reason, now, wall, self.operator
            )
        )

    def begin(self, session: str, now: int, wall: int, operator: str) -> None:
        self.session = session
        self.operator = operator
        self.opened_wall = wall
        self._neutral_stamp = 0
        self._sequence = self._deadline = self._condition = 0
        self._held.clear()
        self._since = None
        self._interrupted = False
        self._enter("positioning", "requested", now, wall)

    def end(self, reason: str, now: int, wall: int) -> None:
        self._consumed = True
        self._enter("idle", reason, now, wall)
        self.session = self.operator = ""
        self.exclusive = self.running = False
        self.authorized_ns = 0

    def _reposition(self, reason: str, now: int, wall: int) -> None:
        self.exclusive = False
        self.authorized_ns = 0
        self._since = None
        self._interrupted = False
        self._enter("positioning", reason, now, wall)

    def started(self, now: int, wall: int) -> None:
        self.running = True
        self._enter("running", "first_output", now, wall)

    def feedback(self, voltage: float) -> None:
        """Retain even brief excursions between executor ticks."""
        self._low = math.isfinite(voltage) and abs(voltage) <= self.tolerance
        if not self._low:
            self._since = None
            self._interrupted = self.exclusive

    def evidence(self, condition: int, voltage: float) -> None:
        """Nonzero condition identifies one uninterrupted starting board state."""
        if condition != self._condition:
            self._since = None
            self._interrupted = self.exclusive
            self._condition = condition
        self.feedback(voltage)

    def evaluate(self, now: int, wall: int, available: bool) -> str:
        """Evaluate at request time and again immediately before each tick."""
        # A running experiment ends on completion, withdrawal or a fault.
        # Only operator-bound sessions depend on the pad deadline.
        if self.consumed:
            return "authorization_consumed"
        if self.optional_pad:
            self._availability(now, wall)
        elif now >= self._deadline:
            self._since = None
            return "operator_timeout" if self.exclusive else ""
        if self.running:
            return ""
        if self.exclusive:
            if now - self._reserved_ns >= CONFIRM_NS:
                return "confirmation_timeout"
            if self._interrupted or not self._condition or not available:
                if self.preapproved:
                    return "readiness_lost"
                self._reposition("readiness_lost", now, wall)
            elif self.preapproved and self.phase == "ready":
                # Keep READY observable. Operator-bound batches require a
                # subsequent neutral report even without A confirmation.
                if now - self._reserved_ns >= 300_000_000 and (
                    self.optional_pad or self._neutral_stamp > self._reserved_wall
                ):
                    self.authorized_ns = wall
                    self._enter("confirmed", "preapproved_session", now, wall)
        elif not available or not self._condition or not self._low or self._held:
            self._since = None
        elif self._since is None:
            self._since = now
        elif now - self._since >= self.dwell_ns:
            self.exclusive = True
            self._reserved_ns = now
            self._reserved_wall = wall
            self._enter("ready", "settled", now, wall)
        return ""

    def _availability(self, now: int, wall: int) -> None:
        online = now < self._deadline
        if self._online != online:
            self._online = online
            self._enter(
                self.phase,
                "controller_online" if online else "controller_unavailable",
                now,
                wall,
            )

    def report(self, intent: Intent) -> str:
        """Consume confirmation only while reserved. Reject late renewals."""
        now: int = intent.now_ns
        wall: int = intent.wall_ns
        age: int = wall - intent.stamp_ns
        if self.optional_pad:
            # Control routes fresh, neutral-qualified takeover independently.
            if 0 <= age < FRESH_NS and intent.stamp_ns > self.opened_wall:
                self._deadline = max(self._deadline, now + FRESH_NS - age)
                self._availability(now, wall)
            return ""
        if now >= self._deadline:
            self._since = None
            if self.exclusive:
                return "operator_timeout"
        if not 0 <= age < FRESH_NS or intent.stamp_ns <= self.opened_wall:
            self._since = None
            return "operator_clock" if self.exclusive else ""
        if intent.neutral:
            self._held.discard(intent.address)
        else:
            self._held.add(intent.address)
            self._since = None
        if not self.exclusive:
            if not self.operator or not intent.neutral:
                self.operator = intent.address
            if self.operator == intent.address:
                self._deadline = now + FRESH_NS - age
            return ""
        if self.operator != intent.address:
            return "" if intent.neutral else "manual_takeover"
        self._deadline = now + FRESH_NS - age
        if self.running or self.preapproved:
            if not intent.neutral:
                return "manual_takeover"
            self._neutral_stamp = intent.stamp_ns
            return ""
        if not intent.clear or (self.authorized_ns and intent.confirm):
            self._reposition("manual_input", now, wall)
        elif intent.stamp_ns <= self._reserved_wall:
            if intent.confirm:
                self._reposition("held_confirmation", now, wall)
        elif self.phase == "ready" and intent.confirm:
            self._enter("pressed", "confirm_pressed", now, wall)
        elif self.phase == "pressed" and intent.neutral:
            self.authorized_ns = wall
            self._enter("confirmed", "confirm_released", now, wall)
        return ""
