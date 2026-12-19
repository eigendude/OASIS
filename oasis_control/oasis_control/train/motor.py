################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Forward-only adapter for Station's existing serialized writer. No ROS node."""

from __future__ import annotations

import time
from dataclasses import replace
from typing import TYPE_CHECKING

from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.measurement.electrical import MOTOR_DUTY_CYCLE_PER_VOLT
from oasis_control.measurement.electrical import bridge_count
from oasis_control.measurement.electrical import center_mv
from oasis_control.train.control import DISPATCH
from oasis_control.train.control import WATCHDOG
from oasis_control.train.control import Controller
from oasis_control.train.control import Decision
from oasis_control.train.control import Inputs
from oasis_control.train.control import Limits
from oasis_control.train.control import Motion
from oasis_control.train.objective import Objective


if TYPE_CHECKING:
    from oasis_control.lego_models.station_manager import StationManager


class MotorAdapter:
    """Called exclusively by StationInput, in its manual/E-stop callback group."""

    def __init__(
        self,
        manager: StationManager,
        controller: Controller | Motion | Objective,
        qualified: frozenset[int],
    ) -> None:
        self.controller: Controller | Objective = (
            Objective(controller) if isinstance(controller, Motion) else controller
        )
        self.motion: Motion = self.controller.motion
        limits: Limits = self.motion.limits
        counts: set[int] = (
            {s.pwm for s in controller.study.settings}
            if isinstance(controller, Controller)
            else set()
        )
        counts.update((limits.start, limits.loaded, limits.approach, limits.crawl))
        if self.motion.last is not None or self.motion.pwm:
            raise ValueError("Need a fresh controller at zero")
        if not counts <= qualified or (
            isinstance(controller, Controller)
            and not counts <= limits.model.speeds.keys()
        ):
            raise ValueError("Missing qualified drive setting")
        self.duty: dict[int, float] = {0: 0.0}
        for n in counts:
            volts: float = center_mv(n) / 1000
            if not 0 < volts <= MAX_MOTOR_VOLTAGE or bridge_count(volts) != n:
                raise ValueError("Invalid Station voltage request")
            self.duty[n] = volts * MOTOR_DUTY_CYCLE_PER_VOLT
        self.manager: StationManager = manager
        self.armed_at: float | None = None
        self.sent: float | None = None

    def stop(self) -> None:
        self.armed_at = None
        self.manager.set_motor_pwm(0.0, False, renew=True)

    def tick(self, i: Inputs) -> Decision:
        """Decide once, check elapsed monotonic time again at dispatch."""
        m: Motion = self.motion
        # Rest can predate a restored endpoint. Establish D4 and send
        # fresh zero before allowing the supervisor to enter launch
        if not m.pwm and (
            self.armed_at is None
            or not i.rail
            or i.rail.source <= self.armed_at
            or (m.rail.last and i.rail.source <= m.rail.last.source)
            or i.rail.done is None
            or not 0 <= i.rail.source <= i.rail.received <= i.rail.done <= i.now
        ):
            i = replace(i, clear=False)
        d: Decision = self.controller.propose(i)
        proposed: int = d.pwm
        now: float = time.monotonic()
        late: bool = not 0 <= now - i.now < DISPATCH
        if (
            late
            or not i.endpoint
            or not i.authority
            or (self.sent is not None and not 0 <= now - self.sent < WATCHDOG)
        ):
            self.armed_at = None
        self.sent = now
        if d.pwm:
            if d.pwm not in self.duty:
                d = m.stop(i.now, "unqualified", terminal=True)
            elif self.armed_at is None:
                d = m.stop(i.now, "scheduler" if late else "endpoint")
            elif m.rail.age(now) >= WATCHDOG or m.feed.age(now) >= WATCHDOG:
                # A valid decision may wait for CPU past the source deadline
                self.armed_at = None
                d = m.stop(now, "feedback" if m.rail.age(now) >= WATCHDOG else "feed")
        if (
            self.armed_at is None
            and not late
            and i.endpoint
            and i.authority
            and d.phase in ("acquire", "recover")
            and m.zero is not None
            and m.fresh_rail
            and m.rail.age(now) < WATCHDOG
        ):
            # Establish forward direction at measured zero and send a new
            # zero after D4 invalidates the manager's cached D5 command
            self.manager.set_motor_direction(False)
            self.manager.set_motor_pwm(0.0, False)
            self.armed_at = time.monotonic()
        else:
            self.manager.set_motor_pwm(self.duty[d.pwm], False, renew=bool(d.pwm))
        sent: float = time.monotonic()
        return self.controller.commit(sent, replace(d, proposed=proposed, sent_at=sent))
