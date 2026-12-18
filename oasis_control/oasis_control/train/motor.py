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


if TYPE_CHECKING:
    from oasis_control.lego_models.station_manager import StationManager


class MotorAdapter:
    """Called exclusively by StationInput, in its manual/E-stop callback group."""

    def __init__(
        self,
        manager: StationManager,
        controller: Controller | Motion,
        qualified: frozenset[int],
    ) -> None:
        self.motion: Motion = (
            controller.motion if isinstance(controller, Controller) else controller
        )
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
        self.controller: Controller | Motion = controller
        self.ready: bool = False
        self.sent: float | None = None

    def stop(self) -> None:
        self.ready = False
        self.manager.set_motor_pwm(0.0, False)

    def tick(self, i: Inputs) -> Decision:
        """Decide once, check elapsed monotonic time again at dispatch."""
        m: Motion = self.motion
        d: Decision
        if isinstance(self.controller, Controller):
            d = self.controller.tick(i)
        else:
            # One launch. A lower rolling test needs observed advance and
            # established output first. Stop on the first moving return
            d = m.step(i, m.limits.start)
            if m.retry or d.phase == "recover":
                d = m.stop(i.now, d.reason or "interrupted check", terminal=True)
            elif (
                d.pwm
                and m.pose.armed_at >= m.started
                and m.pose.forward >= m.pose.armed_at
            ):
                d = m.stop(i.now, "observed return", terminal=True)
            elif d.pwm and m.departed and m.response_since is not None:
                d = m.output(i.now, m.limits.approach)
        now: float = time.monotonic()
        late: bool = not 0 <= now - i.now < DISPATCH
        if (
            late
            or not i.endpoint
            or not i.authority
            or (self.sent is not None and not 0 <= now - self.sent < WATCHDOG)
        ):
            self.ready = False
        self.sent = now
        if d.pwm:
            if d.pwm not in self.duty:
                d = m.stop(i.now, "unqualified", terminal=True)
            elif not self.ready:
                d = m.stop(i.now, "scheduler" if late else "endpoint")
            else:
                self.manager.set_motor_pwm(self.duty[d.pwm], False, renew=True)
                return d
        self.manager.set_motor_pwm(0.0, False)
        if (
            not self.ready
            and not late
            and i.endpoint
            and i.authority
            and d.phase in ("acquire", "recover")
            and m.zero is not None
            and m.fresh_rail
        ):
            # Establish forward direction at measured zero and send a new
            # zero after D4 invalidates the manager's cached D5 command
            self.manager.set_motor_direction(False)
            self.manager.set_motor_pwm(0.0, False)
            self.ready = True
        return d
