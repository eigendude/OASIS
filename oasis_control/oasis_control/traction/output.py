################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Shared voltage conversion and ordered software output to StationManager."""

from __future__ import annotations

import math
from typing import Protocol

from oasis_control.input.motor_voltage import MAX_MOTOR_VOLTAGE
from oasis_control.input.motor_voltage import NOMINAL_MOTOR_VOLTAGE


# Existing duty per volt from Station's measured 7.00 V calibration
MOTOR_DUTY_CYCLE_PER_VOLT: float = 0.020527
# Existing dimensionless deadband on both input and output duty
MOTOR_EPSILON: float = 0.001
# Ratio of boosted to nominal voltage for normalized manual requests
MAX_BOOSTED_TRAIN_COMMAND: float = MAX_MOTOR_VOLTAGE / NOMINAL_MOTOR_VOLTAGE


class Motor(Protocol):
    """Station's sole pin writer or an electrically disconnected test double."""

    def set_motor_direction(self, reverse: bool) -> None: ...
    def set_motor_pwm(self, target_magnitude: float, reverse: bool) -> None: ...


class Output:
    """Signed voltages, normalized request and absolute duty at the writer."""

    def __init__(self, motor: Motor) -> None:
        self.motor: Motor = motor
        self.request: float = 0.0
        self.limited: float = 0.0
        self.voltage: float = 0.0
        self.magnitude: float = 0.0
        self.reverse: bool = False

    def initialize(self) -> None:
        """Synchronize the physical direction command at zero before enabling input."""
        # The MCU and its bridge can retain reverse across a conductor
        # restart. Our local default alone says nothing about the pin.
        self.stop()
        self.motor.set_motor_direction(False)
        self.reverse = False

    def manual(
        self, command: float, boost: bool, reverse_when_stopped: bool, effective: bool
    ) -> None:
        # Park commands already include their launch profile and optional boost
        cap: float = MAX_BOOSTED_TRAIN_COMMAND
        limit: float = cap if effective else 1.0
        value: float = max(-limit, min(command, limit))
        if boost:
            value *= cap
        self.request = command
        self.limited = max(-cap, min(value, cap)) * NOMINAL_MOTOR_VOLTAGE
        self.apply(self.limited, reverse_when_stopped)

    def apply(self, voltage: float, reverse_when_stopped: bool = False) -> None:
        if not math.isfinite(voltage) or abs(voltage) > MAX_MOTOR_VOLTAGE:
            self.stop()
            raise ValueError("Invalid motor output")
        reverse: bool = voltage < 0 or (voltage == 0 and reverse_when_stopped)
        duty: float = abs(voltage) * MOTOR_DUTY_CYCLE_PER_VOLT
        if duty < MOTOR_EPSILON:
            duty = 0.0
            voltage = 0.0
        if self.reverse != reverse:
            if self.magnitude:
                self.motor.set_motor_pwm(0.0, self.reverse)
            self.motor.set_motor_direction(reverse)
            self.reverse = reverse
        self.motor.set_motor_pwm(duty, reverse)
        self.magnitude = duty
        self.voltage = voltage

    def stop(self, *, reset_direction: bool = False) -> None:
        self.request = self.limited = 0.0
        self.apply(0.0, self.reverse and not reset_direction)
