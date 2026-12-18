################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Native Station streams. All subscriptions are volatile observations."""

from __future__ import annotations


INPUT: str = "/oasis/megapegasus/input"
IMU: str = f"{INPUT}/imu"
CHECKERBOARD: str = "/oasis/station/checkerboard_status"
CONDUCTOR: str = "/oasis/station/conductor_state"
TRACTION: str = "/oasis/station/traction_state"
TRACTION_EVENT: str = "/oasis/station/traction_event"
STATUS: str = "/oasis/station/traction_status"
ESTOP: str = "/oasis/station/estop"
KID: str = "/oasis/station/kid_mode"
SUPPLY: str = "/oasis/station/supply_voltage"
VOLTAGE: str = "/oasis/station/traction_voltage"
METERS: tuple[str, str] = (
    "/oasis/station/power/power_meter_0",
    "/oasis/station/power/power_meter_1",
)
ADC: str = "/oasis/conductor/analog_readings"
DIGITAL: str = "/oasis/conductor/digital_reading"
PWM: str = "/oasis/conductor/pwm_write_cmd"
DIRECTION: str = "/oasis/conductor/digital_write_cmd"

TOPICS: dict[str, str] = {
    INPUT: "oasis_msgs/msg/PeripheralInput",
    IMU: "sensor_msgs/msg/Imu",
    CHECKERBOARD: "std_msgs/msg/Bool",
    CONDUCTOR: "oasis_msgs/msg/ConductorState",
    TRACTION: "oasis_msgs/msg/TractionState",
    ESTOP: "std_msgs/msg/Bool",
    KID: "std_msgs/msg/Bool",
    SUPPLY: "std_msgs/msg/Float32",
    VOLTAGE: "std_msgs/msg/Float32",
    METERS[0]: "oasis_msgs/msg/PowerMeter",
    METERS[1]: "oasis_msgs/msg/PowerMeter",
    ADC: "oasis_msgs/msg/AnalogReadings",
    DIGITAL: "oasis_msgs/msg/DigitalReading",
    PWM: "oasis_msgs/msg/PWMWriteCommand",
    DIRECTION: "oasis_msgs/msg/DigitalWriteCommand",
}

# Idle pins, repeated writes and the optional supervisor may be silent
EVENT_TOPICS: frozenset[str] = frozenset(
    (DIGITAL, PWM, DIRECTION, STATUS, TRACTION_EVENT)
)
