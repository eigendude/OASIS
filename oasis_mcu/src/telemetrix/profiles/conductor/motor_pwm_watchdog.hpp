/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdint.h>

namespace OASIS
{
namespace MotorPwmWatchdog
{
// D4 is only for the dedicated direction command
constexpr bool DirectionPin(uint8_t pin)
{
  return pin == 4;
}
void Direction(bool reverse);
// Uno D5 (OC0B) enables the conductor H-bridge.
constexpr uint8_t MOTOR_PIN = 5;
constexpr bool HandlesPin(uint8_t pin)
{
  return pin == MOTOR_PIN;
}

// Disarm until a complete, unexpired zero PWM frame arrives
#ifdef ENABLE_RAIL_SCAN
// A scan must also notice a short pulse which ends between ADC polls.
uint8_t Generation();
#endif
void Inhibit();
void BeginFrame();
void CheckFrameTimeout();
void Write(uint8_t duty);
} // namespace MotorPwmWatchdog
} // namespace OASIS
