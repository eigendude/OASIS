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
// Uno D5 (OC0B) enables the conductor H-bridge.
constexpr uint8_t MOTOR_PIN = 5;
constexpr bool HandlesPin(uint8_t pin)
{
  return pin == MOTOR_PIN;
}

void BeginFrame();
void CheckFrameTimeout();
void Write(uint8_t duty);
} // namespace MotorPwmWatchdog
} // namespace OASIS
