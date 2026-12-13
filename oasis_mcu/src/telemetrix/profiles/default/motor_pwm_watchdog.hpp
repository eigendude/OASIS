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
constexpr bool DirectionPin(uint8_t)
{
  return false;
}
inline void Direction(bool)
{
}
// Profiles without a traction motor use ordinary Telemetrix pin writes.
constexpr bool HandlesPin(uint8_t)
{
  return false;
}
inline void Inhibit()
{
}
inline void BeginFrame()
{
}
inline void CheckFrameTimeout()
{
}
inline void Write(uint8_t)
{
}
} // namespace MotorPwmWatchdog
} // namespace OASIS
