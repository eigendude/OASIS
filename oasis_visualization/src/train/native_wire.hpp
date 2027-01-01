/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "native_history.hpp"

#include <string_view>

namespace OASIS::TRAIN
{
// Station checks its installed grid on the same pixels used by MP.
// This is a consistency test, with no independent pose information.
struct StationGridCheck
{
  int64_t exposure; // ROS exposure time in ns
  bool aligned; // All onboard grid and contrast checks passed
};
StationGridCheck ReadStationGrid(std::string_view bytes, int64_t receipt);

// Compact producer v1, bound to the subscribed topic and the receiving
// DDS writer. Retain the original wire externally by digest.
struct NativeContact
{
  NativeUpdate update;
  std::string geometry, survey, registration, background;
  int64_t supportNs{};
  bool varianceReported{}, clocksOrdered{};
};

NativeContact ReadContact(std::string_view bytes,
                          uint8_t mask,
                          const std::string& writer,
                          int64_t receipt);

// A new lifetime cannot revise another writer's observations. A restart
// needs a newer exposure and a new producer generation.
struct NativeLifetime
{
  NativeEpoch epoch;
  int64_t latest{};
  bool Admit(const NativeUpdate& row);
};
} // namespace OASIS::TRAIN
