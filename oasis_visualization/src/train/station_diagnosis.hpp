/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "station_rim.hpp"

#include <array>
#include <string_view>
#include <vector>

namespace OASIS::TRAIN
{
// Exact producer evidence plus the unmodified HUD classification
struct StationDetail
{
  StationSupport support; // Exposure, map, generation, mount and v1 state
  std::string mode, survey, rail; // Original world_camera fields
  int64_t observed{}; // Original board observation, Unix ns
  std::array<double, 14> lens{}; // Row-major K and five distortion terms
  bool changing{}, confirmed{}; // Movement and full-board checks
  bool validLens{}; // All numerical fields finite
};
std::optional<StationDetail> ReadStationDetail(const std::string& raw);

// A false predicate is an observed failure. Absence means untested.
// These flags describe independent gates and never authorize a fix.
struct StationChecks
{
  int64_t exposure{}, map{}, generation{}, mount{}; // ns except mount interval ID
  std::string survey; // Expected SHA-256 of the T0 survey
  std::optional<std::array<double, 14>> lens; // Calibrated sensor plane
  std::optional<bool> measured, poseUsable, scene, contributed, geometry, agreement;
  std::optional<int64_t> observation, track; // Scene observation and estimate ns
  std::optional<Localization> summary; // If only the HUD classification survived
  bool conflictingCopies{}, calibrationConflict{};
};

// Reasons have stable lowercase wire names. Multiple gates may fail together.
std::vector<std::string> StationReasons(const StationChecks& checks,
                                        const std::optional<StationDetail>& detail);
} // namespace OASIS::TRAIN
