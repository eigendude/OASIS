/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cstdint>

namespace OASIS::LOCALIZATION
{
// Independent of board identification, the onboard projection may disagree
enum class Grid
{
  Unknown,
  Aligned,
  Conflict
};
// Only a board measurement at the requested exposure may register a train
enum class StationPose
{
  Absent,
  Measured,
  Held,
  Rail
};

// Input after checking map, generation, pose quality and covariance locally.
// All stamps are on one exposure timeline (ns). The caller supplies the
// latest row known at its cutoff, including explicit withdrawals.
struct StationSupport
{
  StationPose origin{};
  Grid grid{};
  int64_t exposure{}; // Packet exposure
  int64_t observed{}; // Last independent board support
  int64_t through{}; // Inclusive original deadline
  bool withdrawn{};
};

// The room contract permits display propagation of a measured mount. A
// stricter shadow consumer may require alignment for every propagation.
inline StationPose StationAt(const StationSupport& s, int64_t ns, bool strict = false)
{
  if (s.withdrawn || s.observed <= 0 || s.observed > s.exposure || ns < s.exposure ||
      ns > s.through || s.origin == StationPose::Absent)
    return StationPose::Absent;
  if (s.origin == StationPose::Measured)
  {
    if (s.observed != s.exposure)
      return StationPose::Absent;
    if (ns == s.exposure)
      return StationPose::Measured;
  }
  if ((s.origin == StationPose::Rail || strict) && s.grid != Grid::Aligned)
    return StationPose::Absent;
  return s.origin == StationPose::Rail ? StationPose::Rail : StationPose::Held;
}
} // namespace OASIS::LOCALIZATION
