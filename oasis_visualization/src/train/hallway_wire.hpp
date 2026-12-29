/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "hallway_measurement.hpp"

namespace OASIS::TRAIN
{
// One original ingress or revision, in producer clock domains
struct HallwayRow
{
  uint64_t sequence{}, dropped{}; // Source callback ordinal, cumulative overload
  int64_t ns{}, receipt{}, done{}; // ROS ns, SDK acquisition through measurement
  int64_t available{}, start{}, end{}, cpu{}; // Local steady ns, thread CPU ns
  int64_t backgroundPose{}; // First compatible pose for this frozen field, zero if unbound
  int64_t closing{}; // Next trace stamp in ROS ns, zero before closure
  HallwayFix fix; // Pose evidence at or before this exposure
  Lens lens; // Optical from T0 and fixed-axis marginal covariance
  bool valid{}, provisional{}, replacement{}; // Lens, lease and revision flags
  HallwaySample sample; // Empty on negative metadata or withdrawal
  std::string rejection; // Nonempty forces abstention
};

// Configuration frozen for one sensor and one publisher lifetime
struct HallwayStream
{
  bool depth{}, compact{}; // Registered metric input, optional u8 strip
  int64_t generation{}; // Publisher start time in Unix ns
  std::string track, geometry, background; // Lowercase SHA-256 revisions
};

std::string HallwayDigest(std::string_view bytes);
HallwayFix HallwayTrace(std::string_view json);
std::string HallwayPayload(const Scene& scene,
                           const HallwayStream& stream,
                           const HallwayRow& row,
                           int64_t publication,
                           const std::string& parent = {});
} // namespace OASIS::TRAIN
