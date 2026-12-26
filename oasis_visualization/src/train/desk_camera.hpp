/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <chrono>
#include <map>
#include <optional>

#include <opencv2/core/affine.hpp>

namespace OASIS::TRAIN
{
struct DeskPlacement
{
  cv::Affine3d base; // World from hinge-local base, Z toward keys, metres
  cv::Affine3d panel; // World from upright panel mesh, Y toward notch, metres
  static std::optional<DeskPlacement> Solve(const cv::Affine3d& optical, const cv::Vec3d& anchor);
};

// Match the tracker's mobile camera hold and interpolation in exposure time
class DeskHistory
{
public:
  using Time = std::chrono::nanoseconds;
  struct Sample
  {
    Time source; // Previous real exposure for the calibration join
    cv::Affine3d optical; // T0 from optical at the requested exposure, metres
  };
  void Add(Time stamp, const cv::Affine3d& pose);
  std::optional<Sample> At(Time exposure) const;
  void Reset(Time revision = {});

private:
  std::map<Time, cv::Affine3d> m_samples;
  Time m_revision{};
};
} // namespace OASIS::TRAIN
