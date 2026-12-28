/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "registration.hpp"

namespace OASIS::TRAIN
{
// Display-only. The Kinect rests between hand moves. Quiet specific force
// cannot rule out slow yaw or uniform translation. Always test current ink.
class HallwayView
{
public:
  struct Sample
  {
    LOCALIZATION::Estimate camera; // T0 from optical, metres and radians
    int64_t source; // Original visual exposure, ROS ns, never a hold time
    bool single; // Projection obtained from one fixed print
  };

  // Call in exposure order. Preserve every intervening 10 Hz force sample.
  void Force(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance);
  void Observe(const Scene& scene,
               int64_t ns,
               const Corners& corners,
               const std::optional<LOCALIZATION::Estimate>& measured);
  void Cancel(int64_t ns);
  std::optional<Sample> At(int64_t ns);
  // A displaced view must supersede any older SceneAt or orbit transform
  int64_t RejectedThrough() const { return m_rejected; }

private:
  std::optional<Sample> m_camera;
  // A bump revokes projection immediately. Only branch selection may
  // consult the preceding orientation for two RGB periods.
  std::optional<cv::Matx33d> m_hint;
  int64_t m_hintUntil{};
  Corners m_anchor;
  // Original per-corner residuals in pixels from the last joint fix.
  // A single sheet cannot calibrate itself or accumulate corrections.
  Corners m_offsets;
  std::optional<cv::Vec3d> m_up;
  int64_t m_force{}, m_quietSince{}, m_rejected{};
  // Expiry of a directly fitted single RGB frame, ROS ns
  int64_t m_directUntil{};
  bool m_hold{};
};
} // namespace OASIS::TRAIN
