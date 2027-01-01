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
// Projection support only. The Kinect rests between hand moves. Quiet specific force
// cannot rule out slow yaw or uniform translation. Always test current ink.
class HallwayView
{
public:
  struct Sample
  {
    LOCALIZATION::Estimate camera; // T0 from optical, metres and radians
    int64_t source; // Original visual exposure, ROS ns, never a hold time
    bool stationary; // Continuous quiet force established before the pair
  };

  // Call in exposure order. Preserve every intervening 10 Hz force sample.
  void Force(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance);
  void Observe(const Scene& scene,
               int64_t ns,
               const Corners& corners,
               const std::optional<LOCALIZATION::Estimate>& measured);
  void Cancel(int64_t ns);
  std::optional<Sample> At(int64_t ns);
  int64_t LastForce() const { return m_force; }
  // A displaced view must supersede any older SceneAt or orbit transform
  int64_t RejectedThrough() const { return m_rejected; }

private:
  std::optional<Sample> m_camera;
  Corners m_anchor;
  std::optional<cv::Vec3d> m_up;
  int64_t m_force{}, m_quietSince{}, m_rejected{};
};
} // namespace OASIS::TRAIN
