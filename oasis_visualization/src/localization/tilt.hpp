/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera.hpp"

#include <cstdint>

namespace OASIS::LOCALIZATION
{
// Optical +Z depression below horizontal, positive down
struct Tilt
{
  double radians; // [-pi/2, pi/2] for a nonvertical optical axis
  double variance; // Marginal variance in rad², including systematic errors
};

// Falcon is a fixed mount. Only a multi-print exposure can establish
// its reference. Construct a new instance when the survey changes.
class FalconMount
{
public:
  // Return a visual estimate from this exposure. Gravity may distinguish
  // planar solutions here and is applied once by FuseTilt after selection.
  std::optional<Estimate> Observe(const std::vector<Print>& prints,
                                  const cv::Matx33d& k,
                                  double tolerance,
                                  std::optional<Tilt> gravity);

private:
  std::optional<Estimate> m_reference;
  cv::Matx33d m_k{};
};

// Project a T0 camera pose and its fixed-axis covariance onto depression
std::optional<Tilt> CameraTilt(const Estimate& camera);

// A fixed camera uses only the direction of stationary specific force.
// Keep the time of the actual measurement, including on delayed video.
class TiltHistory
{
public:
  struct Sample
  {
    int64_t ns; // Source time in ns on the exposure clock
    Tilt angle; // Inclination after the fixed optical mount correction
  };

  // Optical axes (right, down, forward), m/s² and (m/s²)². An invalid
  // observation interrupts support until a subsequent good sample.
  void Add(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance, Tilt mount = {});
  std::optional<Sample> At(int64_t exposureNs) const;

private:
  std::deque<Sample> m_samples;
};

// Condition a single visual fit on one independent gravity observation.
// Preserve the visual estimate if the update conflicts with its inliers.
bool FuseTilt(Estimate& camera,
              Tilt gravity,
              const std::vector<Print>& prints,
              const cv::Matx33d& k,
              double tolerance);
} // namespace OASIS::LOCALIZATION
