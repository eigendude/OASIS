/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "desk_camera.hpp"

#include <cstdint>
#include <string>

namespace OASIS::TRAIN
{
// One articulated exposure. All poses map kit coordinates into T0, metres.
struct Laptop
{
  using Time = DeskHistory::Time;
  Time stamp{}, visual{}, lid{}; // Estimate, independent fix and lid sample
  uint64_t generation{}; // Joint camera and sensor epoch
  std::string calibration; // Host-specific extrinsics identifier
  cv::Affine3d base, optical; // Hinge and lens
  double opening{}; // Radians from closed
  cv::Affine3d Panel() const;
  bool Valid() const;

  // The measured lid angle resolves the visual-only hinge ambiguity.
  // This path never supplies a stationary or inertial measurement.
  static std::optional<Laptop> FromAngle(Time exposure,
                                         const cv::Affine3d& camera,
                                         Time lidTime,
                                         double angle,
                                         const cv::Vec3d& anchor);
  // An independent base observation must be contemporaneous with the lens.
  // Returned angle is inferred, never a lid encoder measurement.
  static std::optional<Laptop> Infer(Time exposure,
                                     const cv::Affine3d& optical,
                                     const cv::Affine3d& base,
                                     const cv::Vec3d& anchor);
};

struct BaseReference
{
  Laptop::Time exposure{}; // Matched Satellite optical exposure
  cv::Affine3d pose; // Independent T0 from hinge
};

class LaptopHistory
{
public:
  using Time = Laptop::Time;
  void Add(const Laptop& sample);
  std::optional<Laptop> At(Time exposure) const;

private:
  std::map<Time, Laptop> m_states;
};
} // namespace OASIS::TRAIN
