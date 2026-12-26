/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_guide.hpp"

namespace OASIS::TRAIN
{
// Cut calibrated rays in the emitting camera, independently of the HUD eye.
// A triangle ABC blocks p when p = aA + bB + cC with all weights nonnegative
// and a+b+c >= 1. Dividing p by that sum lands on the actual mesh face.
class GuideShadows
{
public:
  using Patch = std::vector<cv::Vec3d>;

  GuideShadows(const GuideOccluders& desks,
               const cv::Affine3d& optical,
               std::span<const cv::Vec3d> bounds);

  // Partition a cap triangle or rim segment wherever the first hit changes.
  // Empty output means the original patch reaches its calibrated range.
  std::vector<Patch> Cut(std::span<const cv::Vec3d> patch) const;
  cv::Vec3d Endpoint(const cv::Vec3d& point) const;

private:
  struct Shadow
  {
    // Reciprocal metre plane normals. First three bound the angular
    // footprint through the origin. The sum equals one on the mesh.
    std::array<cv::Vec3d, 4> planes;
    double volume; // Six times the absolute tetrahedral volume (m³)
  };
  std::vector<Shadow> m_shadows;
};
} // namespace OASIS::TRAIN
