/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "rails.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace OASIS::TRAIN
{
// A yellow Technic span centered below the track, with X along the rails,
// Y across the ties and Z up. The origin is on the underside of the ties.
struct BridgeFace
{
  // Outward-wound corners in local metres
  std::array<cv::Vec3f, 4> corners;
  // Lit BGR8 plastic, including the inside of the bores
  cv::Vec3b color;
};

// One template for both straights. The front run has an extra 4 mm
// of plain end face toward the middle desk (+X). Detail follows scale.
const std::vector<BridgeFace>& GirderModel(bool front, double pixelsPerStud);

// Bridge-to-T0 poses in metres, back then front at each successive gap
class Bridges
{
public:
  explicit Bridges(const Scene& scene);
  const auto& Poses() const { return m_poses; }

  // Draw in a rectified camera. Compare live optical mm and inverse desk
  // metres, or depth-test directly in the orbit's packed destination.
  // Return visible bridge depth in optical mm for the rail pass, or
  // an empty matrix when drawing directly into the orbit.
  cv::Mat Draw(cv::Mat& image,
               const cv::Affine3d& fromT0,
               const Lens& lens,
               const cv::Mat& depthMm = {},
               const cv::Mat& deskInverse = {},
               std::span<uint64_t> orbit = {}) const;

private:
  std::array<cv::Affine3d, 4> m_poses;
};
} // namespace OASIS::TRAIN
