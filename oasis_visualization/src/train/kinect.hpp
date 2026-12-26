/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_guide.hpp"

#include <cstdint>
#include <optional>
#include <span>

namespace OASIS::TRAIN
{
// Hallway Kinect v2. Model coordinates follow the RGB optical frame
// (metres right, down, forward). The level base pivots below the bar.
class Kinect
{
public:
  // Use the registered RGB center and bearing, with optional measured
  // depression in radians. Fall back to the registered pitch if absent.
  Kinect(const cv::Affine3d& fromT0, const CameraGuide& rgb, std::optional<double> downward = {});

  const cv::Affine3d& Head() const { return m_head; }
  const cv::Affine3d& Stand() const { return m_stand; }
  cv::Vec3d Infrared() const;

  cv::Rect Bounds(cv::Size size, const cv::Affine3d& view, const Lens& lens) const;

  // Draw into the orbit's packed inverse-depth / surface / BGR buffer.
  // Source and destination use different focal lengths on the turn.
  void Draw(cv::Size size,
            const cv::Affine3d& view,
            const Lens& lens,
            std::span<uint64_t> orbit,
            const GuideOccluders& desks = {}) const;

private:
  const CameraGuide& m_rgb;
  cv::Affine3d m_head;
  cv::Affine3d m_stand;
};
} // namespace OASIS::TRAIN
