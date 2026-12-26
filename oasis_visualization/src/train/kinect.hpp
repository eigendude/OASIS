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
  Kinect(const cv::Affine3d& fromT0, std::optional<double> downward = {});

  const cv::Affine3d& Head() const { return m_head; }
  const cv::Affine3d& Stand() const { return m_stand; }
  cv::Vec3d Infrared() const;

  // Four RGB image corners at 0.50 m optical Z, clockwise from top left
  std::array<cv::Vec3d, 4> Window(cv::Size size, const Lens& rgb) const;

  // Draw into the orbit's packed inverse-depth / surface / BGR buffer.
  // Source and destination use different focal lengths on the turn.
  void Draw(cv::Size size,
            const cv::Affine3d& view,
            const Lens& lens,
            const Lens& rgb,
            std::span<uint64_t> orbit) const;

private:
  cv::Affine3d m_head;
  cv::Affine3d m_stand;
};
} // namespace OASIS::TRAIN
