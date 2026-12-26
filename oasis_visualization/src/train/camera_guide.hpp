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

namespace OASIS::TRAIN
{
// Physical camera coverage in T0 metres, independent of the viewing lens
class CameraGuide
{
public:
  CameraGuide(const cv::Affine3d& opticalInT0, cv::Size grid, const Lens& physical);

  cv::Vec3d apex; // Physical optical center
  std::array<cv::Vec3d, 4> window; // Clockwise from top left at 0.50 m Z

  // Homogeneous destination pixels, four corners followed by the apex
  std::array<cv::Vec3f, 5> Project(const cv::Affine3d& view, const Lens& lens) const;

  // Tint visible pixels without changing inverse depth or surface flags
  void Draw(cv::Size size,
            const cv::Affine3d& view,
            const Lens& lens,
            std::span<uint64_t> pixels,
            const cv::Vec3d& bgr,
            double opacity = 1.) const;
};
} // namespace OASIS::TRAIN
