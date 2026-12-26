/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "tv.hpp"

#include <array>
#include <string>
#include <vector>

namespace OASIS::TRAIN
{
// Display-only geometry in the existing active rectangle's local axes.
// The live image remains owned by DrawDisplay.
class TvCabinet
{
public:
  // Resolve and validate the two named subtrees once at asset load
  explicit TvCabinet(const std::string& path);

  // Draw the housing outside the image aperture after the screen pass.
  // fromT0 maps metres to optical metres. Depth is registered uint16 mm
  // for live views, or packed reciprocal metres and BGR for orbit views.
  void Draw(cv::Mat& image,
            const Display& display,
            const cv::Matx33d& k,
            const cv::Affine3d& fromT0,
            const cv::Mat& depthMm,
            std::span<uint64_t> orbit = {},
            cv::Mat* paintedMm = nullptr) const;

private:
  std::vector<cv::Vec3f> m_points;
  std::vector<cv::Vec4i> m_faces;
  std::array<cv::Vec3f, 8> m_box;
};
} // namespace OASIS::TRAIN
