/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <opencv2/core.hpp>

namespace OASIS::IMAGE
{
// Crop fills the frame with supported pixels. Full contains the entire
// rectified source perimeter and pads the rest of the frame with black.
enum class Framing
{
  Crop,
  Full
};

// Compute once per calibration and framing, then reuse for each exposure
class Rectification
{
public:
  // K is the intrinsic matrix in input pixels. D contains the calibrated
  // OpenCV distortion coefficients. R rotates rays to the rectified frame.
  Rectification(cv::Size size,
                const cv::Matx33d& K,
                const cv::Mat& D,
                const cv::Matx33d& R,
                bool fisheye,
                Framing framing);

  // Intrinsics in output pixels for an undistorted image of the same size
  const cv::Matx33d& Intrinsics() const { return m_projection; }

  // Preserve pixel format and dimensions
  cv::Mat Apply(const cv::Mat& image) const;
  void Apply(const cv::Mat& image, cv::Mat& result) const;

private:
  cv::Matx33d m_projection;
  cv::Mat m_xy;
  cv::Mat m_fractions;
};
} // namespace OASIS::IMAGE
