/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
// The highlight extends four output pixels beyond the body at 1080p
inline constexpr int RIM_RADIUS = 4;
inline const cv::Scalar RIM_COLOR(208, 224, 64);

inline cv::Rect RimBounds(cv::Rect body, cv::Size size)
{
  body -= cv::Point(RIM_RADIUS, RIM_RADIUS);
  body += cv::Size(2 * RIM_RADIUS, 2 * RIM_RADIUS);
  return body & cv::Rect({}, size);
}

inline const cv::Mat& RimBrush()
{
  constexpr int diameter = 2 * RIM_RADIUS + 1;
  static const cv::Mat brush = cv::getStructuringElement(cv::MORPH_ELLIPSE, {diameter, diameter});
  return brush;
}
} // namespace OASIS::TRAIN
