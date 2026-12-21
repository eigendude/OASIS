/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <algorithm>

#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
// Scan a convex face in pixel coordinates. Interpolating reciprocal
// depth across the projected edges keeps a shallow fixture in front of its
// wall even when the centre of the wall is closer than the fixture.
inline void RasterFace(cv::Mat& depth,
                       const cv::Vec3f* points,
                       int count,
                       cv::Mat* layer = nullptr,
                       cv::Vec3b color = {})
{
  float low = points[0][1], high = low;
  for (int i = 1; i < count; ++i)
  {
    low = std::min(low, points[i][1]);
    high = std::max(high, points[i][1]);
  }
  const int bottom = std::min(depth.rows, cvCeil(high));
  for (int y = std::max(0, cvCeil(low)); y < bottom; ++y)
  {
    cv::Vec3f left{}, right{};
    bool first = true;
    for (int i = 0, j = count - 1; i < count; j = i++)
    {
      // Evaluate shared edges in the same direction for both triangles.
      // Opposite rounding at a pixel center can expose the underside.
      const bool ascending = points[j][1] < points[i][1];
      const auto& a = points[ascending ? j : i];
      const auto& b = points[ascending ? i : j];
      if (y < a[1] || y >= b[1])
        continue;
      const auto hit = a + (b - a) * ((y - a[1]) / (b[1] - a[1]));
      if (first || hit[0] < left[0])
        left = hit;
      if (first || hit[0] > right[0])
        right = hit;
      first = false;
    }
    const int x0 = std::max(0, cvCeil(left[0]));
    const int x1 = std::min(depth.cols, cvCeil(right[0]));
    if (x0 >= x1)
      continue;
    const float slope = (right[2] - left[2]) / (right[0] - left[0]);
    auto* nearest = depth.ptr<float>(y);
    auto* row = layer ? layer->ptr<cv::Vec3b>(y) : nullptr;
    for (int x = x0; x < x1; ++x)
    {
      const float inverse = left[2] + slope * (x - left[0]);
      if (inverse > nearest[x])
      {
        nearest[x] = inverse;
        if (row)
          row[x] = color;
      }
    }
  }
}
} // namespace OASIS::TRAIN
