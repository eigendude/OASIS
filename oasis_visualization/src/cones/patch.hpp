/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <cmath>

#include <opencv2/core.hpp>

namespace OASIS::CONES
{
// Native BGR samples in height-normalized coordinates, foot to tip.
// Seven columns cover the silhouette. Eleven rows include tip context.
using Patch = std::array<uint8_t, 11 * 7 * 3>;

inline bool Sample(const cv::Mat& image, int x, int y, double h, double lean, Patch& patch)
{
  const auto row = [&](double f)
  { return image.ptr<cv::Vec3b>(y - cvRound(f * h)) + x + cvRound(f * lean); };
  // Proposal only. Look for a ridge at both bands, four digital counts
  // above both flanks on average over BGR, regardless of illumination hue.
  const auto ridge = [&](const auto* p)
  {
    const auto sum = [](const auto& v) { return v[0] + v[1] + v[2]; };
    const int offset = cvRound(.33 * h);
    return sum(*p) >= std::max(sum(p[-offset]), sum(p[offset])) + 12;
  };
  if (!ridge(row(.5)) || !ridge(row(.8)))
    return false;
  size_t i = 0;
  std::array<int, 7> offsets;
  for (int c = -3; c <= 3; ++c)
    offsets[c + 3] = cvRound(.11 * h * c);
  for (int r = 0; r < 11; ++r)
  {
    const auto* p = row(.05 + .1 * r);
    for (int offset : offsets)
      for (int c = 0; c < 3; ++c)
        patch[i++] = p[offset][c];
  }
  return true;
}
} // namespace OASIS::CONES
