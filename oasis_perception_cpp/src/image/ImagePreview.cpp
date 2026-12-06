/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ImagePreview.h"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

cv::Mat OASIS::IMAGE::ResizePreview(const cv::Mat& source, cv::Size bounds, bool depth)
{
  const double scale = std::min({1.0, static_cast<double>(bounds.width) / source.cols,
                                 static_cast<double>(bounds.height) / source.rows});
  if (scale == 1.0)
    return source;
  const cv::Size size{std::max(1, static_cast<int>(std::lround(source.cols * scale))),
                      std::max(1, static_cast<int>(std::lround(source.rows * scale)))};
  cv::Mat preview;
  cv::resize(source, preview, size, 0, 0, depth ? cv::INTER_NEAREST : cv::INTER_AREA);
  return preview;
}
