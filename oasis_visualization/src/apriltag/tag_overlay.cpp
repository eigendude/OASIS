/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/tag_overlay.hpp"

#include <algorithm>
#include <string>

#include <opencv2/imgproc.hpp>

namespace OASIS::APRILTAG
{
void DrawTag(cv::Mat& image, int id, const std::array<cv::Point2d, 4>& corners)
{
  std::array<cv::Point, 4> outline;
  for (size_t i = 0; i < corners.size(); ++i)
  {
    const auto& p = corners[i];
    if (!(p.x >= 0 && p.x < image.cols && p.y >= 0 && p.y < image.rows))
      return;
    outline[i] = p;
  }

  // The dark border keeps the outline readable over the bright end of Viridis
  const cv::Scalar cyan(255, 255, 0);
  const cv::Scalar black(0, 0, 0);
  const int thickness = std::max(1, image.rows / 360);
  cv::polylines(image, outline, true, black, thickness + 2, cv::LINE_AA);
  cv::polylines(image, outline, true, cyan, thickness, cv::LINE_AA);
  cv::circle(image, outline.front(), 2 * thickness, cyan, cv::FILLED, cv::LINE_AA);

  const std::string label = std::to_string(id);
  const double scale = std::max(0.4, image.rows / 1080.0);
  const cv::Size size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, nullptr);
  const auto bounds = cv::boundingRect(outline);
  const int x = std::clamp(bounds.x, 0, std::max(0, image.cols - size.width - thickness));
  const int y = bounds.y > size.height + 8
                    ? bounds.y - 8
                    : std::min(image.rows - 1, bounds.br().y + size.height + 8);
  cv::putText(image, label, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, black, thickness + 3,
              cv::LINE_AA);
  cv::putText(image, label, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, cyan, thickness, cv::LINE_AA);
}
} // namespace OASIS::APRILTAG
