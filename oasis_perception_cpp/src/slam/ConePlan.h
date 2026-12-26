/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cmath>
#include <span>

#include <opencv2/imgproc.hpp>

namespace OASIS::SLAM
{
struct Footprint
{
  cv::Point2d xy; // Centre on the T0 plan in metres
  bool tabletop; // True if height was assumed
};

// The monocular SLAM cloud has arbitrary scale. Draw a separate
// metric T0 plan below it without transforming through SLAM.
inline void DrawConePlan(cv::Mat& image, std::span<const Footprint> points)
{
  if (points.empty() || image.cols < 960 || image.rows < 540)
    return;
  // Cover the surveyed footprint, X from -0.7 to 4.6 m, Y from
  // -0.1 to 1 m. Keep equal scale on the two axes at 150 px/m.
  auto panel = image(cv::Rect(24, image.rows - 208, 896, 184));
  const cv::Scalar orange(20, 112, 255), white(245, 251, 255);
  cv::addWeighted(panel, .25, cv::Mat(panel.size(), panel.type(), cv::Scalar(30, 21, 14)), .75, 0,
                  panel);
  const auto grid = [](double x, double y)
  { return cv::Point(cvRound(190 + 150 * x), cvRound(155 - 150 * y)); };
  for (int i = 0; i <= 4; ++i)
  {
    cv::line(panel, grid(i, 0), grid(i, 1), {90, 81, 74}, 1);
    cv::putText(panel, std::to_string(i) + " m", grid(i, 0) + cv::Point(-12, 20),
                cv::FONT_HERSHEY_SIMPLEX, .42, white, 1, cv::LINE_AA);
  }
  cv::line(panel, grid(-.7, 0), grid(4.6, 0), {145, 135, 120}, 1);
  cv::putText(panel, "T0", {20, 68}, cv::FONT_HERSHEY_SIMPLEX, .65, white, 1, cv::LINE_AA);
  cv::putText(panel, std::to_string(points.size()), {16, 110}, cv::FONT_HERSHEY_DUPLEX, .95, orange,
              2, cv::LINE_AA);
  for (auto p : points)
    if (p.xy.x >= -.7 && p.xy.x <= 4.6 && p.xy.y >= -.1 && p.xy.y <= 1)
      cv::circle(panel, grid(p.xy.x, p.xy.y), 3, p.tabletop ? orange : white,
                 p.tabletop ? 1 : cv::FILLED, cv::LINE_AA);
}
} // namespace OASIS::SLAM
