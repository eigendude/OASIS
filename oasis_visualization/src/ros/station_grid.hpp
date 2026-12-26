/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <vector>

#include <oasis_msgs/msg/checkerboard_detection.hpp>
#include <opencv2/core/types.hpp>

namespace OASIS::LOCALIZATION
{
// Distorted Station pixels. A valid miss may still expose part of the grid.
inline bool StationGridLayout(const oasis_msgs::msg::CheckerboardDetection& grid)
{
  return grid.header.frame_id == "camera" && grid.image_width == 640 && grid.image_height == 480 &&
         grid.pattern_width == 8 && grid.pattern_height == 6 &&
         grid.corners_xy.size() == (grid.found ? 96u : 0u);
}

inline bool StationDetection(const oasis_msgs::msg::CheckerboardDetection& grid)
{
  return grid.valid && StationGridLayout(grid);
}

// An invalid, empty result carries no pixels. Only the matching raw image
// can provide independent optical evidence. Never reinterpret a detection
// failure as a valid miss or a clearance observation.
inline bool StationImageSearch(const oasis_msgs::msg::CheckerboardDetection& grid)
{
  return !grid.found && StationGridLayout(grid);
}

inline std::vector<cv::Point2f> StationPixels(const oasis_msgs::msg::CheckerboardDetection& grid)
{
  std::vector<cv::Point2f> points;
  if (StationDetection(grid) && grid.found)
    for (size_t i = 0; i < grid.corners_xy.size(); i += 2)
    {
      const auto x = grid.corners_xy[i], y = grid.corners_xy[i + 1];
      if (!(x >= 0 && x < grid.image_width && y >= 0 && y < grid.image_height))
        return {};
      points.emplace_back(x, y);
    }
  return points;
}
} // namespace OASIS::LOCALIZATION
