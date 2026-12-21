/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <array>
#include <string_view>

#include <opencv2/core.hpp>

namespace OASIS::APRILTAG
{
// Corners are in detector order, in pixels on the rectified BGR8 image
void DrawTag(cv::Mat& image,
             std::string_view family,
             int id,
             const std::array<cv::Point2d, 4>& corners);
// Footprint of the cells, stroke and complete ID label, clipped to the frame
cv::Rect CellBounds(cv::Size frame, int id, const std::array<cv::Point2d, 4>& corners);

// Only the 36 interior cells. Projected prints get a pixel of tolerance.
void DrawCells(cv::Mat& image,
               int id,
               const std::array<cv::Point2d, 4>& corners,
               bool projected = false);
} // namespace OASIS::APRILTAG
