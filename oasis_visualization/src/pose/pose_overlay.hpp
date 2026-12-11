/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <span>

#include <opencv2/core.hpp>

namespace OASIS::POSE
{
// Draw the MediaPipe skeleton on an RGB8 image. Points are in landmark order,
// normalized left-to-right and top-to-bottom in the same optical frame
void DrawPose(cv::Mat& rgb, std::span<const cv::Point2f> landmarks);
} // namespace OASIS::POSE
