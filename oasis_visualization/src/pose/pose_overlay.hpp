/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <vector>

#include <opencv2/core.hpp>

namespace OASIS::POSE
{
// Normalized image coordinates in MediaPipe order, grouped by detected person
struct Person
{
  std::vector<cv::Point2f> body; // 33 pose landmarks
  std::vector<cv::Point2f> face; // 478 face landmarks when detected
  std::vector<cv::Point2f> leftHand; // 21 anatomical left hand landmarks when detected
  std::vector<cv::Point2f> rightHand; // 21 anatomical right hand landmarks when detected
};

// Draw the MediaPipe skeleton on an RGB8 image. Points are in landmark order,
// normalized left-to-right and top-to-bottom in the same optical frame
void DrawPose(cv::Mat& rgb, const Person& person);
} // namespace OASIS::POSE
