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
// MediaPipe order. X and Y are normalized image coordinates. Z is
// relative depth in image widths, with a separate origin for each group.
struct Person
{
  std::vector<cv::Point3f> body; // 33 pose landmarks
  std::vector<cv::Point3f> face; // 478 face landmarks when detected
  std::vector<cv::Point3f> leftHand; // 21 anatomical left hand landmarks when detected
  std::vector<cv::Point3f> rightHand; // 21 anatomical right hand landmarks when detected
};

// Draw the MediaPipe skeleton on a BGR8 image. Points are in landmark order,
// normalized left-to-right and top-to-bottom in the same optical frame
void DrawPose(cv::Mat& bgr, const Person& person);
} // namespace OASIS::POSE
