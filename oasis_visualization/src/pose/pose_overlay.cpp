/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "pose_overlay.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace
{
// MediaPipe's 33 normalized pose landmarks and their skeletal connections
constexpr size_t LANDMARK_COUNT = 33;
constexpr std::pair<size_t, size_t> CONNECTIONS[]{
    {0, 1},   {1, 2},   {2, 3},   {3, 7},   {0, 4},   {4, 5},   {5, 6},   {6, 8},   {9, 10},
    {11, 12}, {11, 13}, {13, 15}, {15, 17}, {15, 19}, {15, 21}, {17, 19}, {12, 14}, {14, 16},
    {16, 18}, {16, 20}, {16, 22}, {18, 20}, {11, 23}, {12, 24}, {23, 24}, {23, 25}, {24, 26},
    {25, 27}, {26, 28}, {27, 29}, {28, 30}, {29, 31}, {30, 32}, {27, 31}, {28, 32}};

// Stroke width and joint radius are in output pixels. Colors use RGB order.
constexpr int JOINT_RADIUS = 4;
constexpr int LIMB_THICKNESS = 5;
const cv::Scalar JOINT_COLOR{255, 138, 0};
const cv::Scalar LIMB_COLOR{255, 255, 255};
} // namespace

void OASIS::POSE::DrawPose(cv::Mat& rgb, std::span<const cv::Point2f> landmarks)
{
  std::array<std::optional<cv::Point>, LANDMARK_COUNT> pixels;
  for (size_t i = 0; i < std::min(landmarks.size(), pixels.size()); ++i)
  {
    const auto& [x, y] = landmarks[i];
    if (x >= 0 && x <= 1 && y >= 0 && y <= 1)
      pixels[i] = cv::Point{cvRound(x * (rgb.cols - 1)), cvRound(y * (rgb.rows - 1))};
  }
  for (const auto& [from, to] : CONNECTIONS)
  {
    if (pixels[from] && pixels[to])
      cv::line(rgb, *pixels[from], *pixels[to], LIMB_COLOR, LIMB_THICKNESS);
  }
  for (const auto& point : pixels)
  {
    if (point)
      cv::circle(rgb, *point, JOINT_RADIUS, JOINT_COLOR, cv::FILLED);
  }
}
